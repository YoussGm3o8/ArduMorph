"""Wing model, level trim and the linear model of forward flight."""

from pathlib import Path

import numpy as np
import pytest

from ardumorph import aero, flight, sitl
from ardumorph.physics import analyze
from ardumorph.spec import SpecError, load_spec, parse_spec

EXAMPLES = Path(__file__).parent.parent / "examples"


@pytest.fixture(scope="module")
def wing45():
    return analyze(load_spec(EXAMPLES / "wing45.toml"))


def test_wing_coefficients():
    aspect = 6.0
    cl, cd = aero.coefficients(np.radians([2.0, -2.0, 90.0, 180.0]), aspect, 0.03)
    assert cl[0] == pytest.approx(np.radians(2.0) * 2 * np.pi * aspect / (2 + np.sqrt(4 + aspect**2)), rel=1e-3)
    assert cl[1] == pytest.approx(-cl[0])
    assert abs(cl[2]) < 1e-6 and cd[2] == pytest.approx(2.03)  # a flat plate across the airflow
    assert abs(cl[3]) < 1e-6 and cd[3] == pytest.approx(0.03, abs=1e-6)


def test_loads_without_a_wing_are_the_rotor_loads():
    v = analyze(load_spec(EXAMPLES / "deadcat7.toml"))
    rotor = np.array([300.0, 350.0, 400.0, 450.0])
    cg = v.min.cg
    force, moment = aero.loads(v, cg, np.array([5.0, 1.0, -2.0]), np.array([0.3, -0.2, 0.1]), rotor)
    thrust = v.prop.k_t * rotor**2  # static thrust: the stage 1 plant has no airspeed effects
    assert force == pytest.approx([0.0, 0.0, -thrust.sum()])
    expected = sum(np.cross(r.position - cg, [0, 0, -t]) + r.spin * v.prop.k_q * w**2 * np.array([0, 0, 1.0])
                   for r, t, w in zip(v.spec.rotors, thrust, rotor))
    assert moment == pytest.approx(expected)


def test_trim_from_hover_to_cruise(wing45):
    trims = flight.schedule(wing45, 0.0, points=5)
    assert trims[0].throttle == pytest.approx(wing45.min.hover, abs=2e-3) and abs(trims[0].pitch) < 1e-6
    cruise = trims[-1]
    incidence = wing45.spec.incidence
    assert 0 < cruise.pitch + incidence < np.radians(8)  # the wing flies at a small positive angle of attack
    assert trims[2].throttle < trims[0].throttle  # the wing carries a part of the weight
    assert -cruise.a[3, 3] > 5 * -trims[0].a[3, 3]  # the wing damps roll at cruise
    assert cruise.b[3, 0] < 0.8 * trims[0].b[3, 0]  # less roll authority from the motors at cruise
    # authority of the motors in the linear model at hover = Layer 1 value
    assert np.diag(trims[0].b[3:6, :3]) == pytest.approx(wing45.min.ka, rel=0.01)


def test_sitl_plant_stays_in_trim(wing45):
    t = flight.trim(wing45, 14.0)
    plant = sitl.Airframe(wing45, 0.0)
    prop, f = wing45.prop, wing45.factors
    duty = prop.duty(t.throttle * f[:, 3] + f[:, :3] @ t.command)
    plant.rotor = prop.omega(duty)
    plant.quat = np.array([np.cos(t.pitch / 2), 0.0, np.sin(t.pitch / 2), 0.0])
    plant.vel, plant.pos = np.array([14.0, 0.0, 0.0]), np.array([0.0, 0.0, -50.0])
    for _ in range(400):  # 0.5 s
        plant.step(1000 + 1000 * duty, 1 / 800)
    assert plant.vel == pytest.approx([14.0, 0.0, 0.0], abs=0.05)
    assert np.abs(plant.omega).max() < 0.01


def test_no_trim_gives_a_clear_error(wing45):
    spec = load_spec(EXAMPLES / "wing45.toml")
    spec.cruise = 45.0
    with pytest.raises(SpecError, match="no level trim"):
        flight.schedule(analyze(spec), 0.0, points=4)


def test_wing_spec_errors():
    import tomllib
    d = tomllib.loads((EXAMPLES / "wing45.toml").read_text())
    assert parse_spec(d).incidence == pytest.approx(np.radians(45))
    with pytest.raises(SpecError, match="incidence_deg"):
        parse_spec(d | {"wing": d["wing"] | {"incidence_deg": 5}})
    assert parse_spec(d | {"wing": d["wing"] | {"sweep_deg": 10}}).wings[0].sweep == pytest.approx(np.radians(10.0))
    with pytest.raises(SpecError, match="unknown field in wing"):
        parse_spec(d | {"wing": d["wing"] | {"unknown_field": 10}})
    with pytest.raises(SpecError, match="missing field wing.span_m"):
        parse_spec(d | {"wing": {k: v for k, v in d["wing"].items() if k != "span_m"}})


def test_altitude_hold_holds_the_altitude_and_keeps_the_rate_response(wing45):
    for airspeed in (0.0, 14.0):
        fixed = flight.trim(wing45, airspeed)
        hold = flight.altitude_hold(wing45, fixed)
        assert hold.a.shape == (14, 14) and hold.b.shape == (14, 4)
        # a slow downward acceleration disturbance of 1 m/s^2: on the velocity, and in the acceleration error (state 10)
        d = np.zeros(14)
        d[:3] = flight._rotation(fixed.roll, fixed.pitch).T @ [0.0, 0.0, 1.0]
        d[10] = 2 * np.pi * flight.ACC_FILTER_HZ
        slow = 2j * np.pi * 0.02
        loss = abs(np.linalg.solve(slow * np.eye(14) - hold.a, d)[8])  # m of altitude
        assert loss < 0.05  # with a fixed throttle: 1 / slow^2 = 63 m in hover
        # above the altitude-loop frequencies the body rates answer to the mixer commands as before
        assert flight.rate_response(hold, [8.0]) == pytest.approx(flight.rate_response(fixed, [8.0]), rel=0.05, abs=0.05)


def test_tailsitter_90_deg_trim_has_no_gimbal_lock():
    spec = load_spec(EXAMPLES / "wing45.toml")
    spec.wings[0].incidence = np.radians(90.0)
    spec.wings[0].position = np.array([0.0, 0.0, 0.012])
    spec.cruise = 16.0
    v = analyze(spec)
    cruise = flight.schedule(v, 0.0, points=5)[-1]
    assert np.degrees(-cruise.pitch) > 80.0
    assert np.isfinite(cruise.a).all() and np.abs(cruise.a[6]).max() < 2.0  # bounded bank_dot row (no tan(pitch) blowup)
    hold = flight.altitude_hold(v, cruise)
    assert hold.a.shape == (14, 14) and np.isfinite(hold.a).all()


def test_wings_and_aero_tables_give_the_same_vehicle_as_one_wing_table(wing45):
    import tomllib
    d = tomllib.loads((EXAMPLES / "wing45.toml").read_text())
    w = d.pop("wing")
    geometry = {k: w[k] for k in ("span_m", "area_m2", "incidence_deg", "position_m", "mass_kg")}
    listed = analyze(parse_spec(d | {"wings": [geometry], "aero": {"cruise_ms": w["cruise_ms"]}}))
    args = (np.array([0.0, 0.0, 0.01]), np.array([9.0, 1.0, -6.0]), np.array([0.2, -0.3, 0.1]), np.full(4, 600.0))
    assert np.array_equal(np.concatenate(aero.loads(listed, *args)), np.concatenate(aero.loads(wing45, *args)))
    for bad, match in (({"wing": w, "wings": [geometry]}, "not both"), ({"aero": {"cruise_ms": 18}}, "needs"),
                       ({"wings": [geometry]}, "missing field spec.aero"), ({"wings": [], "aero": {"cruise_ms": 18}}, "list"),
                       ({"wings": [geometry | {"cruise_ms": 18}], "aero": {"cruise_ms": 18}}, r"unknown field in wings\[0\]")):
        with pytest.raises(SpecError, match=match):
            parse_spec(d | bad)


def test_tandem_sums_the_wings_with_the_downwash_of_the_front_wing():
    tandem = analyze(load_spec(EXAMPLES / "tandem.toml"))
    spec = tandem.spec
    front, rear = spec.wings
    chord, normal = aero.wing_axes(front)
    cg, omega, rotor = np.zeros(3), np.zeros(3), np.zeros(4)
    drag = lambda v: -0.5 * aero.RHO * spec.body_drag_area * np.linalg.norm(v) * v
    for alpha, attached in ((5.0, True), (60.0, False)):
        a = np.radians(alpha)
        v = 15.0 * (np.cos(a) * chord - np.sin(a) * normal)  # airflow from the front wing to the rear wing
        f_front, m_front, wake = aero.wing_loads(front, cg, v, omega, spec.cd0)
        f_rear, m_rear, _ = aero.wing_loads(rear, cg, v, omega, spec.cd0, wake)
        force, moment = aero.loads(tandem, cg, v, omega, rotor)
        assert force == pytest.approx(f_front + f_rear + drag(v)) and moment == pytest.approx(m_front + m_rear)
        if attached:  # the lifting-line angle 2 CL / (pi AR) lowers the lift of the rear wing
            cl, _ = aero.coefficients(a, front.span**2 / front.area, spec.cd0)
            assert wake == pytest.approx(2 * cl / (np.pi * front.span**2 / front.area), rel=0.02) and wake > 0
            alone, _, _ = aero.wing_loads(rear, cg, v, omega, spec.cd0)
            assert f_rear @ normal < alone @ normal
        else:  # no downwash from a front wing in stall
            assert abs(wake) < 1e-3
    # in reverse flow the rear wing is ahead: the front wing gets the downwash
    v = -15.0 * chord
    f_rear, m_rear, wake = aero.wing_loads(rear, cg, v, omega, spec.cd0)
    f_front, m_front, _ = aero.wing_loads(front, cg, v, omega, spec.cd0, wake)
    assert aero.loads(tandem, cg, v, omega, rotor)[0] == pytest.approx(f_front + f_rear + drag(v))
    # a batch of states with the airflow from the two directions gives the loads of each state
    states = np.array([15.0 * chord, -15.0 * chord, [9.0, 1.0, -6.0]])
    batch = np.concatenate(aero.loads(tandem, cg, states, np.zeros((3, 3)), np.full((3, 4), 600.0)), -1)
    for state, row in zip(states, batch):
        assert row == pytest.approx(np.concatenate(aero.loads(tandem, cg, state, omega, np.full(4, 600.0))), rel=1e-12)


def test_tandem_trims_from_hover_to_cruise():
    tandem = analyze(load_spec(EXAMPLES / "tandem.toml"))
    trims = flight.schedule(tandem, tandem.spec.mass_max - tandem.spec.mass_min, points=4)
    assert trims[-1].airspeed == pytest.approx(tandem.spec.cruise) and 0 < trims[-1].throttle < 0.9
