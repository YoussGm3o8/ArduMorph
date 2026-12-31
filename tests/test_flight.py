"""Wing model, level trim and the linear model of forward flight."""

import math
from pathlib import Path

import numpy as np
import pytest
from conftest import example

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
    d = example("wing45")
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
    d = example("wing45")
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
    d = example("tandem")
    for wing, x, z in zip(d["wings"], (0.11, -0.07), (0.03, 0.21)):  # one behind the other at 45 deg; the biplane has no such wing in cruise
        wing.update(incidence_deg=45, position_m=[x, 0.0, z])
    tandem = analyze(parse_spec(d))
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


def test_centered_wing_dihedral_is_symmetric_and_stabilizes_sideslip():
    """M-1: A centered main wing with positive dihedral produces zero side force/roll in symmetric flight and restoring roll in sideslip."""
    from ardumorph.spec import Wing

    wing = Wing(span=1.6, area=0.32, incidence=0.0, position=np.array([0.0, 0.0, 0.0]), mass=0.4, dihedral=np.radians(8.0))
    cg = np.zeros(3)
    # Symmetric level flight at 5 deg AoA (v_x > 0, v_y = 0, v_z > 0)
    v_sym = np.array([15.0, 0.0, 1.3])
    f_sym, m_sym, _ = aero.wing_loads(wing, cg, v_sym, np.zeros(3), 0.03)
    assert f_sym[2] < -1.0  # upward lift (-Z in FRD)
    assert abs(f_sym[1]) < 1e-9  # zero net side force
    assert abs(m_sym[0]) < 1e-9  # zero roll moment
    assert abs(m_sym[2]) < 1e-9  # zero yaw moment

    # Positive sideslip (+v_y, wind from right): positive dihedral must generate restoring negative roll moment (Cl_beta < 0)
    v_slip = np.array([15.0, 2.0, 1.3])
    _, m_slip, _ = aero.wing_loads(wing, cg, v_slip, np.zeros(3), 0.03)
    assert m_slip[0] < -0.05

    # Offset V-tail half-panel (|py| > 1e-3) rotates as a single tilted panel without mirroring.
    vtail_r = Wing(span=0.35, area=0.05, incidence=0.0, position=np.array([-0.5, 0.14, -0.1]), mass=0.04, dihedral=np.radians(35.0))
    f_vt, _, _ = aero.wing_loads(vtail_r, cg, v_sym, np.zeros(3), 0.03)
    assert f_vt[1] < -0.05  # right V-tail panel leans inward (-Y)


def test_altitude_hold_uses_custom_pos_p_and_vel_p(wing45):
    """H-4 & N-2: flight.altitude_hold and validate._point_model must embed the exported Q_P_D_POS_P and Q_P_D_VEL_P gains."""
    from dataclasses import replace

    from ardumorph import predict, validate

    t = flight.trim(wing45, 10.0)
    default_hold = flight.altitude_hold(wing45, t)
    custom_hold = flight.altitude_hold(wing45, t, pos_p=0.5, vel_p=2.5)
    assert custom_hold.a[9, 8] == pytest.approx(0.5 * default_hold.a[9, 8])
    assert custom_hold.a[10, 9] == pytest.approx(0.5 * default_hold.a[10, 9])

    p = predict.predict(wing45.spec, iters=40)
    sp = p.speed[-1]
    _, eff_default, loop_default = validate._point_model(replace(p, values={**p.values, "Q_P_D_POS_P": 1.0, "Q_P_D_VEL_P": 5.0}), p.vehicle.min, sp.trims[0], sp.params[0])
    _, eff_scaled, loop_scaled = validate._point_model(replace(p, values={**p.values, "Q_P_D_POS_P": 0.4, "Q_P_D_VEL_P": 2.0}), p.vehicle.min, sp.trims[0], sp.params[0])
    assert not np.allclose(eff_default.u_gyro, eff_scaled.u_gyro, rtol=1e-4, atol=1e-6)
    assert not np.allclose(loop_default, loop_scaled, rtol=1e-4, atol=1e-6)




def test_the_stall_speed_has_the_lift_of_the_main_wing_not_of_the_tail():
    """At the stall the main wing is at its largest lift coefficient. A trimmed horizontal tail (a wing with an elevator,
    less than half the main wing area) carries a down load. Before, its largest lift was added: 8 % low on plane.toml."""
    import math

    from ardumorph.physics import RHO, G

    s = parse_spec(example("plane"))
    main = s.wings[0]
    alpha = np.radians(np.linspace(0.0, 30.0, 301))
    cl_max = float(aero.coefficients(alpha, main.span**2 / main.area, s.cd0)[0].max())
    expected = math.sqrt(2 * 2.4 * G / (RHO * main.area * cl_max))
    assert aero.stall_speed(s, 2.4) == pytest.approx(expected, rel=1e-6)
    flying_wing = parse_spec(example("flying_wing"))
    assert aero.stall_speed(flying_wing, 1.0) < 1e3  # one wing with elevons keeps its lift


def test_the_level_angle_of_attack_near_the_stall_is_on_the_attached_side():
    """The lift has its peak near 13 deg and falls after the stall. A bisection over -15 to 20 deg that tries 15.6 deg
    (stalled, less lift) moved up to 20 deg. The level angle must be the attached-flow angle with lift = weight."""
    import math

    from ardumorph import fixedwing
    from ardumorph.physics import G

    v = analyze(load_spec(Path(__file__).parent.parent / "examples/plane.toml"))
    cg = v.min.cg
    v_ref = 15.0
    r_fw = fixedwing._fw_frame(v.spec)

    def lift(alpha, speed):
        v_spec = r_fw.T @ (speed * np.array([math.cos(alpha), 0.0, math.sin(alpha)]))
        f = r_fw @ aero.wings_loads(v.spec, cg, v_spec, np.zeros(3))[0]  # with the downwash on the tail, as the plant
        return -float(f[2]) * math.cos(alpha) + float(f[0]) * math.sin(alpha)

    alphas = np.radians(np.linspace(0.0, 20.0, 401))
    peak = float(alphas[np.argmax([lift(a, v_ref) for a in alphas])])  # about 11 deg on this wing
    below = peak - math.radians(0.15)  # just below the peak: the first try at 11.25 deg is past it
    speed = v_ref * math.sqrt(v.min.mass * G / lift(below, v_ref))
    assert math.degrees(fixedwing._level_aoa(v, cg, v.min.mass, speed)) == pytest.approx(math.degrees(below), abs=0.1)
    # more weight than the peak lift: the most lift there is (the peak), not a stalled 20 deg
    speed = 0.98 * v_ref * math.sqrt(v.min.mass * G / lift(peak, v_ref))
    assert math.degrees(fixedwing._level_aoa(v, cg, v.min.mass, speed)) == pytest.approx(math.degrees(peak), abs=0.2)


def test_the_level_angle_of_attack_balances_the_weight_with_the_vertical_force():
    """In level flight the body is pitched by alpha: the vertical force is -Fz cos(alpha) + Fx sin(alpha) (the lift). Before,
    the body -Fz (lift cos + drag sin) carried the weight, so the drag held part of it."""
    import math

    from ardumorph import fixedwing
    from ardumorph.physics import G

    v = analyze(load_spec(Path(__file__).parent.parent / "examples/plane.toml"))
    cg, mass, speed = v.min.cg, v.max.mass, 10.0
    alpha = fixedwing._level_aoa(v, cg, mass, speed)
    r_fw = fixedwing._fw_frame(v.spec)
    v_spec = r_fw.T @ (speed * np.array([math.cos(alpha), 0.0, math.sin(alpha)]))
    f = r_fw @ aero.wings_loads(v.spec, cg, v_spec, np.zeros(3))[0]
    assert -f[2] * math.cos(alpha) + f[0] * math.sin(alpha) == pytest.approx(mass * G, rel=1e-4)


def test_the_fixed_wing_pitch_stiffness_has_the_tail_downwash_of_the_plant():
    """fixedwing.py and the SITL plant (aero.loads) must give the same pitch stiffness. Before, fixedwing.py had no downwash
    of the main wing on the tail: on plane.toml the tail lift slope was too large and the static margin too large."""
    import math

    from ardumorph import fixedwing
    from ardumorph.physics import mass_properties

    v = analyze(load_spec(EXAMPLES / "plane.toml"))
    mass, cg, inertia = mass_properties(v.spec, 0.0)
    speed, alpha, eps = 18.0, fixedwing._level_aoa(v, cg, mass, 18.0), math.radians(1.0)
    r_fw = fixedwing._fw_frame(v.spec)
    moment = lambda a: r_fw @ aero.loads(v, cg, r_fw.T @ (speed * np.array([math.cos(a), 0.0, math.sin(a)])), np.zeros(3), np.zeros(0))[1]
    plant = -float((moment(alpha + eps) - moment(alpha - eps))[1]) / (2 * eps * float(np.diag(r_fw @ inertia @ r_fw.T)[1]))
    assert fixedwing._aero_stiffness(v, cg, inertia, speed, alpha)[1] == pytest.approx(plant, rel=1e-3)


def test_the_fixed_wing_pitch_plant_lets_the_flight_path_follow_the_body():
    """The pitch plant of the tune against the aerodynamics of the SITL plant with pitch and plunge. Before, the static
    stiffness held the attitude: plane.toml showed a pitch phase margin of 124 deg where the SITL chirp gives 50 deg."""
    import math

    from ardumorph import fixedwing, sim
    from ardumorph.physics import mass_properties

    v = analyze(load_spec(EXAMPLES / "plane.toml"))
    mass, cg, inertia = mass_properties(v.spec, 0.0)
    speed = 19.8
    alpha, eps = fixedwing._level_aoa(v, cg, mass, speed), math.radians(1.0)
    r_fw = fixedwing._fw_frame(v.spec)
    ka, _, tau = fixedwing._surface_effectiveness(v, cg, inertia, speed)
    damp, stiff = (f(v, cg, inertia, speed, alpha)[:2] for f in (fixedwing._aero_damping, fixedwing._aero_stiffness))
    p = fixedwing._make_rp_plant(v, ka[:2], damp, stiff, fixedwing._path_rate(v, cg, mass, speed, alpha)[:2], tau[:2], np.zeros(2), speed, speed)
    w = 2 * math.pi * np.array([0.15, 0.4, 1.0])
    r = sim.plant_response(sim.discretize(p, v.dt), np.exp(1j * w * v.dt))

    loads = lambda a: aero.loads(v, cg, r_fw.T @ (speed * np.array([math.cos(a), 0.0, math.sin(a)])), np.zeros(3), np.zeros(0))
    force, moment = (r_fw @ (hi - lo) / (2 * eps) for hi, lo in zip(loads(alpha + eps)[:2], loads(alpha - eps)[:2]))
    m_alpha, z_alpha = moment[1] / np.diag(r_fw @ inertia @ r_fw.T)[1], force[2] / (mass * speed)
    # angle of attack' = rate + z_alpha * angle of attack, rate' = -damping * rate + m_alpha * angle of attack + command
    rate = 1 / (1j * w + damp[1] - m_alpha / (1j * w - z_alpha))
    lag = np.abs(r.u_gyro[1] / (p.ka[1] * rate))
    assert lag == pytest.approx(1.0, abs=0.05)  # the rest is the servo lag, near 1 at these frequencies


def test_the_downwash_gives_a_vertical_fin_no_side_force():
    """The downwash turns the airflow down: a vertical fin sees no change of its angle. Before, the fin got the downwash angle
    as a sideslip: plane.toml had a side force of 1.8 N and a yaw moment of 1.1 N m at zero sideslip."""
    import math

    from ardumorph.physics import mass_properties

    v = analyze(load_spec(EXAMPLES / "plane.toml"))
    cg = mass_properties(v.spec, 0.0)[1]
    for alpha in (0.02, 0.08):
        force, moment = aero.wings_loads(v.spec, cg, 18.0 * np.array([math.cos(alpha), 0.0, math.sin(alpha)]), np.zeros(3))
        assert abs(force[1]) < 1e-6 and abs(moment[0]) < 1e-6 and abs(moment[2]) < 1e-6


def test_the_fixed_wing_bending_modes_are_below_the_nyquist_frequency():
    """At the 50 Hz loop of a plane, bending modes at 50 and 100 Hz are above the Nyquist frequency (25 Hz): the loop does
    not see them, so the two flex variants tested nothing. They must be inside the band of the loop."""
    from ardumorph import fixedwing, tune

    base = tune.axis_plants(analyze(load_spec(EXAMPLES / "quad10.toml")), analyze(load_spec(EXAMPLES / "quad10.toml")).min)
    for dt in (1 / 50, 1 / 400):
        p = fixedwing._robust_variants(lambda: base, [()], dt)
        flex = p.flex_hz[p.flex_gain != 0]
        assert len(flex) and (flex < 0.5 / dt).all()


def test_side_by_side_v_tail_panels_do_not_take_each_other_s_downwash():
    """Two V-tail panels at the same x are side by side, not one behind the other. Before, a sideslip of 0.001 rad put the
    wake of one panel on the other: the side force and the yaw moment jumped at zero sideslip."""
    import math

    from ardumorph.physics import mass_properties

    v = analyze(load_spec(EXAMPLES / "tiltrotor.toml"))
    cg = mass_properties(v.spec, 0.0)[1]
    alpha = 0.06

    def at(beta):
        u = 18.0 * np.array([math.cos(alpha) * math.cos(beta), math.sin(beta), math.sin(alpha) * math.cos(beta)])
        return aero.wings_loads(v.spec, cg, u, np.zeros(3))

    (f0, m0), (fp, mp), (fm, mm) = at(0.0), at(1e-3), at(-1e-3)
    # a smooth load changes by equal and opposite amounts for +beta and -beta; a jump does not
    assert abs(fp[1] + fm[1] - 2 * f0[1]) < 1e-3 and abs(mp[2] + mm[2] - 2 * m0[2]) < 1e-3
    assert abs(mp[0] + mm[0] - 2 * m0[0]) < 1e-3 and abs(fp[1] - f0[1]) < 0.1


def test_a_quadplane_cruise_motor_with_a_given_thrust_reaches_cruise():
    """vtol.cruise_motor_thrust_n gives the static thrust of the pusher, not its propeller. Before, the model and the SITL plant
    used the pitch of the low-pitch hover propeller: `quadplane` with 25 N had a top speed below its cruise speed (19 m/s).
    The pusher is sized for cruise, as on a plane: its zero-thrust speed is at least 2 times cruise."""

    from ardumorph.spec import parse_spec

    d = example("quadplane")
    d["vtol"]["cruise_motor_thrust_n"] = 25.0
    v = analyze(parse_spec(d))
    assert aero.max_level_speed(v) > v.spec.cruise  # 13.9 m/s before
    a = sitl.Airframe(v, 0.0)
    assert a._cruise_prop.pitch == pytest.approx(aero.cruise_prop(v.spec, v.prop).pitch)


def test_the_sitl_plant_flies_the_motor_and_propeller_of_a_powered_plane():
    """A powered plane gives its motor, propeller and battery: the model (max_level_speed) uses them as given. Before, the
    SITL plant raised the propeller pitch to the cruise pitch and the thrust to 1.2 times the weight, so an underpowered
    plane flew in SITL while the report warned of a low top speed. Placeholder propulsion keeps the floors."""

    from ardumorph.spec import parse_spec

    d = example("plane")
    powered = d | {"motor": {"kv": 800, "stator_diameter_mm": 22, "stator_height_mm": 6},
                   "prop": {"diameter_in": 7, "pitch_in": 3}, "battery": {"cells": 3}}
    v = analyze(parse_spec(powered))
    a = sitl.Airframe(v, 0.0)
    assert a._cruise_prop.pitch == pytest.approx(v.prop.pitch) and a._cruise_prop.k_t == pytest.approx(v.prop.k_t)
    glider = analyze(load_spec(EXAMPLES / "plane.toml"))
    assert sitl.Airframe(glider, 0.0)._cruise_prop.pitch > glider.prop.pitch  # placeholder: sized for cruise


def test_the_warnings_report_a_stall_in_a_turn_at_airspeed_min():
    """aero.airspeed_min_ms a little below the stall speed passes the 1 g trim, but the 45 deg turn of the pitch-trim check needs
    1.41 times the lift. Before, physics.warnings stopped with a SpecError (app check and report crashed)."""

    from ardumorph import physics
    from ardumorph.spec import parse_spec

    d = example("plane")
    v = analyze(parse_spec(d))
    d["aero"]["airspeed_min_ms"] = round(0.95 * aero.stall_speed(v.spec, v.max.mass), 2)
    w = physics.warnings(analyze(parse_spec(d)))
    assert any("stall" in x.lower() and "turn" in x.lower() for x in w)


def test_a_vertical_fin_puts_no_downwash_on_the_horizontal_tail():
    """The wake of a vertical fin turns the airflow sideways, not down. Before, a fin upstream of the horizontal tail (a
    steep descent with sideslip) gave the tail a downwash angle, so a pitch moment."""
    import dataclasses

    v = analyze(load_spec(EXAMPLES / "plane.toml"))
    fin = next(i for i, w in enumerate(v.spec.wings) if abs(np.cos(w.dihedral)) < 0.1)
    no_fin = dataclasses.replace(v.spec, wings=[w for i, w in enumerate(v.spec.wings) if i != fin])
    # descent with sideslip: the airflow comes from below and the side, the fin (ahead and above the tail) is upstream of it
    u = 18.0 * np.array([0.65, 0.08, -0.75])
    cg = np.zeros(3)
    with_fin = aero.wings_loads(v.spec, cg, u, np.zeros(3))[1]
    alone = aero.wing_loads(v.spec.wings[fin], cg, u, np.zeros(3), v.spec.cd0)[1]
    assert with_fin[1] - alone[1] == pytest.approx(aero.wings_loads(no_fin, cg, u, np.zeros(3))[1][1], abs=1e-9)


def _roll_authority(span_fraction):
    from ardumorph import fixedwing
    from ardumorph.physics import mass_properties

    raw = example("plane")
    raw["surfaces"][0]["span_fraction"] = span_fraction
    v = analyze(parse_spec(raw))
    mass, cg, inertia = mass_properties(v.spec, 0.0)
    return fixedwing._surface_effectiveness(v, cg, inertia, 18.0)[0][0]


def test_a_narrow_or_shifted_aileron_has_the_authority_of_its_span_not_of_the_strip_centres():
    """Strips are 1/6 of a half span wide. Before, an aileron counted the strips with their centre inside it: [0.76, 0.90] held
    none (SpecError: no roll authority) and moving the edges by 0.01 from [0.59, 0.91] to [0.58, 0.92] tripled the authority."""
    narrow, outer = _roll_authority([0.76, 0.90]), _roll_authority([0.0, 1.0])
    assert 0 < narrow < outer
    assert _roll_authority([0.58, 0.92]) / _roll_authority([0.59, 0.91]) == pytest.approx(1.06, abs=0.05)
    assert _roll_authority([0.0, 0.5]) + _roll_authority([0.5, 1.0]) == pytest.approx(outer, rel=1e-9)


@pytest.mark.parametrize("y, dihedral", [(0.15, 35.0), (-0.15, -35.0)])
def test_the_span_fraction_of_an_offset_panel_counts_from_its_root_end(y, dihedral):
    """The inboard half of a V-tail half is span_fraction [0, 0.5], on both sides (the left half has its tip at negative span fraction)."""
    raw = example("plane")
    tail = raw["wings"][1]
    raw["wings"][1] = dict(tail, position_m=[-0.68, y, -0.05], dihedral_deg=dihedral, span_m=0.4, area_m2=0.06)
    w = parse_spec(raw).wings[1]
    pos = aero.wing_geom(w)[4]
    inboard = aero.surface_weights(w, [0.0, 0.5]) > 0.5
    assert inboard.sum() == aero.STRIPS // 2
    assert np.abs(pos[inboard, 1]).max() < np.abs(pos[~inboard, 1]).min()


FAST = {"name": "fast_quad", "frame": {"class": 1, "type": 1, "size_m": 0.24}, "mass": {"min_kg": 2.2, "max_kg": 2.2, "body_size_m": [0.08, 0.08, 0.45]},
        "battery": {"cells": 14, "mass_kg": 0.95, "size_m": [0.05, 0.045, 0.25]},
        "motor": {"kv": 1300, "mass_kg": 0.11, "stator_diameter_mm": 28, "stator_height_mm": 15},
        "prop": {"diameter_in": 5, "pitch_in": 5, "blades": 2}}  # a speed quad with a long body


def _air_moment(v, velocity, omega=(0.0, 0.0, 0.0)):
    w, load = np.full(4, 0.5 * float(v.prop.omega(1.0))), lambda vel, om: aero.loads(v, v.max.cg, np.array(vel), np.array(om), w)[1]
    return load(velocity, omega) - load([0.0] * 3, [0.0] * 3)


@pytest.mark.parametrize("speed, angle, expected", [(60, 5, 1.1), (100, 5, 3.1), (100, 20, 11.3)])
def test_a_long_body_turns_away_from_the_airflow(speed, angle, expected):
    """Slender body theory: q * volume * sin(2 alpha). Before, the plant had no moment, and a fast quad with a long body looked stable without fins."""
    v, a = analyze(parse_spec(FAST)), math.radians(angle)
    assert _air_moment(v, [speed * math.sin(a), 0.0, -speed * math.cos(a)]) == pytest.approx([0.0, expected, 0.0], abs=0.06)  # nose up: more angle
    assert _air_moment(v, [0.0, speed * math.sin(a), -speed * math.cos(a)]) == pytest.approx([-expected, 0.0, 0.0], abs=0.06)
    assert _air_moment(v, [0.0, 0.0, -speed]) == pytest.approx([0.0] * 3, abs=1e-9)
    assert _air_moment(v, [speed, 0.0, 0.0]) == pytest.approx([0.0] * 3, abs=1e-9)  # across the airflow: the stable position


def test_tail_fins_hold_a_long_body():
    fins = lambda area: analyze(parse_spec(FAST | {"aero": {"fin_area_m2": area, "fin_position_m": [0.0, 0.0, 0.25]}}))
    a = math.radians(5)
    flow = [100 * math.sin(a), 0.0, -100 * math.cos(a)]
    small, large = _air_moment(fins(0.002), flow)[1], _air_moment(fins(0.02), flow)[1]
    assert 0 < small < 3.1 and large < 0  # small fins make it less unstable, large fins make it stable
    v = fins(0.02)
    assert _air_moment(v, flow, (0.0, 1.0, 0.0))[1] < large  # and they damp the rotation
    assert not v.spec.body_drag_area_given and v.spec.body_drag_area == analyze(parse_spec(FAST)).spec.body_drag_area


def test_a_fast_quad_with_a_long_body_needs_fins_in_the_plant():
    """The rotors at one speed, nose first at 100 m/s and 1 deg off: the bare body turns sideways, the body with fins comes back."""
    seen = []
    for table in ({}, {"aero": {"fin_area_m2": 0.02, "fin_position_m": [0.0, 0.0, 0.25]}}):
        plant = sitl.Airframe(analyze(parse_spec(FAST | table)), 0.0)
        plant.pos[2], plant.vel[:] = -5000.0, [100 * math.sin(math.radians(1)), 0.0, -100 * math.cos(math.radians(1))]
        for _ in range(300):
            plant.step([1300] * 4, 1e-3)
        x, y = plant.quat[1], plant.quat[2]
        up = np.array([2 * (x * plant.quat[3] + plant.quat[0] * y), 2 * (y * plant.quat[3] - plant.quat[0] * x), 1 - 2 * (x * x + y * y)])
        flow = -plant.vel / np.linalg.norm(plant.vel)
        seen.append(math.degrees(math.acos(min(up @ flow, 1.0))))
    assert seen[0] > 20 and seen[1] < 2


def test_no_example_has_a_long_body():
    for path in sorted(EXAMPLES.glob("*.toml")):
        assert aero.long_body(load_spec(path)) is None, path.name


@pytest.mark.parametrize("name, table, message", [
    ("quad10", {"fin_area_m2": 0.01}, "fin_position_m"), ("quad10", {"fin_position_m": [0, 0, 0.2]}, "fin_area_m2"),
    ("quad10", {"fin_area_m2": 0.0, "fin_position_m": [0, 0, 0.2]}, "fin_area_m2"), ("heli500", {"fin_area_m2": 0.01, "fin_position_m": [0, 0, 0.2]}, "multirotor"),
    ("tandem", {"fin_area_m2": 0.01, "fin_position_m": [0, 0, 0.2]}, "wings"), ("quad10", {}, "body_drag_area_m2")])
def test_wrong_fins_are_refused(name, table, message):
    raw = example(name)
    with pytest.raises(SpecError, match=message):
        parse_spec(raw | {"aero": table if name != "tandem" else raw["aero"] | table})
