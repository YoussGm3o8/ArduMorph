"""Contract tests on exported behavior: what the vehicle flies, and what the firmware accepts."""

import copy
import math
from pathlib import Path

import numpy as np
import pytest
from conftest import example

from ardumorph import aero, coupled, fixedwing, flight, physics, predict, tune
from ardumorph.physics import analyze
from ardumorph.spec import SpecError, load_spec, parse_spec
from ardumorph.spec import complete as spec_complete

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


# Firmware validity of the specification


def _frame(**frame):
    def edit(d):
        d["frame"] = {k: v for k, v in d["frame"].items() if k != "type"} | frame
    return edit


@pytest.mark.parametrize("name, edit, match", [
    ("heli500", lambda d: d.update(controller={"loop_hz": 1000, "fast_rate": True, "gyro_rate_hz": 4000}), "fast_rate"),
    ("quadplane", _frame(**{"class": 8}), None),  # a QuadPlane refuses a single copter
    ("quadplane", _frame(**{"class": 9}), None),  # and a coax copter
    ("quadplane", _frame(**{"class": 10}), None),  # frame class 10 with wings needs a tailsitter
    *[("heli500", lambda d, n=n: d["heli"].update(blades=n), "heli.blades") for n in (0, 1, 17)],
    *[("quad5", lambda d, n=n: d.update(name=n), "name") for n in (".", "..", "a..b")],  # the name cannot leave the output directory
    ("quad5", lambda d: d.setdefault("motor", {}).update(tau_s=40.0), "tau_s"),  # milliseconds are refused
    ("heli500", lambda d: d["heli"].update(dual_separation_m=0.9), "frame.class"),  # a tandem is FRAME_CLASS 11, not 6
    ("heli500", _frame(**{"class": 1, "type": 1}), "frame.class"),  # [heli] gains on a quad frame
    *[("quad5", _frame(**{"class": n, "type": 0}), "frame.class") for n in (6, 11, 13)],  # heli classes need [heli]
    ("tiltrotor", lambda d: d["vtol"].update(tilt_max_deg=45.5), "tilt_max_deg"),  # Q_TILT_MAX is an integer (AP_Int8)
    ("quadplane", lambda d: d["vtol"].update(tilt_type=3), "tilt_type"),  # Q_TILT_TYPE is for a tiltrotor only
])
def test_the_spec_is_refused_where_the_firmware_would_not_accept_it(name, edit, match):
    d = example(name)
    edit(d)
    with pytest.raises(SpecError, match=match):
        parse_spec(d)


# Model


@pytest.mark.parametrize("name", ["plane", "quadplane", "tricopter_tiltrotor"])
def test_straight_cruise_without_sideslip_has_no_side_force(name):
    v = analyze(load_spec(EXAMPLES / f"{name}.toml"))
    _, cg, _ = physics.mass_properties(v.spec, 0.0)
    force, moment = aero.loads(v, cg, np.array([18.0, 0.0, 1.0]), np.zeros(3), np.zeros(len(v.spec.rotors)))
    assert abs(force[1]) < 1e-6 and abs(moment[0]) < 1e-6 and abs(moment[2]) < 1e-6


@pytest.mark.parametrize("hz", [50, 200])
def test_coupled_cost_matches_tune_performance_at_other_loop_rates(hz):
    d = example("wing45")
    d["controller"] = {"loop_hz": hz}
    v = analyze(parse_spec(d))
    points = [(case, flight.trim(v, speed, payload)) for case, payload in ((v.min, 0.0), (v.max, v.spec.mass_max - v.spec.mass_min))
              for speed in (0.0, 14.0)]
    c = coupled.Coupling(v, points, pair=[2, 3, 0, 1])
    q = c.problem()
    params = tune.initial_guess(c.plant, v.dt)
    assert np.allclose(np.asarray(tune.check(c.plant, params, q=q).cost), np.asarray(tune.performance(q, params)), rtol=1e-6)


def test_non_integrating_yaw_damper_with_high_low_frequency_gain_is_stable():
    # L = K ka s / (s^2 + c s + k): +90 deg at low frequency, |L(0.01 Hz)| > 1, all closed-loop poles in the left half plane
    w = 2 * math.pi * np.logspace(-2, 2, 400)
    s = 1j * w
    loop = (0.5 * 80.0 * s / (s**2 + 0.8 * s + 2.25))[None, :]
    assert abs(loop[0, 0]) > 1 and loop[0, 0].real > 0
    assert bool(tune.margins(loop)[2][0])
    # the optimizer reads the stability from _margins_with_slopes: it must agree with margins()
    assert bool(tune._margins_with_slopes(loop, True)[2][0]) and bool(tune._margins_with_slopes(loop, False)[2][0])


def test_override_rotor_does_not_inherit_the_measured_thrust_of_another_prop():
    d = example("tricopter_tiltrotor")
    plain = analyze(parse_spec(copy.deepcopy(d)))
    d.setdefault("prop", {})["thrust_max_n"] = float(plain.prop.k_t * plain.prop.omega(1.0) ** 2)
    v = analyze(parse_spec(d))
    big = [i for i, r in enumerate(v.spec.rotors) if r.prop_diameter is not None]
    assert big
    for i in big:
        assert v.props[i].k_t == pytest.approx(plain.props[i].k_t, rel=1e-6)


def test_per_motor_time_constant_sets_its_rotor_inertia_only():
    d = example("quad5")
    plain = analyze(parse_spec(copy.deepcopy(d)))
    hover = plain.min.hover * plain.factors[:, 3]
    tau0 = float(plain.prop.tau(float(plain.prop.omega(plain.prop.duty(hover[0])))))
    d["motor"]["tau_s"] = 1.2 * tau0
    d["motors"][0]["tau_s"] = 0.8 * tau0
    v = analyze(parse_spec(d))
    j = [pr.rotor_inertia for pr in v.props]
    assert j[0] == pytest.approx(plain.prop.rotor_inertia * 0.8, rel=0.05)
    assert j[1] == pytest.approx(plain.prop.rotor_inertia * 1.2, rel=0.05)


# Exported tunes


def test_helicopter_flies_one_gain_set_that_meets_the_full_limits_at_every_mass():
    d = example("heli500")
    d["mass"]["max_kg"] = 3.2
    p = predict.predict(parse_spec(d), iters=40)
    assert np.array_equal(p.tuned["min"], p.tuned["max"])
    assert p.low == p.high
    for name in ("minimum mass", "middle mass", "maximum mass"):
        pm, gm = p.checks[name]
        assert (np.asarray(pm) >= tune.PM_LIMIT).all() and (np.asarray(gm) >= tune.GM_LIMIT).all(), name


def test_tailsitter_airspeed_min_is_above_the_stall_speed_at_maximum_mass():
    spec = load_spec(EXAMPLES / "wing45.toml")
    p = predict.predict(spec, iters=30, first_flight=True)
    v = p.vehicle
    stall = aero.stall_speed(spec, v.max.mass)
    assert p.values["AIRSPEED_MIN"] >= 1.2 * stall - 1e-9
    assert p.values["Q_ASSIST_SPEED"] >= stall


def test_fixed_wing_checks_six_variants_with_flex_below_nyquist():
    v = analyze(load_spec(EXAMPLES / "plane.toml"))
    assert v.dt == pytest.approx(1 / 50)
    quad = analyze(load_spec(EXAMPLES / "quad5.toml"))
    base = tune.axis_plants(quad, quad.min)
    out = fixedwing._robust_variants(lambda: base, [()], v.dt)
    assert len(out) == 6 * len(base)
    flexed = out.flex_hz[out.flex_gain != 0]
    assert len(flexed) and (flexed < 0.5 / v.dt).all()


@pytest.mark.upset
def test_tailsitter_tune_that_hits_the_ground_is_an_error(monkeypatch, tmp_path):
    from ardumorph import cli, upset
    from ardumorph.spec import TuneError

    monkeypatch.setattr(predict, "WING_LADDER", (None,))
    monkeypatch.setattr(upset, "check", lambda p: upset.Check([], 1.0, 1.0, 0.5 * upset.GROUND))
    with pytest.raises(TuneError, match="ground"):
        predict.predict(load_spec(EXAMPLES / "wing45.toml"), iters=20, first_flight=True)
    out = tmp_path / "out"
    with pytest.raises(SystemExit) as stop:
        cli.main(["predict", str(EXAMPLES / "wing45.toml"), "--iters", "20", "--first-flight", "-o", str(out)])
    assert stop.value.code not in (0, None)
    assert not out.exists()


def test_servo_functions_past_sixteen_channels_are_an_error():
    from dataclasses import replace

    from ardumorph import export

    s = load_spec(EXAMPLES / "tiltrotor.toml")
    rotors = [replace(s.rotors[0], position=np.array([0.3 * math.cos(a), 0.3 * math.sin(a), 0.0]))
              for a in np.linspace(0, 2 * math.pi, 13)[:-1]]
    big = replace(s, rotors=rotors, frame_class=17)
    with pytest.raises(SpecError, match="16"):
        export.servo_functions(big)


# Bicopter tiltrotor: ArduPlane Q_FRAME_CLASS 10 with Q_TILT_TYPE 3 (tiltrotor.cpp, Tiltrotor::bicopter_output)


def test_bicopter_tiltrotor_defaults_to_tilt_type_3_and_refuses_the_others():
    d = example("bicopter_tiltrotor")
    d["vtol"].pop("tilt_type")
    d.pop("tilt")
    s = parse_spec(d)
    assert s.vtol.tilt_type == 3 and math.isclose(math.degrees(s.tilt.max_deflection), 30.0)  # Q_TILT_YAW_ANGLE is 0 to 30
    for change, match in (({"vtol": {"tilt_type": 2}}, "tilt_type = 3"), ({"vtol": {"tilt_mask": 1}}, "tilt_mask"),
                          ({"tilt": {"max_deg": 35}}, "Q_TILT_YAW_ANGLE"), ({"vtol": {"tilt_yaw_angle_deg": 20}}, r"\[tilt\]")):
        e = example("bicopter_tiltrotor")
        for section, values in change.items():
            e[section] |= values
        with pytest.raises(SpecError, match=match):
            parse_spec(e)
    quad = example("tiltrotor")
    quad["vtol"]["tilt_type"] = 3
    with pytest.raises(SpecError, match="frame.class 10"):
        parse_spec(quad)


def test_bicopter_tiltrotor_exports_tilt_type_3_with_its_servos():
    from ardumorph import export

    p = predict.predict(load_spec(EXAMPLES / "bicopter_tiltrotor.toml"), iters=30)
    s = p.vehicle.spec
    assert p.values["FRAME_CLASS"] == 10 and p.values["Q_TILT_TYPE"] == 3  # Q_FRAME_CLASS in the file (params._PLANE)
    assert p.values["Q_TILT_MASK"] == 3
    assert p.values["Q_TILT_YAW_ANGLE"] == pytest.approx(math.degrees(s.tilt.max_deflection))
    assert "Q_TAILSIT_ENABLE" not in p.values or p.values["Q_TAILSIT_ENABLE"] == 0
    fns = sorted(export.servo_functions(s).values())
    assert all(f in fns for f in (73, 74, 75, 76)) and not any(f in fns for f in (33, 34, 41))
    assert "SERVOx_TRIM" in p.report and "Q_TILT_YAW_ANGLE" in p.report


def test_a_frame_class_10_tailsitter_exports_the_hover_rate_feedforward_it_models():
    """Tailsitter::setup sets Q_A_RAT_PIT_FF and Q_A_RAT_YAW_FF to 0.2 for frame class 10. The tune models no hover FF
    there, so the export writes 0 explicitly; a multirotor and a bicopter tiltrotor keep the firmware default (no FF line)."""
    from ardumorph import export

    b = example("bicopter")
    w = example("wing45")
    w.pop("motors", None)
    w |= {k: b[k] for k in ("frame", "mass", "battery", "motor", "prop", "tilt")} | {"vtol": {"type": "tailsitter"}}
    w["wing"] = w["wing"] | {"mass_kg": 0.1}
    w["surfaces"] = [{"type": "elevon", "wing": 0, "span_fraction": [0.2, 0.9], "chord_fraction": 0.25, "max_deg": 20, "tau_s": 0.04}]
    tuned = np.tile([0.1, 0.1, 0.001, 20.0, 20.0, 10.0], (3, 1))

    def ff(name_or_spec):
        v = analyze(parse_spec(name_or_spec) if isinstance(name_or_spec, dict) else load_spec(EXAMPLES / f"{name_or_spec}.toml"))
        assert v.min.ff is None
        return {k: x for k, x in export.scheduled(v, v.min, tuned).items() if k.endswith("_FF")}

    assert ff(w) == {"ATC_RAT_PIT_FF": 0.0, "ATC_RAT_YAW_FF": 0.0}
    assert ff("bicopter") == {} and ff("bicopter_tiltrotor") == {} and ff("quad10") == {}


def test_bicopter_tiltrotor_sitl_servo_is_linear_from_full_forward_to_back():
    """SERVOx_MIN: 90 deg forward; trim: up; SERVOx_MAX: back by Q_TILT_YAW_ANGLE (export.bicopter_tilt_servo). A tilt
    back moves the thrust line behind the CG: nose up."""
    from ardumorph import export, sitl

    v = analyze(load_spec(EXAMPLES / "bicopter_tiltrotor.toml"))
    yaw_deg, trim = export.bicopter_tilt_servo(v.spec)
    ch = {f: int(k[5:-9]) - 1 for k, f in export.servo_functions(v.spec).items()}
    pitch_rate = {}
    for us, back_deg in ((1000, -90.0), ((1000 + trim) / 2, -45.0), (trim, 0.0), ((trim + 2000) / 2, yaw_deg / 2), (2000, yaw_deg)):
        a = sitl.Airframe(v, 0.0)
        a.pos[2] = -20.0
        pwm = [1500.0] * 16
        pwm[ch[73]] = pwm[ch[74]] = 1000 + 1000 * v.min.hover
        pwm[ch[75]] = pwm[ch[76]] = us
        for _ in range(500):
            a.step(pwm, 0.001)
        for axis in a.rotor_axes:
            assert math.degrees(math.atan2(-axis[0], -axis[2])) == pytest.approx(back_deg, abs=0.5), us
        pitch_rate[back_deg] = a.omega[1]
    assert pitch_rate[yaw_deg] > pitch_rate[yaw_deg / 2] > pitch_rate[0.0] + 0.1


def test_bicopter_warnings_name_the_firmware_thrust_cut_and_an_off_centre_cg():
    d = example("bicopter_tiltrotor")
    ws = physics.warnings(analyze(parse_spec(d)))
    assert any("cut the forward thrust" in w for w in ws) and not any("CG is not under the rotors" in w for w in ws)
    d["battery"]["position_m"] = [-0.05, 0.0, -0.08]  # 13 cm aft: about 30 deg of trim tilt for a 30 deg range
    assert any("CG is not under the rotors" in w for w in physics.warnings(analyze(parse_spec(d))))


# Ranges that params.check enforces later are refused when the spec is read


@pytest.mark.parametrize("name, edit, match", [
    ("plane", lambda d: d["aero"].update(airspeed_min_ms=110.0, cruise_ms=130.0, airspeed_max_ms=150.0), "AIRSPEED_MIN"),
    ("plane", lambda d: d["aero"].update(airspeed_max_ms=500.0), "AIRSPEED_MAX"),
])
def test_airspeed_limits_past_the_firmware_range_are_refused(name, edit, match):
    d = example(name)
    edit(d)
    with pytest.raises(SpecError, match=match):
        parse_spec(d)


def test_an_automatic_airspeed_range_stays_inside_the_firmware_range():
    from ardumorph import fixedwing

    d = example("plane")
    for key in ("airspeed_min_ms", "airspeed_max_ms"):
        d["aero"].pop(key)
    d["aero"]["cruise_ms"] = 150.0
    v_min, _, v_max = fixedwing._airspeed_bounds(analyze(parse_spec(d)))
    assert v_min <= 100 and v_max <= 200


@pytest.mark.parametrize("battery, match", [({"cells": 1, "cell_v_min": 1.8}, "MOT_BAT_VOLT_MIN"),
                                            ({"cells": 14, "cell_v_max": 4.6}, "MOT_BAT_VOLT_MAX")])
def test_a_battery_voltage_past_the_firmware_range_is_refused(battery, match):
    d = example("quad5")
    d["battery"].update(battery)
    with pytest.raises(SpecError, match=match):
        parse_spec(d)


def test_more_than_sixteen_custom_motors_are_refused():
    d = example("wing45")
    d.pop("frame")
    d["motors"] = [{"position_m": [0.3 * math.cos(a), 0.3 * math.sin(a), 0.0], "spin": "ccw" if i % 2 else "cw"}
                   for i, a in enumerate(np.linspace(0, 2 * math.pi, 18)[:-1])]
    with pytest.raises(SpecError, match="16 servo channels"):
        parse_spec(d)


def test_a_completed_pure_plane_parses_again_and_a_helicopter_takes_battery_mass():
    """complete() writes motors = [] for a plane: that is no multirotor. A helicopter with [battery] mass and position only
    gets the placeholder cells, as a plane does."""
    plane, _ = spec_complete(example("plane"))
    assert plane["motors"] == [] and parse_spec(plane).rotors == []
    heli = example("heli500")
    heli["battery"] = {"mass_kg": 0.6, "position_m": [0.08, 0.0, 0.0]}
    assert parse_spec(heli).heli is not None
