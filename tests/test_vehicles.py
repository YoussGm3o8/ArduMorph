"""Tests covering all ArduPilot vehicle types, frame layouts, fast rate loops, and fixed-wing / VTOL modes."""

import math
from pathlib import Path

import numpy as np
import pytest
from conftest import example

from ardumorph import app, calibrate, export, params, physics, predict, sitl, spec, tune
from ardumorph.spec import STANDARD_FRAMES, SpecError, load_spec, parse_spec

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


def _base_multirotor(frame_class, frame_type, size_m=0.55):
    return {
        "name": f"frame_{frame_class}_{frame_type}",
        "frame": {"class": frame_class, "type": frame_type, "size_m": size_m},
        "mass": {"min_kg": 1.6, "max_kg": 2.2},
        "motor": {"kv": 800, "stator_diameter_mm": 28, "stator_height_mm": 8},
        "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
        "battery": {"cells": 4},
    }


@pytest.mark.parametrize("key", sorted(STANDARD_FRAMES))
def test_all_standard_frames_analyze_and_mix(key):
    cls, typ = key
    n = len(STANDARD_FRAMES[key])
    # Scale payload & battery mass reasonably for large 10-12 rotor frames so TWR >= 1.6
    d = _base_multirotor(cls, typ, size_m=0.8 if n >= 10 else 0.55)
    d["mass"] = {"min_kg": 0.45 * n, "max_kg": 0.65 * n}
    d["battery"] = {"cells": 6 if n >= 8 else 4}
    spec = parse_spec(d)
    v = physics.analyze(spec)
    assert v.factors.shape == (n, 4)
    assert np.all(np.isfinite(v.factors))
    assert np.all(v.min.ka > 0)
    assert v.min.twr > 1.5
    values = export.fixed(v) | export.scheduled(v, v.min, tune.initial_guess(tune.axis_plants(v, v.min), v.dt))
    assert values["FRAME_CLASS"] == cls and values["FRAME_TYPE"] == typ


@pytest.mark.parametrize(("frame_type", "rear_yaw_signs"), [(4, (-1.0, 1.0)), (5, (1.0, -1.0))])
def test_vtail_and_atail_match_ardupilot_motors_matrix(frame_type, rear_yaw_signs):
    """B-1: Quad V-Tail (1,4) and A-Tail (1,5) must match AP_MotorsMatrix.cpp positions, spins, cant axes, and CW test order."""
    d = _base_multirotor(1, frame_type, size_m=0.60)
    v = physics.analyze(parse_spec(d))
    rotors = v.spec.rotors
    radius = 0.30
    # MOT_1 Front-Right (+60 deg), MOT_2 Rear-Left (-160 deg), MOT_3 Front-Left (-60 deg), MOT_4 Rear-Right (+160 deg)
    assert rotors[0].position[0] > 0 and rotors[0].position[1] > 0
    assert rotors[1].position[0] == pytest.approx(-0.94 * radius) and rotors[1].position[1] == pytest.approx(-0.34 * radius)
    assert rotors[2].position[0] > 0 and rotors[2].position[1] < 0
    assert rotors[3].position[0] == pytest.approx(-0.94 * radius) and rotors[3].position[1] == pytest.approx(0.34 * radius)
    # Opposing front motor spins for zero net hover reaction torque
    assert rotors[0].spin == 1 and rotors[2].spin == -1
    # ArduPilot CW testing order from +X: MOT_1 (A), MOT_4 (B), MOT_2 (C), MOT_3 (D)
    cw_order = sorted(range(4), key=lambda i: math.atan2(rotors[i].position[1], rotors[i].position[0]) % (2 * math.pi))
    assert cw_order == [0, 3, 1, 2]
    # Cant axis yaw torque matches ArduPilot yaw_fac sign for both rear motors
    b = physics.effectiveness(v.spec, v.prop, v.min.cg, v.derate, v.props)
    assert b[2, 1] * rear_yaw_signs[0] > 0 and b[2, 3] * rear_yaw_signs[1] > 0
    assert abs(b[2, 0] + b[2, 2]) < 1e-9  # front motors cancel hover reaction torque


def test_heterogeneous_per_motor_overrides():
    d = {
        "name": "hetero_quad",
        "mass": {"min_kg": 1.6, "max_kg": 2.0},
        "motor": {"kv": 900, "stator_diameter_mm": 22, "stator_height_mm": 16},
        "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
        "battery": {"cells": 4},
        "motors": [
            {"position_m": [0.22, 0.22, 0.0], "spin": "ccw", "diameter_in": 12.0, "thrust_max_n": 18.0},
            {"position_m": [-0.22, -0.22, 0.0], "spin": "ccw", "diameter_in": 12.0, "thrust_max_n": 18.0},
            {"position_m": [0.22, -0.22, 0.0], "spin": "cw", "kv": 950, "tau_s": 0.03},
            {"position_m": [-0.22, 0.22, 0.0], "spin": "cw", "kv": 950, "tau_s": 0.03},
        ],
    }
    v = physics.analyze(parse_spec(d))
    assert v.props is not None and len(v.props) == 4
    assert v.spec.rotors[0].prop_diameter > v.spec.prop_diameter
    assert v.props[0].k_t > v.props[2].k_t
    b = physics.effectiveness(v.spec, v.prop, v.min.cg, v.derate, v.props)
    # the wrench the motors make: each motor gives slope N for one unit of output at hover (the props differ)
    x = np.clip(v.min.hover * v.factors[:, 3], 1e-3, 1 - 1e-3)
    slope = (physics._thrust_vec(v.prop, v.props, x + 1e-3) - physics._thrust_vec(v.prop, v.props, x - 1e-3)) / 2e-3
    wrench = b @ (slope[:, None] * v.factors)
    scale = np.abs(np.diag(wrench))
    off = np.abs(wrench - np.diag(np.diag(wrench))) / scale[None, :]
    assert off.max() < 0.03
    moment = b[:3] @ physics._thrust_vec(v.prop, v.props, v.min.hover * v.factors[:, 3])  # hover: no moment
    assert np.abs(moment / scale[:3]).max() < 0.03


def test_fast_rate_and_custom_loop_rate_export():
    d = _base_multirotor(1, 1)
    d["controller"] = {"loop_hz": 1000, "fast_rate": True, "gyro_rate_hz": 2000}
    v = physics.analyze(parse_spec(d))
    assert v.dt == pytest.approx(1.0 / 1000.0)
    fixed_fast = export.fixed(v)
    assert fixed_fast["FSTRATE_ENABLE"] == 1 and fixed_fast["FSTRATE_DIV"] == 2
    assert "SCHED_LOOP_RATE" not in fixed_fast
    assert fixed_fast["SCR_HEAP_SIZE"] == 139264

    d["controller"] = {"loop_hz": 250, "fast_rate": False}
    v_slow = physics.analyze(parse_spec(d))
    fixed_slow = export.fixed(v_slow)
    assert fixed_slow["SCHED_LOOP_RATE"] == 250
    assert "FSTRATE_ENABLE" not in fixed_slow

    # H1: loop_hz > 400 without fast_rate is rejected; fast_rate on ArduPlane/VTOL is rejected
    d["controller"] = {"loop_hz": 800, "fast_rate": False}
    with pytest.raises(SpecError, match="50 to 400"):
        parse_spec(d)
    qp_raw = example("quadplane")
    qp_raw["controller"] = {"loop_hz": 800, "fast_rate": True}
    with pytest.raises(SpecError, match="ArduCopter only"):
        parse_spec(qp_raw)
    # H2: assist_speed_ms >= airspeed_min_ms is rejected
    qp_bad = example("quadplane")
    qp_bad["vtol"]["assist_speed_ms"] = 13.5
    with pytest.raises(SpecError, match="assist_speed_ms"):
        parse_spec(qp_bad)
    # without airspeed_min_ms, predict checks assist_speed_ms against the computed AIRSPEED_MIN
    qp_auto = example("quadplane")
    del qp_auto["aero"]["airspeed_min_ms"]
    qp_auto["vtol"]["assist_speed_ms"] = 18.0
    with pytest.raises(SpecError, match="assist_speed_ms"):
        predict.predict(parse_spec(qp_auto), iters=5)


def test_a_tailsitter_wing_needs_an_incidence_of_20_deg_or_more():
    raw = example("quadplane")
    raw["vtol"] = {"type": "tailsitter"}
    with pytest.raises(SpecError, match="incidence"):
        parse_spec(raw)


def test_fixed_wing_airspeed_limits_are_integers():
    p = predict.predict(load_spec(EXAMPLES / "plane.toml"), iters=5)
    for name in ("AIRSPEED_MIN", "AIRSPEED_MAX"):
        assert isinstance(p.values[name], int), (name, p.values[name])


def test_max_level_speed_and_airspeed_max_from_thrust_drag():
    from ardumorph import aero, fixedwing

    # Multirotor and QuadPlane without cruise_motor_thrust_n have no forward thrust data
    assert aero.max_level_speed(physics.analyze(load_spec(EXAMPLES / "quad5.toml"))) is None
    raw = example("quadplane")
    del raw["vtol"]["cruise_motor_thrust_n"]
    assert aero.max_level_speed(physics.analyze(parse_spec(raw))) is None

    # the winged examples reach their cruise airspeed: below it, TECS pitches the nose to hold the minimum airspeed
    for name in ("quadplane", "tiltrotor", "tricopter_tiltrotor"):
        v = physics.analyze(load_spec(EXAMPLES / f"{name}.toml"))
        assert aero.max_level_speed(v) > 1.02 * v.spec.cruise, name

    # Planes without [motor], [prop] and [battery] have placeholder propulsion: no top speed
    for name in ("plane", "flying_wing"):
        assert aero.max_level_speed(physics.analyze(load_spec(EXAMPLES / f"{name}.toml"))) is None
    # Winged examples with forward motors have finite Vmax; wing45 and tandem exceed cruise
    for name in ("tiltrotor", "tricopter_tiltrotor", "wing45", "tandem"):
        v = physics.analyze(load_spec(EXAMPLES / f"{name}.toml"))
        v_max = aero.max_level_speed(v)
        assert v_max is not None and math.isfinite(v_max) and v_max > 0.0, (name, v_max)
        if name in ("wing45", "tandem"):
            assert v_max > v.spec.cruise, (name, v_max, v.spec.cruise)
            _, cruise, v_hi = fixedwing._airspeed_bounds(v)
            assert round(v_hi) <= 0.95 * v_max + 1.0

    # Powered plane, QuadPlane (with cruise_motor_thrust_n) and tiltrotor (cruise pitch) exceed cruise
    plane_raw = example("plane")
    del plane_raw["aero"]["airspeed_max_ms"]
    plane_raw["motor"] = {"kv": 1350, "resistance_ohm": 0.05, "no_load_current_a": 0.5, "mass_kg": 0.08, "stator_diameter_mm": 28}
    plane_raw["prop"] = {"diameter_in": 10, "pitch_in": 8.0, "blades": 2, "mass_kg": 0.02}
    plane_raw["battery"] = {"cells": 4, "mass_kg": 0.35}
    v_plane_lo = physics.analyze(parse_spec({**plane_raw, "aero": {**plane_raw["aero"], "cd0": 0.02}}))
    v_plane_hi = physics.analyze(parse_spec({**plane_raw, "aero": {**plane_raw["aero"], "cd0": 0.05}}))
    vm_lo, vm_hi = aero.max_level_speed(v_plane_lo), aero.max_level_speed(v_plane_hi)
    assert vm_lo > v_plane_lo.spec.cruise
    assert vm_hi < vm_lo

    p_lo = predict.predict(v_plane_lo.spec, iters=20)
    p_hi = predict.predict(v_plane_hi.spec, iters=20)
    assert p_hi.values["AIRSPEED_MAX"] < p_lo.values["AIRSPEED_MAX"]
    assert p_hi.values["AIRSPEED_MAX"] <= 0.95 * vm_hi + 1.0
    assert p_hi.values["AIRSPEED_MIN"] < p_hi.values["AIRSPEED_CRUISE"] < p_hi.values["AIRSPEED_MAX"]
    assert "Stall speed at maximum mass" in p_lo.report
    assert "Max level speed at maximum mass" in p_lo.report

    qp_raw = example("quadplane")
    qp_raw["vtol"]["cruise_motor_thrust_n"] = 25.0
    qp_raw["prop"]["pitch_in"] = 7.5
    qp_raw["battery"]["cells"] = 6
    v_qp_fwd = physics.analyze(parse_spec(qp_raw))
    assert aero.max_level_speed(v_qp_fwd) > v_qp_fwd.spec.cruise

    tr_raw = example("tiltrotor")
    tr_raw["prop"]["pitch_in"] = 7.5
    tr_raw["battery"]["cells"] = 6
    v_tr_fwd = physics.analyze(parse_spec(tr_raw))
    assert aero.max_level_speed(v_tr_fwd) > v_tr_fwd.spec.cruise

    # Unreachable cruise emits a warning in physics.warnings and in the report rather than raising
    weak = {**plane_raw, "motor": {**plane_raw["motor"], "kv": 600}, "prop": {**plane_raw["prop"], "pitch_in": 5.0}}
    v_weak = physics.analyze(parse_spec(weak))
    assert aero.max_level_speed(v_weak) < v_weak.spec.cruise
    assert any("Low top speed" in w for w in physics.warnings(v_weak))
    p_def = predict.predict(v_weak.spec, iters=5)
    assert "Low top speed" in p_def.report
    assert p_def.values["AIRSPEED_MIN"] < p_def.values["AIRSPEED_CRUISE"] < p_def.values["AIRSPEED_MAX"]
    # no warning for placeholder propulsion
    assert not any("Low top speed" in w for w in physics.warnings(physics.analyze(load_spec(EXAMPLES / "plane.toml"))))


def test_tricopter_y6_predict_and_export():
    tri_spec = load_spec(EXAMPLES / "tricopter.toml")
    tri = predict.predict(tri_spec, iters=120)
    assert tri.values["FRAME_CLASS"] == 7
    assert tri.values["MOT_YAW_SV_ANGLE"] == pytest.approx(30.0)
    # AP_MotorsTri hardcoded factors: equal throttle 1.0 and +-0.5 pitch factors (not pinv 0.25/0.25/-0.5)
    assert np.allclose(tri.vehicle.factors[:, 1], [0.5, 0.5, -0.5])
    assert np.allclose(tri.vehicle.factors[:, 3], [1.0, 1.0, 1.0])
    for pm, gm in tri.checks.values():
        assert (pm >= tune.PM_CROSS_LIMIT).all() and (gm >= tune.GM_CROSS_LIMIT).all()

    # Severely unbalanced heterogeneous tricopter on FRAME_CLASS = 7 must be rejected
    bad_tri = {
        "name": "bad_tri", "frame": {"class": 7, "type": 0, "size_m": 0.6},
        "mass": {"min_kg": 1.6, "max_kg": 1.8},
        "motor": {"kv": 900, "stator_diameter_mm": 22, "stator_height_mm": 12},
        "prop": {"diameter_in": 8, "pitch_in": 4.0, "blades": 2}, "battery": {"cells": 4},
        "motors": [{"index": 3, "diameter_in": 15, "pitch_in": 6.0, "kv": 850, "stator_diameter_mm": 35, "stator_height_mm": 14}],
    }
    with pytest.raises(spec.SpecError, match="pitch trim"):
        physics.analyze(parse_spec(bad_tri))

    y6 = predict.predict(load_spec(EXAMPLES / "y6.toml"), iters=120)
    assert y6.values["FRAME_CLASS"] == 5 and y6.values["FRAME_TYPE"] == 10
    assert "Phase margin" in y6.report


@pytest.mark.parametrize(
    ("frame_class", "extra"),
    [
        (8, {"vanes": {"area_m2": 0.028, "arm_m": 0.18, "max_deg": 28, "tau_s": 0.04}}),
        (9, {"vanes": {"area_m2": 0.028, "arm_m": 0.18, "max_deg": 28, "tau_s": 0.04}}),
        (10, {"tilt": {"max_deg": 35, "tau_s": 0.04}}),
    ],
)
def test_non_matrix_frames_predict(frame_class, extra):
    d = {
        "name": f"non_matrix_{frame_class}",
        "frame": {"class": frame_class, "type": 0, "size_m": 0.50},
        "mass": {"min_kg": 0.9 if frame_class == 8 else 1.2, "max_kg": 1.1 if frame_class == 8 else 1.5},
        "motor": {"kv": 1100, "stator_diameter_mm": 22, "stator_height_mm": 16},
        "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
        "battery": {"cells": 4},
        **extra,
    }
    p = predict.predict(parse_spec(d), iters=120)
    assert p.values["FRAME_CLASS"] == frame_class
    assert (p.checks["minimum mass"][0] >= tune.PM_LIMIT).all()
    assert (p.checks["minimum mass"][1] >= tune.GM_LIMIT).all()


def test_traditional_and_tandem_helicopter():
    heli = predict.predict(load_spec(EXAMPLES / "heli500.toml"), iters=120)
    assert heli.values["FRAME_CLASS"] == 6
    assert heli.values["INS_HNTCH_MODE"] == 0 and heli.values["INS_HNTCH_REF"] == 1.0
    assert "ATC_RAT_RLL_FF" in heli.values and "ATC_RAT_PIT_FF" in heli.values
    assert "MOT_SPIN_MIN" not in heli.values and "MOT_THST_EXPO" not in heli.values
    assert "Main rotor head speed" in heli.report and "arducopter-heli" in heli.report
    assert "lambda = 0" in heli.report
    assert "hub_stiffness_nm_rad" in heli.report
    for ax in ("RLL", "PIT"):
        assert heli.values[f"ATC_RAT_{ax}_P"] <= 0.35
        assert heli.values[f"ATC_RAT_{ax}_I"] <= 0.6
        assert heli.values[f"ATC_RAT_{ax}_D"] <= 0.03
        assert 0.05 <= heli.values[f"ATC_RAT_{ax}_FF"] <= 0.5
        assert 5.0 <= heli.values[f"ATC_RAT_{ax}_FLTT"] <= 50.0
        assert 5.0 <= heli.values[f"ATC_RAT_{ax}_FLTD"] <= 50.0
        assert 5.0 <= heli.values[f"ATC_RAT_{ax}_FLTE"] <= 50.0
    assert heli.values["ATC_RAT_YAW_P"] <= 0.60
    assert heli.values["ATC_RAT_YAW_I"] <= 0.20
    assert heli.values["ATC_RAT_YAW_FF"] == 0.0
    assert 0.15 <= heli.vehicle.min.hover <= 0.65
    for name, (pm, gm) in heli.checks.items():
        lim_pm, lim_gm = (tune.PM_CROSS_LIMIT, tune.GM_CROSS_LIMIT) if predict.kind(name) == "cross" else (tune.PM_LIMIT, tune.GM_LIMIT)
        assert (pm >= lim_pm).all() and (gm >= lim_gm).all()

    # FBL rigid head produces significantly higher cyclic authority than teetering head
    raw_heli = example("heli500")
    raw_teet = {**raw_heli, "heli": {**raw_heli["heli"], "head_type": "teetering"}}
    v_teet = physics.analyze(parse_spec(raw_teet))
    assert heli.vehicle.min.ka[0] > 3.0 * v_teet.min.ka[0]
    # ESC telemetry gives the speed of the motor, not of the head: the notch stays at the head speed
    raw_rpm = {**raw_heli, "esc": {"telemetry": True}}
    assert export.notch(physics.analyze(parse_spec(raw_rpm)), True) == export.notch(heli.vehicle, False)
    assert "ATC_HOVR_ROL_TRM" not in heli.values and export.fixed(physics.analyze(parse_spec(example("heli_tandem"))))["ATC_HOVR_ROL_TRM"] == 0

    checked = app.check(raw_heli)
    assert checked["motors"] == [] and checked["prop_m"] == pytest.approx(0.97)

    # Tandem dual-rotor helicopter
    tandem_d = {
        "name": "tandem_heli",
        "frame": {"class": 11, "type": 0},
        "mass": {"min_kg": 3.8, "max_kg": 4.8},
        "heli": {
            "rotor_diameter_m": 0.95, "blades": 2, "blade_chord_m": 0.045, "blade_mass_kg": 0.07,
            "head_rpm": 2100, "cyclic_max_deg": 8, "collective_max_deg": 12, "servo_tau_s": 0.03,
            "rotor_height_m": 0.14, "dual_separation_m": 0.90,
        },
    }
    tandem = predict.predict(parse_spec(tandem_d), iters=120)
    assert tandem.values["FRAME_CLASS"] == 11
    assert tandem.values["INS_HNTCH_MODE"] == 0 and tandem.values["INS_HNTCH_REF"] == 1.0
    assert (tandem.checks["minimum mass"][0] >= tune.PM_LIMIT).all()


@pytest.mark.parametrize("name", ["plane", "flying_wing"])
def test_fixed_wing_predict_and_app(name):
    raw = example(f"{name}")
    spec = parse_spec(raw)
    p = predict.predict(spec, iters=120)
    fw_pm, fw_gm = p.checks["fixed-wing envelope"]
    assert (fw_pm >= tune.PM_LIMIT).all() and (fw_gm >= tune.GM_LIMIT).all()
    for key in ("RLL_RATE_P", "RLL_RATE_I", "RLL_RATE_D", "RLL_RATE_FF", "RLL2SRV_TCONST",
                "PTCH_RATE_P", "PTCH_RATE_I", "PTCH_RATE_D", "PTCH_RATE_FF", "PTCH2SRV_TCONST",
                "AIRSPEED_MIN", "AIRSPEED_CRUISE", "AIRSPEED_MAX", "SCALING_SPEED", "SCHED_LOOP_RATE"):
        assert key in p.values
    fw = export.firmware_values(p.vehicle, p.values)
    assert fw["SCHED_LOOP_RATE"] == 50
    assert "SCR_ENABLE" not in fw and "SCR_HEAP_SIZE" not in fw and "FSTRATE_ENABLE" not in fw
    assert set(export.files(p.vehicle, p.values, p.script, p.report)) == {"ardumorph.param", "report.md"}
    assert "ArduPlane fixed-wing" in p.report

    res = app.tune(raw, first_flight=False, iters=120)
    assert res["motors"] == [] and res["wing"] is True
    assert min(res["phase_margin"]) >= tune.PM_LIMIT


def test_quadplane_tiltrotor_and_surface_tailsitter():
    qp = predict.predict(load_spec(EXAMPLES / "quadplane.toml"), iters=120)
    assert qp.values["Q_ENABLE"] == 1 and qp.values["Q_TILT_ENABLE"] == 0 and qp.values["Q_TAILSIT_ENABLE"] == 0
    assert "view = 0," in qp.script
    assert (qp.checks["fixed-wing envelope"][0] >= tune.PM_LIMIT).all()
    assert (qp.checks["minimum mass"][0] >= tune.PM_LIMIT).all()

    tr = predict.predict(load_spec(EXAMPLES / "tiltrotor.toml"), iters=120)
    assert tr.values["Q_ENABLE"] == 1 and tr.values["Q_TILT_ENABLE"] == 1 and tr.values["Q_TILT_MASK"] == 5
    assert tr.values["YAW2SRV_DAMP"] > 0
    assert "view = 0," in tr.script
    assert (tr.checks["fixed-wing envelope"][0] >= tune.PM_LIMIT).all()

    # Control-surface tailsitter
    ts_d = example("wing45")
    ts_d["name"] = "surface_tailsitter"
    ts_d["vtol"] = {"type": "tailsitter"}
    ts_d["surfaces"] = [{"type": "elevon", "wing": 0, "span_fraction": [0.3, 0.9], "chord_fraction": 0.25, "max_deg": 20.0, "tau_s": 0.04}]
    ts = predict.predict(parse_spec(ts_d), iters=120)
    assert ts.values["Q_TAILSIT_ENABLE"] == 1
    assert "view = 0," not in ts.script
    assert "`Q_TRIM_PITCH = -45`" in ts.report  # the GCS range note, as for a motor-only tailsitter


def test_winged_first_flight_and_hover_calibration(monkeypatch):
    wing_raw = example("wing45")
    p_first = predict.predict(parse_spec(wing_raw), iters=120, first_flight=True)
    assert p_first.factor <= 1.0
    for name, (pm, gm) in p_first.checks.items():
        short_time = predict.kind(name) != "own"
        pm_lim, gm_lim = (tune.PM_CROSS_LIMIT, tune.GM_CROSS_LIMIT) if short_time else (tune.PM_LIMIT, tune.GM_LIMIT)
        assert (pm >= pm_lim).all() and (gm >= gm_lim).all()

    v_wing = physics.analyze(parse_spec(wing_raw))
    fake_meas = calibrate.Measured(hover=v_wing.min.hover * 1.05, ka=np.array([1.05, 0.95, 1.02]), tau=1.08)
    monkeypatch.setattr(calibrate, "measure", lambda _v, _log: fake_meas)
    updated, meas = calibrate.calibrate(wing_raw, "unused.bin")
    assert meas is fake_meas
    assert "thrust_max_n" in updated["prop"] and "tau_s" in updated["motor"] and "inertia_kgm2" in updated["mass"]

    plane_raw = example("plane")
    with pytest.raises(calibrate.LogError, match="lift rotors"):
        calibrate.calibrate(plane_raw, "unused.bin")


def test_tricopter_tiltrotor_heterogeneous_rear_motor():
    s = spec.load_spec(EXAMPLES / "tricopter_tiltrotor.toml")
    assert len(s.rotors) == 3
    assert s.rotors[0].prop_diameter is None
    assert s.rotors[2].prop_diameter == pytest.approx(14 * 0.0254)
    assert s.rotors[2].motor_mass != s.rotors[2].prop_mass
    v = physics.analyze(s)
    assert v.props is not None
    # Larger rear motor slows pitch lag relative to roll (front motors only)
    assert v.min.tau_axes is not None and v.min.tau_axes[1] > v.min.tau_axes[0]
    p = predict.predict(s, iters=120)
    params.check(p.values)
    assert p.values["Q_TILT_ENABLE"] == 1 and p.values["Q_TILT_MASK"] == 3
    for name, (pm, gm) in p.checks.items():
        if predict.kind(name) == "own":
            assert (pm >= 45.0).all() and (gm >= 6.0).all(), (name, pm, gm)


def test_frame_motor_override_validation():
    base = {
        "name": "bad_ov",
        "frame": {"class": 7, "type": 0, "size_m": 0.6},
        "mass": {"min_kg": 1.2, "max_kg": 1.4},
        "battery": {"cells": 4},
        "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16},
        "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
    }
    with pytest.raises(spec.SpecError, match="index"):
        spec.parse_spec({**base, "motors": [{"index": 4, "diameter_in": 12}]})
    with pytest.raises(spec.SpecError, match="position_m"):
        spec.parse_spec({**base, "motors": [{"index": 3, "position_m": [-0.3, 0.0, 0.0], "spin": "cw"}]})


def test_glauert_tau_f_flying_wing_pitch_authority_and_90deg_tailsitter():
    from ardumorph import fixedwing

    # B4: Glauert tau_f must increase monotonically with chord fraction and match thin-airfoil theory
    vals = [fixedwing.glauert_tau_f(e) for e in (0.05, 0.25, 0.50, 1.0)]
    assert vals == sorted(vals)
    assert vals[0] == pytest.approx(0.282, abs=0.01)
    assert vals[1] == pytest.approx(0.609, abs=0.01)
    assert vals[-1] == pytest.approx(1.0, abs=1e-6)

    # B4: Flying wing pitch authority comes from Cm_delta even at 0 deg incidence
    fw_raw = example("flying_wing")
    fw_raw["wings"][0]["incidence_deg"] = 0.0
    fw_raw["wings"][0]["sweep_deg"] = 18.0
    v_fw = physics.analyze(parse_spec(fw_raw))
    _, cg, inertia = physics.mass_properties(v_fw.spec, 0.0)
    ka, active, _ = fixedwing._surface_effectiveness(v_fw, cg, inertia, v_fw.spec.cruise)
    assert active[0] and active[1]
    assert ka[1] > 50.0, f"expected realistic flying wing pitch authority, got {ka[1]}"

    # B5: 90 deg vertical control-surface tailsitter must rotate into FW frame and tune cleanly
    ts90 = example("wing45")
    ts90["name"] = "tailsitter_90"
    ts90["wing"]["incidence_deg"] = 90.0
    ts90["wing"]["position_m"] = [0.0, 0.0, 0.04]
    ts90["vtol"] = {"type": "tailsitter"}
    ts90["surfaces"] = [{"type": "elevon", "wing": 0, "span_fraction": [0.25, 0.9], "chord_fraction": 0.25, "max_deg": 20.0, "tau_s": 0.04}]
    p90 = predict.predict(parse_spec(ts90), iters=120)
    assert p90.values["Q_TAILSIT_ENABLE"] == 1
    assert -5.0 <= p90.values["PTCH_TRIM_DEG"] <= 15.0
    assert (p90.checks["fixed-wing envelope"][0] >= tune.PM_LIMIT).all()
    assert (p90.checks["fixed-wing envelope"][1] >= tune.GM_LIMIT).all()


def test_tricopter_plusrev_vectored_yaw_coax_bicopter_and_override_mass():
    # H7.1: Tricopter PLUSREV (7, 6) has 1 front motor (0 deg) and 2 rear motors (+-120 deg)
    d_rev = _base_multirotor(7, 6)
    s_rev = parse_spec(d_rev)
    assert s_rev.rotors[2].position[0] > 0 and abs(s_rev.rotors[2].position[1]) < 1e-6
    assert s_rev.rotors[0].position[0] < 0 and s_rev.rotors[1].position[0] < 0

    # H7.3: Vectored-yaw tricopter tiltrotor exports Q_TILT_YAW_ANGLE, not Q_M_YAW_SV_ANGLE
    tri_vt = predict.predict(load_spec(EXAMPLES / "tricopter_tiltrotor.toml"), iters=120)
    fw_vals = export.firmware_values(tri_vt.vehicle, tri_vt.values)
    assert fw_vals["Q_TILT_YAW_ANGLE"] == pytest.approx(25.0)
    assert "Q_M_YAW_SV_ANGLE" not in fw_vals
    assert (tri_vt.checks["minimum mass"][0] >= tune.PM_LIMIT).all()

    # H7.4: CoaxCopter (9) yaw uses differential motor torque (tau_z > 0), SingleCopter (8) uses vanes
    base_nm = {
        "name": "nm", "mass": {"min_kg": 1.1, "max_kg": 1.3},
        "motor": {"kv": 1100, "stator_diameter_mm": 22, "stator_height_mm": 16},
        "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2}, "battery": {"cells": 4},
        "vanes": {"area_m2": 0.028, "arm_m": 0.18, "max_deg": 28, "tau_s": 0.04},
    }
    v_single = physics.analyze(parse_spec({**base_nm, "mass": {"min_kg": 0.8, "max_kg": 0.95}, "frame": {"class": 8, "type": 0, "size_m": 0.5}}))
    v_coax = physics.analyze(parse_spec({**base_nm, "frame": {"class": 9, "type": 0, "size_m": 0.5}}))
    assert v_single.min.tau_z == 0.0 and v_single.min.tau_axes[2] == pytest.approx(0.04)
    assert v_coax.min.tau_z > 0.0 and v_coax.min.tau_axes[2] != pytest.approx(0.04)

    # H7.5: Bicopter respects tilt.cg_below_rotors_m and warns when omitted
    bi_base = {
        "name": "bi", "frame": {"class": 10, "type": 0, "size_m": 0.5},
        "mass": {"min_kg": 1.2, "max_kg": 1.4},
        "motor": {"kv": 1100, "stator_diameter_mm": 22, "stator_height_mm": 16},
        "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2}, "battery": {"cells": 4},
        "tilt": {"max_deg": 35, "tau_s": 0.04},
    }
    v_bi_default = physics.analyze(parse_spec(bi_base))
    assert any("cg_below_rotors_m" in w for w in physics.warnings(v_bi_default))
    v_bi_10 = physics.analyze(parse_spec({**bi_base, "tilt": {**bi_base["tilt"], "cg_below_rotors_m": 0.10}}))
    v_bi_20 = physics.analyze(parse_spec({**bi_base, "tilt": {**bi_base["tilt"], "cg_below_rotors_m": 0.20}}))
    # the pitch moment doubles with the depth; the higher rotors also add pitch inertia
    assert v_bi_20.min.ka[1] * v_bi_20.min.inertia[1] == pytest.approx(2.0 * v_bi_10.min.ka[1] * v_bi_10.min.inertia[1], rel=0.02)

    # L2: Per-motor heavy overrides reduce estimated battery.mass_kg instead of triggering body <= 0
    d_het = {
        "name": "compact_het", "frame": {"class": 7, "type": 0, "size_m": 0.6},
        "mass": {"min_kg": 1.2, "max_kg": 1.3},
        "motor": {"kv": 900, "stator_diameter_mm": 22, "stator_height_mm": 8},
        "prop": {"diameter_in": 8, "pitch_in": 4.0, "blades": 2}, "battery": {"cells": 4},
        "motors": [{"index": 3, "diameter_in": 15, "pitch_in": 6.0, "kv": 380, "stator_diameter_mm": 40, "stator_height_mm": 14, "motor_mass_kg": 0.45}],
    }
    v_het = physics.analyze(parse_spec(d_het))
    assert v_het.spec.battery_mass < 0.3 * 1.2


def test_non_matrix_tau_motor_and_heterogeneous_warnings():
    # H8: motor.tau_s must apply on non-matrix frames without double-scaling shared Propulsion objects
    tri = _base_multirotor(7, 0)
    v_nom = physics.analyze(parse_spec(tri))
    tri_cal = {**tri, "motor": {**tri["motor"], "tau_s": 0.06}}
    v_cal = physics.analyze(parse_spec(tri_cal))
    assert v_cal.min.tau_m == pytest.approx(0.06, rel=0.05)
    assert v_cal.min.tau_m != pytest.approx(v_nom.min.tau_m, rel=0.05)

    # H8: Heterogeneous prop overlap uses (d_i + d_j)/2, tip speed checks override rotors, and notch widens without ESC telem
    d_het = {
        "name": "het_warn", "frame": {"class": 7, "type": 0, "size_m": 0.30},
        "mass": {"min_kg": 1.6, "max_kg": 1.8},
        "motor": {"kv": 900, "stator_diameter_mm": 28, "stator_height_mm": 12},
        "prop": {"diameter_in": 9, "pitch_in": 4.5, "blades": 2}, "battery": {"cells": 6, "position_m": [-0.2, 0.0, 0.0]},
        "motors": [{"index": 3, "diameter_in": 12, "pitch_in": 4.0, "kv": 1800, "stator_diameter_mm": 42, "stator_height_mm": 16}],
    }
    v_warn = physics.analyze(parse_spec(d_het))
    warns = physics.warnings(v_warn)
    assert any("touch" in w for w in warns)
    assert any("tip" in w for w in warns)
    assert any("Heterogeneous rotors" in w for w in warns)
    nh = export.notch(v_warn, esc_telemetry=False)
    hzs = physics.hover_frequencies(v_warn)
    assert nh["INS_HNTCH_FREQ"] == pytest.approx(float(hzs.min() + hzs.max()) / 2, rel=0.02)  # between the slowest and fastest rotor
    assert nh["INS_HNTCH_BW"] > nh["INS_HNTCH_FREQ"] / 2 and nh["INS_HNTCH_BW"] < 2 * nh["INS_HNTCH_FREQ"]


def test_fixed_wing_mixing_gain_and_static_margin_validation():
    """H2: elevon/ruddervator applies MIXING_GAIN=0.5, and negative static margin is rejected."""
    fw = predict.predict(load_spec(EXAMPLES / "flying_wing.toml"), iters=100)
    assert fw.values["MIXING_GAIN"] == pytest.approx(0.5)
    assert (fw.checks["fixed-wing envelope"][0] >= tune.PM_LIMIT).all()

    # Negative pitch static margin (wing AC ahead of CG with no tail and no sweep) must raise SpecError
    bad_pitch = example("flying_wing")
    bad_pitch["wings"][0]["sweep_deg"] = 0.0
    bad_pitch["wings"][0]["position_m"] = [0.15, 0.0, 0.0]
    with pytest.raises(SpecError, match="negative pitch static margin"):
        predict.predict(parse_spec(bad_pitch), iters=50)

    # Negative directional stability (vertical fin ahead of CG) must raise SpecError
    bad_yaw = example("plane")
    bad_yaw["wings"][2]["position_m"] = [0.65, 0.0, -0.10]
    with pytest.raises(SpecError, match="negative directional stability"):
        predict.predict(parse_spec(bad_yaw), iters=50)


def test_off_diagonal_inertia_warning_fstrate_report_and_takeoff_bounds():
    """H5/H6/M4: off-diagonal inertia warning, FSTRATE_ENABLE=2 CPU check, takeoff range clamp."""
    # Off-diagonal inertia coupling > 0.15 emits a Layer 1 warning
    asym = _base_multirotor(1, 1)
    asym["mass"] = {
        "min_kg": 1.2, "max_kg": 2.0,
        "payload_position_m": [0.15, 0.0, 0.35],
    }
    v_asym = physics.analyze(parse_spec(asym))
    assert any("off-diagonal inertia coupling" in w for w in physics.warnings(v_asym))

    # Fast-rate report includes @SYS/threads.txt CPU saturation warning for FSTRATE_ENABLE = 2
    fr = _base_multirotor(1, 1)
    fr["controller"] = {"loop_hz": 1000, "fast_rate": True, "gyro_rate_hz": 2000}
    p_fr = predict.predict(parse_spec(fr), iters=80)
    assert "@SYS/threads.txt" in p_fr.report
    assert "FSTRATE_ENABLE = 2" in p_fr.report

    # M4.2: _takeoff returns 1.0 if boosting by 1/factor would push a parameter above params.RANGES upper bound
    d_cal = example("quad10")
    v_base = physics.analyze(parse_spec(d_cal))
    d_cal["prop"]["thrust_max_n"] = 25.0
    d_cal["motor"]["tau_s"] = 0.03
    d_cal["mass"]["inertia_kgm2"] = [round(float(x), 5) for x in v_base.min.inertia]
    v_cal = physics.analyze(parse_spec(d_cal))
    plant = tune.Plant.cat([tune.axis_plants(v_cal, v_cal.min), tune.axis_plants(v_cal, v_cal.max)])
    near_hi = tune.initial_guess(plant)
    near_hi[0, 0] = 0.48  # * (1/0.7) = 0.686 > 0.50 firmware limit
    assert predict._takeoff(v_cal, plant, near_hi, np.array([3, 4, 5, 0, 1, 2]), factor=0.7) == 1.0


def test_tandem_heli_differential_collective_hub_stiffness_and_tail_inflow_damping():
    """H-5: Tandem pitch uses differential collective thrust, doubles hub_k, and single-rotor yaw uses tail inflow damping."""
    single_raw = example("heli500")
    v_single = physics.analyze(parse_spec(single_raw))
    # Tail-rotor inflow damping is physically modest (< 3 1/s on 500-class) instead of 0.1 * ka_y
    assert 0.1 < v_single.min.damping[2] < 0.08 * v_single.min.ka[2]

    # Tandem dual-head with explicit hub_stiffness doubles hub contribution to roll and has realistic pitch authority
    tandem_raw = example("heli500")
    tandem_raw["name"] = "tandem500"
    tandem_raw["frame"] = {"class": 11, "type": 0}
    tandem_raw["mass"] = {"min_kg": 3.2, "max_kg": 4.0}
    tandem_raw["heli"]["dual_separation_m"] = 0.85
    tandem_raw["heli"]["hub_stiffness_nm_rad"] = 25.0
    v_tandem = physics.analyze(parse_spec(tandem_raw))
    assert v_tandem.min.ka[1] > 15.0  # differential collective pitch authority (was ~1.9 with buggy formula)
    # Explicit hub_stiffness doubles across the two heads
    tandem_zero_k = {**tandem_raw, "heli": {**tandem_raw["heli"], "hub_stiffness_nm_rad": 1e-6}}
    v_zero_k = physics.analyze(parse_spec(tandem_zero_k))
    expected_delta_ka_r = (2 * 25.0) * v_tandem.spec.heli.cyclic_max * 4500 / v_tandem.spec.heli.cyc_max / v_tandem.min.inertia[0]  # firmware cyclic scale
    assert v_tandem.min.ka[0] - v_zero_k.min.ka[0] == pytest.approx(expected_delta_ka_r, rel=1e-4)

    # H-6: Helicopter first_flight conservatively scales exported ATC_RAT_*_FF
    p_full = predict.predict(parse_spec(single_raw), iters=80, first_flight=False)
    p_ff = predict.predict(parse_spec(single_raw), iters=80, first_flight=True)
    assert p_ff.factor < 1.0
    assert p_ff.values["ATC_RAT_RLL_FF"] < p_full.values["ATC_RAT_RLL_FF"]
    assert p_ff.values["ATC_RAT_PIT_FF"] < p_full.values["ATC_RAT_PIT_FF"]


def test_fixed_wing_first_flight_ff_scaling_zero_angle_delay_and_fstrate_div():
    """H-6 & M-2: Fixed-wing scales FF under first_flight, uses angle_delay_steps=0, and FSTRATE_DIV is validated."""
    from ardumorph import sim

    plane = load_spec(EXAMPLES / "plane.toml")
    p_full = predict.predict(plane, iters=100, first_flight=False)
    p_ff = predict.predict(plane, iters=100, first_flight=True)
    assert p_ff.factor < 1.0
    assert p_ff.values["RLL_RATE_FF"] < p_full.values["RLL_RATE_FF"]
    assert p_ff.values["PTCH_RATE_FF"] < p_full.values["PTCH_RATE_FF"]
    params.check(p_ff.values)

    # angle_delay_steps=0 removes the 1-step outer-loop lag in sim.controller and sim.rollout
    v = physics.analyze(load_spec(EXAMPLES / "quad5.toml"))
    pl = tune.axis_plants(v, v.min)[:1]
    dt = 1 / 50.0
    z = np.exp(2j * np.pi * np.array([5.0]) * dt)
    par = np.array([[0.1, 0.1, 0.002, 10.0, 0.0, 2.0]])
    _, path_0, _ = sim.controller(pl, par, z, dt, angle_delay_steps=0)
    _, path_1, _ = sim.controller(pl, par, z, dt, angle_delay_steps=1)
    assert np.angle(path_0[0, 0] / path_1[0, 0]) == pytest.approx(2 * np.pi * 5.0 * dt, abs=1e-6)
    ang_s, rate_s, dist = tune.scenarios(pl, dt)
    res0 = sim.rollout(pl, sim.discretize(pl, dt), par, ang_s[:, :50], rate_s[:, :50], dist[:, :50], np.zeros((1, 50)), dt, angle_delay_steps=0)
    assert np.all(np.isfinite(res0[0]))

    # M-2: FSTRATE_DIV validation rejects loop_hz > gyro_rate_hz or >5% divider mismatch
    fr = _base_multirotor(1, 1)
    with pytest.raises(SpecError, match="cannot exceed"):
        parse_spec({**fr, "controller": {"loop_hz": 2000, "fast_rate": True, "gyro_rate_hz": 1000}})
    with pytest.raises(SpecError, match="FSTRATE_DIV"):
        parse_spec({**fr, "controller": {"loop_hz": 1500, "fast_rate": True, "gyro_rate_hz": 4000}})
    assert parse_spec({**fr, "controller": {"loop_hz": 1000, "fast_rate": True, "gyro_rate_hz": 4000}}).controller.loop_hz == 1000.0


def test_centered_vtail_ruddervator_preserves_yaw_authority():
    """N-1: Centered single-panel V-tail ruddervators deflect differentially in yaw and must not cancel across symmetric dihedral."""
    from ardumorph import fixedwing

    raw = example("plane")
    raw["name"] = "vtail_plane"
    raw["wings"] = [
        raw["wings"][0],
        {"span_m": 0.65, "area_m2": 0.11, "incidence_deg": 0.0, "dihedral_deg": 38.0, "position_m": [-0.68, 0.0, -0.05], "mass_kg": 0.08},
    ]
    raw["surfaces"] = [
        {"type": "aileron", "wing": 0, "span_fraction": [0.55, 0.95], "chord_fraction": 0.22, "max_deg": 20.0, "tau_s": 0.04},
        {"type": "ruddervator", "wing": 1, "span_fraction": [0.15, 0.95], "chord_fraction": 0.30, "max_deg": 25.0, "tau_s": 0.04},
    ]
    v = physics.analyze(parse_spec(raw))
    _, cg, inertia = physics.mass_properties(v.spec, 0.0)
    ka, active, _ = fixedwing._surface_effectiveness(v, cg, inertia, v.spec.cruise)
    assert active[1] and active[2]
    assert ka[2] > 5.0
    p = predict.predict(v.spec, iters=80)
    assert p.values["YAW2SRV_DAMP"] > 0.0
    assert p.values["MIXING_GAIN"] == pytest.approx(0.5)




def test_fixed_wing_gains_stay_in_the_documented_arduplane_ranges():
    """AP_RollController / AP_PitchController 4.7: RATE_P <= 0.35, RATE_I <= 0.6, RATE_D <= 0.03, 2SRV_TCONST 0.4 to 1.0 s.
    With the multirotor bounds the tuner gave RATE_I 1.5 to 2.0 and TCONST 0.33 s."""
    for name in ("quadplane", "tiltrotor"):
        values = predict.predict(parse_spec(example(f"{name}"))).values
        for axis in ("RLL", "PTCH"):
            assert values[f"{axis}_RATE_P"] <= 0.35 and values[f"{axis}_RATE_I"] <= 0.6 and values[f"{axis}_RATE_D"] <= 0.03, name
            assert 0.4 <= values[f"{axis}2SRV_TCONST"] <= 1.0, name


def test_a_helicopter_has_the_inertia_of_a_measured_one():
    """X-Cell .60 (arXiv 0804.3895): 8.2 kg, rotor of 1.55 m, 0.18 / 0.34 / 0.28 kg m^2. The box model gave 0.6 of the pitch inertia."""
    raw = example("heli500")
    raw["mass"] = {"min_kg": 8.2, "max_kg": 8.2}
    raw["heli"] |= {"rotor_diameter_m": 1.55, "blade_chord_m": 0.058, "blade_mass_kg": 0.19, "head_rpm": 1600, "rotor_height_m": 0.235, "tail_arm_m": 0.91}
    assert physics.analyze(parse_spec(raw)).min.inertia == pytest.approx([0.18, 0.34, 0.28], rel=0.01)


@pytest.mark.parametrize("name, match", [("heli500", r"\[heli\] cannot be combined"), ("tricopter", "matrix frame")])
def test_wings_on_a_helicopter_or_a_servo_frame_are_rejected_early(name, match):
    raw = example(f"{name}")
    raw["wing"] = example("wing45")["wing"]
    with pytest.raises(SpecError, match=match):
        parse_spec(raw)


@pytest.mark.parametrize("key, value, match", [
    ("max_deg", 85.0, "yaw_servo.max_deg must be from 10 to 80"),
    ("max_deg", 5.0, "yaw_servo.max_deg must be from 10 to 80"),
    ("motor_index", 3, "yaw_servo.motor_index must be from 0 to 2"),
    ("motor_index", -1, "yaw_servo.motor_index must be from 0 to 2"),
    ("motor_index", 1, "yaw_servo.motor_index must be 2"),
])
def test_a_yaw_servo_outside_the_firmware_range_or_the_motor_list_is_rejected(key, value, match):
    raw = example("tricopter")
    raw.setdefault("yaw_servo", {})[key] = value
    with pytest.raises(SpecError, match=match):
        parse_spec(raw)


@pytest.mark.parametrize("edit, match", [
    (lambda d: d.pop("vtol"), r"need \[vtol\]"),  # rotors, wings and surfaces without vtol
    (lambda d: d["aero"].update(cruise_ms=200.0), "cruise_ms must be from 1 to 150"),
])
def test_a_quadplane_without_vtol_or_with_a_cruise_airspeed_out_of_range_is_rejected(edit, match):
    raw = example("quadplane")
    edit(raw)
    with pytest.raises(SpecError, match=match):
        parse_spec(raw)


@pytest.mark.parametrize("value", [0.49, 0.0, -1.0, 2.01])
def test_prop_torque_scale_outside_range_is_rejected(value):
    d = _base_multirotor(1, 1)
    d["prop"]["torque_scale"] = value
    with pytest.raises(SpecError, match="prop.torque_scale must be from 0.5 to 2.0"):
        parse_spec(d)


def test_prop_torque_scale_scales_propulsion_k_q():
    d = _base_multirotor(1, 1)
    v1 = physics.analyze(parse_spec(d))
    d["prop"]["torque_scale"] = 1.4
    v2 = physics.analyze(parse_spec(d))
    assert v2.prop.k_q == pytest.approx(1.4 * v1.prop.k_q)


def test_a_50_hz_plane_keeps_rate_p_above_its_lower_bound():
    """The motor-noise and command-slew costs are per second, not per loop step. At 50 Hz they were 8 and 64 times too large:
    the plane tune had RLL_RATE_P 0.002 (the lower bound) and flew on its integrator (Gazebo: 20 deg pitch overshoot)."""
    p = predict.predict(load_spec(EXAMPLES / "plane.toml"))
    assert p.vehicle.spec.controller.loop_hz == 50
    assert p.values["RLL_RATE_P"] > 0.02 and p.values["PTCH_RATE_P"] > 0.02


def test_rotor_speeds_up_with_inflow_and_the_top_speed_uses_it():
    from ardumorph import aero

    raw = example("plane")
    raw["motor"] = {"kv": 1350, "resistance_ohm": 0.05, "no_load_current_a": 0.5, "mass_kg": 0.08, "stator_diameter_mm": 28}
    raw["prop"] = {"diameter_in": 10, "pitch_in": 8.0, "blades": 2, "mass_kg": 0.02}
    raw["battery"] = {"cells": 4, "mass_kg": 0.35}
    v = physics.analyze(parse_spec(raw))
    pr = v.prop
    pitch = pr.pitch if pr.pitch > 0 else v.spec.prop_pitch
    w0 = float(pr.omega(1.0))
    assert math.isclose(aero.full_throttle_omega(pr, pitch, 0.0), w0, rel_tol=1e-12)
    v0 = aero.ZERO_THRUST_ADVANCE * pitch * w0 / (2 * math.pi)
    w = aero.full_throttle_omega(pr, pitch, 0.6 * v0)
    assert w > 1.05 * w0
    # torque balance at that speed: motor torque (V - w/kv)/(R kv) - I0/kv = propeller torque with the inflow
    j = 0.6 * v0 / (aero.ZERO_THRUST_ADVANCE * pitch * w / (2 * math.pi))
    motor = ((pr.volts - pr.resistance * pr.no_load_current) - w / pr.kv) / (pr.resistance * pr.kv)
    assert math.isclose(motor, pr.k_q * w * w * (1 - aero.TORQUE_DROP * j), rel_tol=1e-9)
    # the faster rotor reaches a higher speed than the static rotor speed (the thrust curve of the old model)
    static = aero.max_level_speed(v)
    old_tdr = aero.TORQUE_DROP
    try:
        aero.TORQUE_DROP = 0.0  # no torque drop: the rotor keeps about its static speed
        assert aero.max_level_speed(v) < 0.97 * static
    finally:
        aero.TORQUE_DROP = old_tdr


def test_sitl_cruise_motor_speeds_up_with_airspeed_as_the_top_speed_model():
    import numpy as np

    from ardumorph import aero, sitl

    v = physics.analyze(load_spec(EXAMPLES / "plane.toml"))
    af = sitl.Airframe(v, payload=0.0)
    cp = af._cruise_prop
    pitch = cp.pitch if cp.pitch > 0 else v.spec.prop_pitch
    pwm = [2000.0] * 16
    for _ in range(4000):
        af._step_cruise_motor(pwm, 1 / 1000, np.array([12.0, 0.0, 0.0]))
    assert math.isclose(af.cruise_rotor, aero.full_throttle_omega(cp, pitch, 12.0), rel_tol=1e-3)
    assert af.cruise_rotor > 1.03 * float(cp.omega(1.0))


def test_heli_cyclic_authority_follows_the_firmware_cyclic_scale():
    """ArduPilot gives the full cyclic (cyclic_max_deg, set up with H_CYC_MAX) at a roll or pitch output of H_CYC_MAX / 4500.
    One unit of output is cyclic_max * 4500 / H_CYC_MAX of blade pitch (H_CYC_MAX 2500 by default)."""
    raw = example("heli500")
    default = physics.analyze(parse_spec(raw))
    assert default.spec.heli.cyc_max == 2500
    full = physics.analyze(parse_spec(raw | {"heli": raw["heli"] | {"h_cyc_max": 4500}}))
    np.testing.assert_allclose(default.min.ka[:2], 1.8 * full.min.ka[:2], rtol=1e-12)
    assert default.min.ka[2] == full.min.ka[2]
    with pytest.raises(SpecError, match="h_cyc_max"):
        parse_spec(raw | {"heli": raw["heli"] | {"h_cyc_max": 5000}})


def test_tandem_heli_roll_and_yaw_follow_the_firmware_cyclic_scale():
    """AP_MotorsHeli_Dual uses the same swashplate: roll (lateral cyclic) and yaw (differential cyclic) reach the full
    cyclic at an output of H_CYC_MAX / 4500. Pitch is differential collective: with a given travel of the collective it does not change. Before, the tandem
    model had one unit of output as the full cyclic: 5.1 dB low on roll and yaw with the default 2500."""
    raw = example("heli500")
    raw = raw | {"frame": {"class": 11, "type": 0}, "mass": {"min_kg": 4.0, "max_kg": 5.0},
                 "heli": raw["heli"] | {"dual_separation_m": 1.0, "collective_travel_deg": 32.0}}
    default = physics.analyze(parse_spec(raw))
    full = physics.analyze(parse_spec(raw | {"heli": raw["heli"] | {"h_cyc_max": 4500}}))
    np.testing.assert_allclose(default.min.ka[[0, 2]], 4500 / default.spec.heli.cyc_max * full.min.ka[[0, 2]], rtol=1e-12)
    assert default.min.ka[1] == full.min.ka[1]
    # the pitch follows H_DCP_SCALER, up to the thrust limits of the rotors
    half = physics.analyze(parse_spec(raw | {"heli": raw["heli"] | {"h_dcp_scaler": 0.125}}))
    assert half.min.ka[1] == pytest.approx(0.5 * default.min.ka[1]) and half.min.sat[1] >= default.min.sat[1]


def test_vane_authority_has_the_throttle_division_of_the_firmware_mixer():
    """AP_MotorsSingle and AP_MotorsCoax divide the vane commands by the throttle, limited to 0.5 to 1
    (thrust_out_actuator). At a hover throttle of 0.5 or less, one unit of roll command deflects the vanes 2 times
    max_deg / 1. In SITL the measured loop gain was 4.6 to 6.1 dB above the model without this division."""
    for name in ("single", "coax"):
        v = physics.analyze(load_spec(EXAMPLES / f"{name}.toml"))
        for case in (v.min, v.max):
            assert case.hover < 0.65
            vn, d = v.spec.vanes, v.spec.prop_diameter
            j = case.inertia
            t_hover = case.mass * physics.G
            v_slip = math.sqrt(t_hover / (physics.RHO * math.pi * (d / 2) ** 2))
            a_v = 2 * math.pi * vn.aspect / (2 + math.sqrt(4 + vn.aspect**2))
            f_vane = 0.5 * physics.RHO * v_slip**2 * vn.area * a_v * vn.max_deflection
            scale = 1 / min(max(case.hover, 0.5), 1.0)
            assert case.ka[0] == pytest.approx(2 * f_vane * vn.arm / j[0] * scale, rel=0.02)


def test_bicopter_rotors_sit_at_the_given_height_above_the_cg():
    """tilt.cg_below_rotors_m is geometry: the rotors are placed that far above the CG (minimum mass), so the SITL plant
    has the same tilt-to-pitch arm as the model. Before, the rotors stayed at z = 0 next to the CG: in SITL the pitch had
    almost no authority and swung +-55 deg."""
    v = physics.analyze(load_spec(EXAMPLES / "bicopter.toml"))
    cg = physics.mass_properties(v.spec, 0.0)[1]
    for r in v.spec.rotors:
        assert cg[2] - r.position[2] == pytest.approx(0.12, abs=2e-3)
    af = sitl.Airframe(v, payload=0.0)
    assert np.mean([cg[2] - r.position[2] for r in af.spec.rotors]) == pytest.approx(0.12, abs=2e-3)


def test_a_calibrated_motor_tau_leaves_a_motor_with_its_own_tau_alone():
    """motor.tau_s scales the rotor inertia of the rotors without their own tau_s. Before, it scaled every rotor, so the
    yaw torque lead of a motor with its own measured tau_s changed too."""
    raw = example("quad10")
    raw["frame"]["size_m"] = 0.5
    raw["motors"] = [{"index": 1, "diameter_in": 11, "pitch_in": 4.5, "tau_s": 0.05}]
    before = physics.analyze(parse_spec(raw))
    after = physics.analyze(parse_spec(raw | {"motor": raw["motor"] | {"tau_s": 0.08}}))
    assert after.props[0].rotor_inertia == before.props[0].rotor_inertia  # its own tau_s
    assert after.props[1].rotor_inertia != before.props[1].rotor_inertia  # scaled by the calibration


def test_the_heli_tail_rotor_has_one_maximum_thrust_at_both_masses():
    """Without heli.tail_thrust_max, the tail is sized at 3 times the tail thrust of the hover at maximum mass, as in the SITL
    rotor. Before, the model sized it at each mass: 1.44 times (3.1 dB) less yaw authority at minimum mass than SITL."""
    v = physics.analyze(load_spec(EXAMPLES / "heli500.toml"))
    assert v.min.ka[2] * v.min.inertia[2] == pytest.approx(v.max.ka[2] * v.max.inertia[2], rel=1e-9)


@pytest.mark.parametrize("x, measured", [(0.5, 0.143), (0.6, 0.127), (0.8, 0.095), (1.0, 0.062), (1.1, 0.045)])
def test_the_thrust_in_axial_flow_agrees_with_wind_tunnel_tests(x, measured):
    """C_T / (pitch / diameter) at the advance ratio x * pitch / diameter: medians of 76 propellers of 8 inch and more in the UIUC
    Propeller Data Site, volumes 1 to 3. Before, zero thrust was at 1.1: a third too little thrust at 0.8."""
    from ardumorph import aero

    assert physics.CT_COEF * (1 - x / aero.ZERO_THRUST_ADVANCE) == pytest.approx(measured, abs=0.016)


def test_the_level_speed_uses_the_full_thrust_of_the_model():
    """With no lean limit the speed is thrust-limited: 0.8 of the model full thrust (case.twr * weight), less the axial
    inflow loss. Before, the full thrust was weight / hover throttle: 44 % high on quad5 (spin_min gives thrust at zero)."""
    import math

    from ardumorph import aero, export
    from ardumorph.physics import G

    v = physics.analyze(load_spec(EXAMPLES / "x8_coax.toml"))
    c = v.max
    speed = export.level_speed(v, c, 89.0)
    lean, thrust = export.level_trim(v, c, speed)
    v_zero = aero.ZERO_THRUST_ADVANCE * v.prop.pitch * float(v.prop.omega(1.0)) / (2 * math.pi)
    available = export.LEAN_THROTTLE * c.twr * c.mass * G * (1 - speed * math.sin(lean) / v_zero)
    assert thrust == pytest.approx(available, rel=1e-3)


def test_the_level_speed_has_the_drag_of_the_rotors():
    """DJI Mavic 2 Pro (907 g, 8.7 x 3.8 in propellers, 354 mm diagonal): 72 km/h at 35 deg of tilt, from its data sheet.
    Before, the model had body drag only and gave 31 m/s."""
    from ardumorph import export

    v = physics.analyze(parse_spec({
        "frame": {"class": 1, "type": 1, "size_m": 0.354}, "mass": {"min_kg": 0.907, "max_kg": 0.95}, "battery": {"cells": 4},
        "motor": {"kv": 1400, "stator_diameter_mm": 20, "stator_height_mm": 8}, "prop": {"diameter_in": 8.7, "pitch_in": 3.8}}))
    assert export.level_speed(v, v.min, 35.0) == pytest.approx(20.0, rel=0.15)


def test_a_motor_with_only_its_own_tau_keeps_its_rotor_inertia():
    """A [[motors]] table with tau_s and no other field shares the base propulsion. Before, the calibration scale of
    motor.tau_s changed the rotor inertia of that shared object, so the motor with its own tau_s was scaled too."""
    raw = example("quad10")
    raw["frame"]["size_m"] = 0.5
    raw["motors"] = [{"index": 1, "tau_s": 0.05}]
    before = physics.analyze(parse_spec(raw))
    after = physics.analyze(parse_spec(raw | {"motor": raw["motor"] | {"tau_s": 0.08}}))
    plist = lambda v: v.props if v.props is not None else [v.prop] * len(v.spec.rotors)
    assert plist(after)[0].rotor_inertia == pytest.approx(plist(before)[0].rotor_inertia)  # its own tau_s
    assert plist(after)[1].rotor_inertia != pytest.approx(plist(before)[1].rotor_inertia)  # scaled by the calibration


def test_motor_tables_check_blades_and_no_load_current():
    """[[motors]] blades and no_load_current_a get the checks of [prop] and [motor]. Before, blades = 0 passed and the
    model divided by zero."""
    raw = example("quad10")
    raw["frame"]["size_m"] = 0.5
    for extra, message in (({"blades": 0}, "blades"), ({"no_load_current_a": -0.5}, "no_load_current_a")):
        with pytest.raises(SpecError, match=message):
            parse_spec(raw | {"motors": [{"index": 1, "diameter_in": 10} | extra]})


def test_a_bicopter_keeps_the_rotor_height_that_the_specification_gives():
    """Without tilt.cg_below_rotors_m, explicit motors[].position_m heights stay. Before, they were moved to 8 cm above the CG."""
    raw = example("bicopter")
    raw["frame"].pop("size_m", None)
    raw["tilt"].pop("cg_below_rotors_m", None)
    raw["motors"] = [{"position_m": [0.0, 0.25, -0.15], "spin": "cw"}, {"position_m": [0.0, -0.25, -0.15], "spin": "ccw"}]
    spec = parse_spec(raw)
    assert [float(r.position[2]) for r in spec.rotors] == pytest.approx([-0.15, -0.15])


def test_a_plane_takes_a_partial_battery_or_motor_table():
    """A plane has no rotor: the prop, motor and battery tables are placeholders. Before, a plane with only battery.mass_kg
    (the app gives it in the extra fields) stopped with "missing field battery.cells", which the user cannot fix in the app."""
    d = example("plane")
    d["battery"], d["motor"] = {"mass_kg": 0.3}, {"mass_kg": 0.1}
    parse_spec(d)
    full = spec.complete(d)[0]
    assert full["battery"]["mass_kg"] == 0.3 and full["motor"]["mass_kg"] == 0.1 and full["battery"]["cells"] == 4


def test_a_motor_with_its_own_lag_has_the_rotor_inertia_of_that_lag():
    """[[motors]] tau_s (measured, or written by calibrate) sets the lag of one motor. The SITL plant and the yaw torque lead
    use the rotor inertia, so it must give that lag in hover. Before, the inertia stayed at the model value: the plant
    motor had the model lag, not the tau_s of the specification."""
    d = example("quad10")
    d["motors"][1]["tau_s"] = 0.05
    v = physics.analyze(parse_spec(d))
    w = physics.rotor_omegas(v, v.min.hover * v.factors[:, 3])
    taus = physics.rotor_taus(v, w)
    assert taus[1] == pytest.approx(0.05, rel=1e-3)
    assert abs(taus[0] - 0.05) > 0.02  # the other motors keep the model lag


def test_a_motor_override_does_not_take_the_measured_thrust_of_the_base_propeller():
    """prop.thrust_max_n is measured for the base motor and propeller. Before, a [[motors]] table with another propeller
    (and no thrust_max_n) took that thrust too: its thrust was scaled to the base value, or analyze stopped with
    "thrust_max_n is 0.3 times the model value"."""
    d = example("quad10")
    plain = physics.analyze(parse_spec({**d, "motors": [dict(m) for m in d["motors"]]}))
    d["prop"]["thrust_max_n"] = 1.1 * float(plain.prop.k_t * plain.prop.omega(1.0) ** 2)
    d["motors"][3] |= {"diameter_in": 13, "pitch_in": 4.5, "kv": 600}
    v = physics.analyze(parse_spec(d))
    other = physics.analyze(parse_spec({**d, "prop": {k: x for k, x in d["prop"].items() if k != "thrust_max_n"}}))
    assert v.props[3].k_t == pytest.approx(other.props[3].k_t)  # the model thrust of the 13 in rotor, not the base measurement
    assert v.props[0].k_t == pytest.approx(1.1 * plain.prop.k_t, rel=1e-3)


def test_a_lag_on_every_motor_table_is_the_same_as_motor_tau_s():
    """tau_s = 0.05 on each [[motors]] table and motor.tau_s = 0.05 describe the same motors. The lag of a motor falls as
    it spins faster (heavier vehicle). Before, the per-motor lag stayed at 0.05 s at maximum mass."""
    d = example("quad10")
    a = physics.analyze(parse_spec({**d, "motor": {**d["motor"], "tau_s": 0.05}}))
    b = physics.analyze(parse_spec({**d, "motors": [m | {"tau_s": 0.05} for m in d["motors"]]}))
    assert a.max.tau_m == pytest.approx(b.max.tau_m, rel=1e-3) and a.min.tau_m == pytest.approx(b.min.tau_m, rel=1e-3)
    assert a.max.tau_m < 0.049


def test_a_powered_plane_keeps_the_motor_estimates_and_masses_alone_are_not_propulsion():
    """A plane with KV and stator size gets resistance, no-load current and mass from the stator estimate. Before, the
    placeholder motor of an unpowered plane (0.1 ohm, 0.5 A, 80 g) was merged in first, so the estimate never ran.
    Masses alone (battery.mass_kg, motor.mass_kg, prop.mass_kg) are not propulsion data: no thrust model from them."""
    d = example("plane")
    powered = d | {"motor": {"kv": 800, "stator_diameter_mm": 28, "stator_height_mm": 12},
                   "prop": {"diameter_in": 10, "pitch_in": 6}, "battery": {"cells": 4}}
    full, estimated = spec.complete(powered)
    assert "motor.resistance_ohm" in estimated and full["motor"]["resistance_ohm"] != 0.1
    assert parse_spec(powered).propulsion_given
    masses = d | {"motor": {"mass_kg": 0.1}, "prop": {"mass_kg": 0.02}, "battery": {"mass_kg": 0.3}}
    assert not parse_spec(masses).propulsion_given


@pytest.mark.parametrize("kind", ["tailsitter", "tiltrotor"])
def test_a_bicopter_vtol_tilts_each_motor_with_one_servo(kind):
    """A bicopter tailsitter or tiltrotor tilts its motors with TiltMotorLeft and TiltMotorRight (75, 76). Before, the
    tailsitter export had no tilt channel (no pitch or yaw in hover), and the SITL plant of the tiltrotor tilted each
    motor twice from the same channel."""
    from ardumorph import export, sitl

    b = example("bicopter")
    if kind == "tailsitter":
        d = example("wing45")
        d.pop("motors", None)
        d |= {k: b[k] for k in ("frame", "mass", "battery", "motor", "prop", "tilt")} | {"vtol": {"type": "tailsitter"}}
        d["wing"] = d["wing"] | {"mass_kg": 0.1}
        d["surfaces"] = [{"type": "elevon", "wing": 0, "span_fraction": [0.2, 0.9], "chord_fraction": 0.25, "max_deg": 20, "tau_s": 0.04}]
    else:
        # ArduPlane 4.7 (tailsitter.cpp, Tailsitter::setup) turns on Q_TAILSIT_ENABLE for Q_FRAME_CLASS 10 unless
        # Q_TILT_TYPE = 3 (bicopter), and Q_TILT_ENABLE with it stops the boot: a frame class 10 tiltrotor is tilt type 3.
        p = example("plane")
        d = b | {"wings": p["wings"], "surfaces": p["surfaces"], "aero": p["aero"], "vtol": {"type": "tiltrotor", "tilt_mask": 3, "tilt_type": 2}}
        with pytest.raises(SpecError, match="tilt_type = 3"):
            parse_spec(d)
        d["vtol"]["tilt_type"] = 3
        d["tilt"] = d["tilt"] | {"max_deg": 25}  # Q_TILT_YAW_ANGLE: at most 30 deg
    s = parse_spec(d)
    fns = export.servo_functions(s)
    assert sorted(f for f in fns.values() if f in (75, 76)) == [75, 76]
    a = sitl.Airframe(physics.analyze(s), 0.0)
    tilted = [i for i, _ in a._bicopter_servos] + [i for idxs, _ in a._tilt_servos for i in idxs]
    assert sorted(tilted) == [0, 1]
    if kind == "tailsitter":
        # the model has the full [tilt] range: the firmware default Q_TAILSIT_VHGAIN = 0.5 gives half of it
        from ardumorph import predict

        assert predict.predict(s, iters=20).values["Q_TAILSIT_VHGAIN"] == 1.0
        # without [tilt] the motors are fixed, and only the elevons in the propeller wash give pitch and yaw
        d["wing"] |= {"incidence_deg": 90.0, "position_m": [0.0, 0.0, 0.04]}
        s, fixed = parse_spec(d), parse_spec({k: x for k, x in d.items() if k != "tilt"})
        assert not {75, 76} & set(export.servo_functions(fixed).values())
        ka = [physics.analyze(x).min.ka for x in (s, fixed)]
        assert ka[1][0] == pytest.approx(ka[0][0], rel=0.2) and 0 < ka[1][1] < ka[0][1] and 0 < ka[1][2] < ka[0][2]
        assert "Q_TAILSIT_VHGAIN" not in predict.predict(fixed, iters=20).values and not any("Bicopter" in w for w in physics.warnings(physics.analyze(fixed)))


def test_the_left_motors_of_the_app_are_those_of_the_frames():
    """The app has its own table of the left motors (the sign of the cant angle). It must agree with frames.py."""
    import re

    text = (EXAMPLES.parent / "app" / "App.Spec.cs").read_text(encoding="utf-8")
    body = text[text.index("static int[] LeftMotors"):]
    table = {(int(c), int(t)): sorted(map(int, idx.split(",")))
             for c, types, idx in re.findall(r"\((\d+), ([\d or]+)\) => \[([\d, ]+)\]", body[:body.index("_ => []")])
             for t in re.findall(r"\d+", types)}
    base = example("bicopter")
    for key in set(STANDARD_FRAMES) | set(table):
        motors = spec.complete(base | {"frame": {"class": key[0], "type": key[1], "size_m": 1.0}})[0]["motors"]
        assert [i + 1 for i, m in enumerate(motors) if m["position_m"][1] < -1e-6] == table.get(key, []), key


@pytest.mark.parametrize("v_axial", [50.0, 80.0, 200.0])
def test_rotor_speed_beyond_the_zero_thrust_speed_balances_the_clamped_propeller_torque(v_axial):
    """Past J = 1 the propeller torque stays at 1 - TORQUE_DROP of the static torque (aero.inflow_torque). Before,
    full_throttle_omega solved the unclamped torque: +20 % at 50 m/s, and above the no-load speed at 80 m/s."""
    from ardumorph import aero

    pr = physics.Propulsion(k_t=1e-5, k_q=1e-6, volts=16.8, kv=100.0, resistance=0.1, no_load_current=0.5, rotor_inertia=1e-5)
    pitch = 0.15
    w = aero.full_throttle_omega(pr, pitch, v_axial)
    assert w < pr.kv * (pr.volts - pr.resistance * pr.no_load_current)  # below the no-load speed
    motor = ((pr.volts - w / pr.kv) / pr.resistance - pr.no_load_current) / pr.kv
    assert motor == pytest.approx(float(aero.inflow_torque(pr.k_q, w, v_axial, pitch)), rel=1e-9)


def _with(name, table, **values):
    d = example(name)
    return d | {table: d.get(table, {}) | values}


@pytest.mark.parametrize("name", ["quad10", "deadcat7", "hexa15", "y6"])
def test_a_motor_lag_far_from_the_model_is_refused_or_warned(name):
    """A tau_s 10 times too small gave gains with a phase margin of 0 to 3 deg on the vehicle with the lag of the model, and no message."""
    v = physics.analyze(parse_spec(example(name)))
    model = physics._lag_ratios(parse_spec(_with(name, "motor", tau_s=0.05)), v.props or [v.prop] * len(v.spec.rotors), v.min.hover * v.factors[:, 3])[0][2]
    for factor in (0.1, 7.0):
        with pytest.raises(SpecError, match="does not fit this motor"):
            physics.analyze(parse_spec(_with(name, "motor", tau_s=factor * model)))
    text = "far from the"
    assert any(text in w for w in physics.warnings(physics.analyze(parse_spec(_with(name, "motor", tau_s=0.25 * model)))))
    assert not any(text in w for w in physics.warnings(physics.analyze(parse_spec(_with(name, "motor", tau_s=1.8 * model)))))


@pytest.mark.parametrize("name,table,key", [("heli500", "heli", "servo_tau_s"), ("coax", "vanes", "tau_s"), ("tricopter", "yaw_servo", "tau_s"),
                                            ("bicopter", "tilt", "tau_s"), ("tiltrotor", "vtol", "tilt_tau_s")])
def test_a_servo_time_constant_in_the_wrong_unit_is_an_error(name, table, key):
    for value in (0.0004, 40.0):
        with pytest.raises(SpecError, match=key):
            parse_spec(_with(name, table, **{key: value}))


def test_a_rotor_torque_that_the_yaw_control_cannot_hold_is_an_error():
    """A tail rotor with 0.5 N needed 139 % of its thrust in hover, and the tune had no message. The tune also gets the travel that is left."""
    with pytest.raises(SpecError, match="tail rotor cannot control the yaw"):
        physics.analyze(parse_spec(_with("heli500", "heli", tail_thrust_max_n=0.5)))
    with pytest.raises(SpecError, match="vanes cannot control the yaw"):
        physics.analyze(parse_spec(_with("single", "vanes", area_m2=0.1 * example("single")["vanes"]["area_m2"])))
    v = physics.analyze(parse_spec(example("heli500")))
    assert v.max.sat[2] < v.min.sat[2] < 0.9


def test_almost_no_roll_control_gives_a_warning():
    d = example("plane")
    d["surfaces"] = [s | ({"span_fraction": [0.0, 0.05]} if s["type"] == "aileron" else {}) for s in d["surfaces"]]
    assert any("Low roll control" in w for w in physics.warnings(physics.analyze(parse_spec(d))))
    assert not any("Low roll control" in w for w in physics.warnings(physics.analyze(parse_spec(example("plane")))))


def test_the_lift_of_a_helicopter_depends_on_its_blades():
    """Before, a chord of 4 mm gave a thrust to weight of 3.1, and four blades had the lift of two."""
    two, four = (physics.analyze(parse_spec(_with("heli_tandem", "heli", blades=n))) for n in (2, 4))
    assert 1.4 < four.min.twr / two.min.twr < 1.8
    with pytest.raises(SpecError, match="blades stall|cannot lift"):
        physics.analyze(parse_spec(_with("heli500", "heli", blade_chord_m=0.0042)))
