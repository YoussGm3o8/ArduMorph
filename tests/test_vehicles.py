"""Tests covering all ArduPilot vehicle types, frame layouts, fast rate loops, and fixed-wing / VTOL modes."""

import tomllib
from pathlib import Path

import numpy as np
import pytest

from ardumorph import app, calibrate, export, params, physics, predict, spec, tune
from ardumorph.spec import STANDARD_FRAMES, load_spec, parse_spec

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
    wrench = b @ v.factors
    scale = np.abs(np.diag(wrench))
    off = np.abs(wrench - np.diag(np.diag(wrench))) / scale[None, :]
    assert off.max() < 0.03


def test_fast_rate_and_custom_loop_rate_export():
    d = _base_multirotor(1, 1)
    d["controller"] = {"loop_hz": 1000, "fast_rate": True, "gyro_rate_hz": 2000}
    v = physics.analyze(parse_spec(d))
    assert v.dt == pytest.approx(1.0 / 1000.0)
    fixed_fast = export.fixed(v)
    assert fixed_fast["FSTRATE_ENABLE"] == 1 and fixed_fast["FSTRATE_DIV"] == 2
    assert "SCHED_LOOP_RATE" not in fixed_fast

    d["controller"] = {"loop_hz": 250, "fast_rate": False}
    v_slow = physics.analyze(parse_spec(d))
    fixed_slow = export.fixed(v_slow)
    assert fixed_slow["SCHED_LOOP_RATE"] == 250
    assert "FSTRATE_ENABLE" not in fixed_slow


def test_tricopter_y6_predict_and_export():
    tri = predict.predict(load_spec(EXAMPLES / "tricopter.toml"), iters=120)
    assert tri.values["FRAME_CLASS"] == 7
    assert tri.values["MOT_YAW_SV_ANGLE"] == pytest.approx(30.0)
    for pm, gm in tri.checks.values():
        assert (pm >= tune.PM_CROSS_LIMIT).all() and (gm >= tune.GM_CROSS_LIMIT).all()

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
    assert "ATC_RAT_RLL_FF" in heli.values and "ATC_RAT_PIT_FF" in heli.values
    assert "MOT_SPIN_MIN" not in heli.values and "MOT_THST_EXPO" not in heli.values
    assert "Main rotor head speed" in heli.report
    for name, (pm, gm) in heli.checks.items():
        lim_pm, lim_gm = (tune.PM_CROSS_LIMIT, tune.GM_CROSS_LIMIT) if "gains at" in name else (tune.PM_LIMIT, tune.GM_LIMIT)
        assert (pm >= lim_pm).all() and (gm >= lim_gm).all()

    checked = app.check(tomllib.loads((EXAMPLES / "heli500.toml").read_text(encoding="utf8")))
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
    assert (tandem.checks["minimum mass"][0] >= tune.PM_LIMIT).all()


@pytest.mark.parametrize("name", ["plane", "flying_wing"])
def test_fixed_wing_predict_and_app(name):
    raw = tomllib.loads((EXAMPLES / f"{name}.toml").read_text(encoding="utf8"))
    spec = parse_spec(raw)
    p = predict.predict(spec, iters=120)
    fw_pm, fw_gm = p.checks["fixed-wing envelope"]
    assert (fw_pm >= tune.PM_LIMIT).all() and (fw_gm >= tune.GM_LIMIT).all()
    for key in ("RLL_RATE_P", "RLL_RATE_I", "RLL_RATE_D", "RLL_RATE_FF", "RLL2SRV_TCONST",
                "PTCH_RATE_P", "PTCH_RATE_I", "PTCH_RATE_D", "PTCH_RATE_FF", "PTCH2SRV_TCONST",
                "AIRSPEED_MIN", "AIRSPEED_CRUISE", "AIRSPEED_MAX", "SCALING_SPEED", "SCHED_LOOP_RATE"):
        assert key in p.values
    fw = export.firmware_values(p.vehicle, p.values)
    assert fw["SCHED_LOOP_RATE"] == 400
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
    assert tr.values["Q_ENABLE"] == 1 and tr.values["Q_TILT_ENABLE"] == 1 and tr.values["Q_TILT_MASK"] == 3
    assert tr.values["YAW2SRV_DAMP"] > 0
    assert "view = 0," in tr.script
    assert (tr.checks["fixed-wing envelope"][0] >= tune.PM_LIMIT).all()

    # Control-surface tailsitter
    ts_d = tomllib.loads((EXAMPLES / "wing45.toml").read_text(encoding="utf8"))
    ts_d["name"] = "surface_tailsitter"
    ts_d["vtol"] = {"type": "tailsitter"}
    ts_d["surfaces"] = [{"type": "elevon", "wing": 0, "span_fraction": [0.3, 0.9], "chord_fraction": 0.25, "max_deg": 20.0, "tau_s": 0.04}]
    ts = predict.predict(parse_spec(ts_d), iters=120)
    assert ts.values["Q_TAILSIT_ENABLE"] == 1
    assert "view = 0," not in ts.script


def test_winged_first_flight_and_hover_calibration(monkeypatch):
    wing_raw = tomllib.loads((EXAMPLES / "wing45.toml").read_text(encoding="utf8"))
    p_first = predict.predict(parse_spec(wing_raw), iters=120, first_flight=True)
    assert p_first.factor <= 1.0
    for name, (pm, gm) in p_first.checks.items():
        short_time = "gains at" in name or name.startswith("through")
        pm_lim, gm_lim = (tune.PM_CROSS_LIMIT, tune.GM_CROSS_LIMIT) if short_time else (tune.PM_LIMIT, tune.GM_LIMIT)
        assert (pm >= pm_lim).all() and (gm >= gm_lim).all()

    v_wing = physics.analyze(parse_spec(wing_raw))
    fake_meas = calibrate.Measured(hover=v_wing.min.hover * 1.05, ka=np.array([1.05, 0.95, 1.02]), tau=1.08)
    monkeypatch.setattr(calibrate, "measure", lambda _v, _log: fake_meas)
    updated, meas = calibrate.calibrate(wing_raw, "unused.bin")
    assert meas is fake_meas
    assert "thrust_max_n" in updated["prop"] and "tau_s" in updated["motor"] and "inertia_kgm2" in updated["mass"]

    plane_raw = tomllib.loads((EXAMPLES / "plane.toml").read_text(encoding="utf8"))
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
        if "gains at" not in name:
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
