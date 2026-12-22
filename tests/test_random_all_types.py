"""Randomized stress tests covering all ArduPilot vehicle types, frame classes, and propulsion variants."""

import math

import numpy as np
import pytest

from ardumorph import export, lua, params, physics, predict, tune
from ardumorph.frames import STANDARD_FRAMES
from ardumorph.spec import parse_spec


def _verify_prediction(d: dict, iters: int = 100):
    s = parse_spec(d)
    p = predict.predict(s, iters=iters)
    files = export.files(p.vehicle, p.values, p.script, p.report)
    expected_files = {"ardumorph.param", "report.md"} if (s.wings and not s.rotors) else {"ardumorph.param", "ardumorph.lua", "report.md"}
    assert set(files) == expected_files
    params.check(p.values)

    # Validate final ArduPilot 4.7 firmware-translated parameter set (not just internal Copter names).
    fw = export.firmware_values(p.vehicle, p.values)
    assert "Q_P_POSZ_P" not in fw and "Q_P_VELZ_P" not in fw
    if "SCR_HEAP_SIZE" in fw:
        assert fw["SCR_HEAP_SIZE"] <= 153600
    if s.wings:
        assert not any(k.startswith("FSTRATE_") for k in fw), [k for k in fw if k.startswith("FSTRATE_")]
        assert 50 <= fw["SCHED_LOOP_RATE"] <= 400
        assert fw["AIRSPEED_MIN"] < fw["AIRSPEED_CRUISE"] < fw["AIRSPEED_MAX"]
        if "Q_ASSIST_SPEED" in fw:
            assert fw["Q_ASSIST_SPEED"] < fw["AIRSPEED_MIN"]
        if not s.rotors:
            assert "SCR_ENABLE" not in fw and "SCR_HEAP_SIZE" not in fw
            assert "RLL_RATE_P" in fw and "PTCH_RATE_P" in fw
        else:
            assert fw.get("Q_ENABLE") == 1
            assert "Q_A_RAT_RLL_P" in fw and "ATC_RAT_RLL_P" not in fw
    else:
        if "SCHED_LOOP_RATE" in fw:
            assert 50 <= fw["SCHED_LOOP_RATE"] <= 400
        if fw.get("FSTRATE_ENABLE"):
            assert fw["FSTRATE_DIV"] >= 1
        if s.heli is not None:
            assert fw["INS_HNTCH_MODE"] in (0, 3)
            assert fw["ATC_RAT_RLL_FF"] > 0 and 0.0 <= fw["ATC_RAT_RLL_D"] <= 0.01
            assert fw["ATC_RAT_RLL_P"] <= 0.35 and fw["ATC_RAT_PIT_P"] <= 0.35
            assert "MOT_SPIN_MIN" not in fw

    for name, (pm, gm) in p.checks.items():
        if predict.kind(name) == "hover" and getattr(p, "hover_limit", None) is not None:
            continue  # predict accepts failing hover-gain rows and states an airspeed limit for flight without an airspeed estimate
        short = predict.kind(name) != "own"
        pm_lim, gm_lim = (tune.PM_CROSS_LIMIT, tune.GM_CROSS_LIMIT) if short else (tune.PM_LIMIT, tune.GM_LIMIT)
        assert (pm >= pm_lim).all() and (gm >= gm_lim).all(), (d["name"], name, pm, gm)
    return p


@pytest.mark.parametrize("idx", range(12))
def test_random_standard_multirotors(idx):
    rng = np.random.default_rng(100 + idx)
    keys = sorted(STANDARD_FRAMES)
    cls, typ = keys[(idx * 3 + int(rng.integers(0, 3))) % len(keys)]
    n = len(STANDARD_FRAMES[(cls, typ)])
    prop_in = float(rng.uniform(7.0, 16.0))
    cells = int(rng.choice([4, 6])) if n <= 6 else 6
    size = float(rng.uniform(max(0.38, 2.2 * prop_in * 0.0254), 1.05))
    mass_per_rotor = float(rng.uniform(0.32, 0.58))
    min_kg = round(n * mass_per_rotor, 2)
    max_kg = round(min_kg * float(rng.uniform(1.0, 1.35)), 2)
    kv = int(round(4200 / (cells * (prop_in / 10.0) ** 0.85)))
    stator_d = int(round(20 + 1.2 * prop_in))
    d = {
        "name": f"rand_std_{idx}",
        "frame": {"class": cls, "type": typ, "size_m": size},
        "mass": {"min_kg": min_kg, "max_kg": max_kg},
        "motor": {"kv": kv, "stator_diameter_mm": stator_d, "stator_height_mm": 10},
        "prop": {"diameter_in": round(prop_in, 1), "pitch_in": round(0.45 * prop_in, 1), "blades": 2},
        "battery": {"cells": cells},
        "controller": {
            "loop_hz": int(rng.choice([800, 1000])) if idx % 3 == 0 else int(rng.choice([200, 300, 400])),
            "fast_rate": bool(idx % 3 == 0),
            "gyro_rate_hz": 4000,
        },
    }
    p = _verify_prediction(d, iters=100)
    assert p.values["FRAME_CLASS"] == cls and p.values["FRAME_TYPE"] == typ


@pytest.mark.parametrize("idx", range(4))
def test_random_custom_heterogeneous_canted_multirotors(idx):
    rng = np.random.default_rng(200 + idx)
    n = 4 if idx < 2 else 6
    arm = float(rng.uniform(0.24, 0.42))
    cant = math.radians(float(rng.uniform(0.0, 8.0)))
    angs = np.radians(45 + 90 * np.arange(n)) if n == 4 else np.radians(30 + 60 * np.arange(n))
    motors = []
    for k, a in enumerate(angs):
        spin = "ccw" if k % 2 == 0 else "cw"
        tang = np.array([-math.sin(a), math.cos(a), 0.0]) * (1 if spin == "ccw" else -1)
        ax = np.array([0.0, 0.0, -math.cos(cant)]) + math.sin(cant) * tang
        entry = {"position_m": [round(arm * math.cos(a), 3), round(arm * math.sin(a), 3), 0.0], "spin": spin, "axis": ax.tolist()}
        if k % 2 == 0 and idx % 2 == 1:
            entry["diameter_in"] = 10.5
            entry["thrust_max_n"] = 16.0
        motors.append(entry)
    d = {
        "name": f"rand_custom_{idx}",
        "mass": {"min_kg": round(0.45 * n, 2), "max_kg": round(0.58 * n, 2)},
        "motor": {"kv": 850, "stator_diameter_mm": 24, "stator_height_mm": 12},
        "prop": {"diameter_in": 10.0, "pitch_in": 4.5, "blades": 2},
        "battery": {"cells": 4},
        "motors": motors,
    }
    p = _verify_prediction(d, iters=100)
    assert p.values["FRAME_CLASS"] == 17


@pytest.mark.parametrize(("run_id", "cls"), list(enumerate([7, 7, 8, 9, 10])))
def test_random_non_matrix_rotorcraft(run_id, cls):
    rng = np.random.default_rng(300 + run_id)
    size = float(rng.uniform(0.45, 0.65))
    min_kg = float(rng.uniform(0.55, 0.72)) if cls == 8 else float(rng.uniform(0.85, 1.30))
    d = {
        "name": f"rand_nm_{cls}_{run_id}",
        "frame": {"class": cls, "type": 0, "size_m": size},
        "mass": {"min_kg": round(min_kg, 2), "max_kg": round(min_kg * 1.22, 2)},
        "motor": {"kv": 1050, "stator_diameter_mm": 22, "stator_height_mm": 16},
        "prop": {"diameter_in": 10.0, "pitch_in": 4.5, "blades": 2},
        "battery": {"cells": 4},
    }
    if cls == 7:
        d["yaw_servo"] = {"max_deg": float(rng.uniform(25, 35)), "tau_s": float(rng.uniform(0.035, 0.055))}
    elif cls in (8, 9):
        d["vanes"] = {"area_m2": float(rng.uniform(0.025, 0.036)), "arm_m": float(rng.uniform(0.16, 0.22)), "max_deg": 28, "tau_s": 0.04}
    else:
        d["tilt"] = {"max_deg": float(rng.uniform(30, 40)), "tau_s": float(rng.uniform(0.035, 0.05))}
    p = _verify_prediction(d, iters=120)
    assert p.values["FRAME_CLASS"] == cls


@pytest.mark.parametrize(("run_id", "dual"), [(0, False), (1, True), (2, False)])
def test_random_helicopters(run_id, dual):
    rng = np.random.default_rng(400 + run_id)
    diam = float(rng.uniform(0.85, 1.25))
    rpm = float(rng.uniform(1700, 2300))
    mass = float(rng.uniform(2.0, 3.8)) * (1.7 if dual else 1.0)
    d = {
        "name": f"rand_heli_{run_id}_{int(dual)}",
        "mass": {"min_kg": round(mass, 2), "max_kg": round(mass * 1.25, 2)},
        "heli": {
            "rotor_diameter_m": round(diam, 2), "blades": 2,
            "blade_chord_m": round(0.045 * diam, 3), "blade_mass_kg": round(0.07 * diam, 3),
            "head_rpm": round(rpm), "cyclic_max_deg": 8.5, "collective_max_deg": 12.0,
            "servo_tau_s": 0.03, "rotor_height_m": round(0.14 * diam, 3),
            **({"dual_separation_m": round(0.95 * diam, 2)} if dual else {"tail_arm_m": round(0.65 * diam, 2)}),
        },
    }
    p = _verify_prediction(d, iters=120)
    assert p.values["FRAME_CLASS"] == (11 if dual else 6)
    assert "MOT_SPIN_MIN" not in p.values


@pytest.mark.parametrize(("run_id", "kind"), list(enumerate(["conventional", "flying_wing", "vtail"])))
def test_random_fixed_wing_planes(run_id, kind):
    rng = np.random.default_rng(500 + run_id)
    span = float(rng.uniform(1.2, 2.1))
    area = round(span * span / float(rng.uniform(5.5, 8.5)), 3)
    mass = round(float(rng.uniform(1.1, 2.2)), 2)
    cruise = round(float(rng.uniform(17.0, 22.0)), 1)
    # a tailed plane has its main wing 3 cm behind the reference, as plane.toml: with the downwash on the tail, 0.02 m was
    # behind the neutral point (statically unstable in the SITL plant)
    x_wing = 0.02 if kind == "flying_wing" else -0.03
    wings = [{"span_m": round(span, 2), "area_m2": area, "incidence_deg": 2.0, "position_m": [x_wing, 0.0, 0.0], "mass_kg": round(0.28 * mass, 2)}]
    if kind == "conventional":
        wings += [
            {"span_m": round(0.32 * span, 2), "area_m2": round(0.18 * area, 3), "incidence_deg": 0.0, "position_m": [-0.65, 0.0, 0.0], "mass_kg": 0.07},
            {"span_m": round(0.15 * span, 2), "area_m2": round(0.09 * area, 3), "incidence_deg": 0.0, "dihedral_deg": 90.0, "position_m": [-0.67, 0.0, -0.10], "mass_kg": 0.04},
        ]
        surfaces = [
            {"type": "aileron", "wing": 0, "span_fraction": [0.45, 0.90], "chord_fraction": 0.25, "max_deg": 20.0, "tau_s": 0.04},
            {"type": "elevator", "wing": 1, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 22.0, "tau_s": 0.04},
            {"type": "rudder", "wing": 2, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 25.0, "tau_s": 0.04},
        ]
    elif kind == "flying_wing":
        wings[0]["sweep_deg"] = 20.0
        surfaces = [{"type": "elevon", "wing": 0, "span_fraction": [0.30, 0.92], "chord_fraction": 0.25, "max_deg": 22.0, "tau_s": 0.035}]
    else:
        wings += [
            {"span_m": round(0.20 * span, 2), "area_m2": round(0.12 * area, 3), "incidence_deg": 0.0, "dihedral_deg": 35.0, "position_m": [-0.66, 0.14, -0.08], "mass_kg": 0.05},
            {"span_m": round(0.20 * span, 2), "area_m2": round(0.12 * area, 3), "incidence_deg": 0.0, "dihedral_deg": -35.0, "position_m": [-0.66, -0.14, -0.08], "mass_kg": 0.05},
        ]
        surfaces = [
            {"type": "aileron", "wing": 0, "span_fraction": [0.45, 0.90], "chord_fraction": 0.25, "max_deg": 20.0, "tau_s": 0.04},
            {"type": "ruddervator", "wing": 1, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 22.0, "tau_s": 0.04},
            {"type": "ruddervator", "wing": 2, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 22.0, "tau_s": 0.04},
        ]
    d = {
        "name": f"rand_fw_{kind}",
        "mass": {"min_kg": mass, "max_kg": round(mass * 1.25, 2)},
        "aero": {"cruise_ms": cruise, "airspeed_min_ms": round(0.65 * cruise, 1), "airspeed_max_ms": round(1.45 * cruise, 1), "cd0": 0.03},
        "wings": wings,
        "surfaces": surfaces,
    }
    p = _verify_prediction(d, iters=100)
    assert "RLL_RATE_P" in p.values and "PTCH_RATE_P" in p.values


@pytest.mark.parametrize(("run_id", "vkind"), list(enumerate(["quadplane", "tiltrotor", "surface_tailsitter", "motor_tailsitter"])))
def test_random_vtols(run_id, vkind):
    rng = np.random.default_rng(600 + run_id)
    if vkind == "motor_tailsitter":
        d = {
            "name": f"rand_vtol_{vkind}",
            "frame": {"class": 1, "type": 1, "size_m": round(float(rng.uniform(0.46, 0.56)), 2)},
            "mass": {"min_kg": 1.55, "max_kg": 1.95},
            "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16},
            "prop": {"diameter_in": 10, "pitch_in": 5.5, "blades": 2},
            "battery": {"cells": 4},
            "wing": {"span_m": 1.20, "area_m2": 0.24, "incidence_deg": float(rng.uniform(43.0, 48.0)), "position_m": [-0.03, 0.0, -0.03], "mass_kg": 0.25, "cruise_ms": float(round(rng.uniform(17.5, 18.5), 1))},
        }
        p = _verify_prediction(d, iters=180)
        assert "Q_TAILSIT_RAT_FW" in p.values and p.speed
        return

    d = {
        "name": f"rand_vtol_{vkind}",
        "frame": {"class": 1, "type": 1, "size_m": 0.68},
        "vtol": {"type": "tailsitter" if vkind == "surface_tailsitter" else vkind},
        "mass": {"min_kg": 2.3, "max_kg": 2.8},
        "motor": {"kv": 760, "stator_diameter_mm": 28, "stator_height_mm": 10},
        "prop": {"diameter_in": 11, "pitch_in": 4.5, "blades": 2},
        "battery": {"cells": 4},
        "aero": {"cruise_ms": 19.0, "airspeed_min_ms": 13.0, "airspeed_max_ms": 28.0, "cd0": 0.03},
        "wings": (
            [
                {"span_m": 1.85, "area_m2": 0.44, "incidence_deg": 45.0, "position_m": [0.02, 0.0, -0.02], "mass_kg": 0.48},
                {"span_m": 0.55, "area_m2": 0.08, "incidence_deg": 45.0, "position_m": [-0.48, 0.0, 0.48], "mass_kg": 0.07},
                {"span_m": 0.26, "area_m2": 0.04, "incidence_deg": 45.0, "dihedral_deg": 90.0, "position_m": [-0.50, 0.0, 0.42], "mass_kg": 0.05},
            ]
            if vkind == "surface_tailsitter"
            else [
                {"span_m": 1.85, "area_m2": 0.44, "incidence_deg": 2.0, "position_m": [0.02, 0.0, -0.02], "mass_kg": 0.48},
                {"span_m": 0.55, "area_m2": 0.08, "incidence_deg": 0.0, "position_m": [-0.68, 0.0, 0.0], "mass_kg": 0.07},
                {"span_m": 0.26, "area_m2": 0.04, "incidence_deg": 0.0, "dihedral_deg": 90.0, "position_m": [-0.70, 0.0, -0.10], "mass_kg": 0.05},
            ]
        ),
        "surfaces": [
            {"type": "aileron", "wing": 0, "span_fraction": [0.45, 0.90], "chord_fraction": 0.25, "max_deg": 20.0, "tau_s": 0.04},
            {"type": "elevator", "wing": 1, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 22.0, "tau_s": 0.04},
            {"type": "rudder", "wing": 2, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 25.0, "tau_s": 0.04},
        ],
    }
    if vkind == "tiltrotor":
        d["vtol"] |= {"tilt_mask": 5, "tilt_type": 2}
    p = _verify_prediction(d, iters=120)
    assert p.values["Q_ENABLE"] == 1
    assert lua.render(p.vehicle, p.low, p.high, predict.GENTLE, plane=True)
    assert physics.analyze(p.vehicle.spec) is not None
