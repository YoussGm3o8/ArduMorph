"""The functions that the ArduMorph app (app/) calls. Arguments and results are JSON, and an error is a result: {"error": text}.

Desktop: python -m ardumorph.app NAME, with the JSON list of arguments on stdin. It prints {"progress": x} lines, then the result.
Browser: the app calls call() in Pyodide.
"""

import contextlib
import json
import math
import re
import sys
import tomllib

import numpy as np

from . import spec
from .physics import analyze, at_site, warnings
from .spec import TuneError

# ponytail: the tuner modules are imported in the functions that use them: the app starts a new process for each check

# spec names in error messages -> the names in the app
_PLAIN = {
    "mass.min_kg": "the weight", "mass.max_kg": "the weight with payload", "mass.inertia_kgm2": "the inertia",
    "frame.size_m": "the frame size", "frame.class": "the frame class", "frame.type": "the frame type",
    "battery.cells": "the battery cells", "battery.cell_v_min": "the minimum cell voltage", "battery.cell_v_max": "the maximum cell voltage",
    "motor.stator_diameter_mm": "the stator diameter", "motor.stator_height_mm": "the stator height",
    "motor.mass_kg": "the weight of one motor", "motor.no_load_current_a": "the no-load current of the motor",
    "prop.mass_kg": "the weight of one propeller", "battery.mass_kg": "the battery weight", "mass.arm_kg": "the weight of one arm",
    "motor.kv": "the motor KV", "motor.resistance_ohm": "the motor resistance", "motor.tau_s": "the motor lag",
    "prop.diameter_in": "the propeller diameter", "prop.pitch_in": "the propeller pitch",
    "prop.thrust_max_n": "the thrust of one motor", "prop.torque_scale": "the propeller torque scale", "prop.blades": "the propeller blades",
    "esc.telemetry": "ESC telemetry",
    "wing.span_m": "the wing span", "wing.area_m2": "the wing area", "wing.incidence_deg": "the wing angle",
    "wing.dihedral_deg": "the wing dihedral", "wing.sweep_deg": "the wing sweep", "wing.cm0": "the wing pitching moment",
    "wing.airfoil": "the airfoil", "wing.zero_lift_deg": "the zero-lift angle", "wing.cl_max": "the largest lift coefficient",
    "wing.position_m": "the wing centre", "wing.mass_kg": "the wing weight", "wing.cruise_ms": "the cruise airspeed",
    "aero.cruise_ms": "the cruise airspeed", "aero.airspeed_min_ms": "the minimum airspeed",
    "aero.airspeed_max_ms": "the maximum airspeed", "aero.cd0": "the zero-lift drag",
    "vtol.type": "the VTOL type", "vtol.tilt_mask": "the tilt motor mask", "vtol.tilt_type": "the tilt type",
    "vtol.tilt_max_deg": "the maximum tilt angle", "vtol.tilt_rate_dps": "the tilt rate",
    "vtol.tilt_tau_s": "the tilt servo lag", "vtol.assist_speed_ms": "the VTOL assist speed",
    "vtol.tilt_yaw_angle_deg": "the vectored yaw angle",
    "heli.rotor_diameter_m": "the main rotor diameter", "heli.blades": "the rotor blade count",
    "heli.blade_chord_m": "the blade chord", "heli.blade_mass_kg": "the blade mass",
    "heli.head_rpm": "the head RPM", "heli.cyclic_max_deg": "the cyclic pitch limit",
    "heli.collective_max_deg": "the collective pitch limit", "heli.servo_tau_s": "the swash servo lag",
    "heli.rotor_height_m": "the rotor height", "heli.tail_arm_m": "the tail boom arm",
    "heli.dual_separation_m": "the dual rotor separation", "heli.h_dcp_scaler": "H_DCP_SCALER", "heli.collective_travel_deg": "the collective servo travel", "heli.head_type": "the rotor head type",
    "yaw_servo.max_deg": "the tail servo max angle", "yaw_servo.tau_s": "the tail servo lag",
    "tilt.max_deg": "the tilt servo max angle", "tilt.tau_s": "the tilt servo lag",
    "tilt.cg_below_rotors_m": "the CG depth below rotors",
    "vanes.area_m2": "the vane area", "vanes.arm_m": "the vane moment arm",
    "vanes.max_deg": "the vane max deflection", "vanes.tau_s": "the vane servo lag",
    "controller.loop_hz": "the PID loop rate", "controller.fast_rate": "fast rate mode",
    "controller.gyro_rate_hz": "the gyro rate",
    "missing field": "enter",
}


def _fields(text: str) -> list[str]:
    """The specification fields that an error message is about: the app marks them."""
    return list(dict.fromkeys(m[0] for m in re.finditer(r"\b([a-z_]+)(?:\[\d+\])?\.([a-z_]\w*)", text) if m[2] in spec.KEYS.get(m[1], ())))


def _figures(v) -> list[dict]:
    """The pre-build figures of the report for the Airframe tab: [{"label", "value", "note", "more"}]. more: only in the Compare tab. A range goes over the payload."""
    from . import aero, cruise, export, physics

    s, out = v.spec, []
    air = at_site(v)

    def add(label, values, unit, note, digits=0, more=False):
        lo, hi = (f"{x:.{digits}f}" for x in (min(values), max(values)))
        out.append({"label": label, "value": (lo if lo == hi else f"{lo}–{hi}") + unit, "note": note, "more": more})

    cases = (air.min, air.max) if s.mass_max > s.mass_min else (air.max,)
    if s.rotors and s.heli is None:
        ends = [physics.pack_ends(air, c) for c in cases]
        add("Hover time", [physics.hover_minutes(air, c, e) for c, e in zip(cases, ends)], " min", f"Still air, {100 * physics.USABLE:.0f}% of the pack", 1)
        add("Hover current", [e.hover_current_full for e in ends], " A", "Full pack", 1)
        add("Full throttle current", [ends[-1].full_current], " A", f"{ends[-1].motor_current_max:.0f} A in the largest motor")
        add("Lean limit, empty pack", [ends[-1].lean_empty], "°", "Full payload, below 30° is low")
        add("Motor heat in hover", [ends[-1].hover_loss], " W", "Hottest motor, full payload")
        if not s.wings:
            add("Level speed", [export.level_speed(air, air.max, min(export.ANGLE_MAX_DEFAULT, export.lean_limit(air.max)))], " m/s", "Lean of 30° or less, full payload")
    flights = [cruise.cruise(v, c) for c in cases]
    if all(flights):
        i = [f.range_index for f in flights]
        add("Range", [float(f.km[k]) for f, k in zip(flights, i)], " km", f"Estimate at {flights[-1].speed[i[-1]]:.0f} m/s, no wind", 1)
        add("Longest flight", [float(f.minutes.max()) for f in flights], " min", f"Estimate at {flights[-1].speed[flights[-1].endurance_index]:.0f} m/s, no wind", 1, more=True)
    climbs = [cruise.climb_rate(v, c) for c in cases]
    if all(climbs):
        add("Climb, full throttle", climbs, " m/s", "Estimate, full pack", 0, more=True)
    if s.wings:
        add("Stall speed", [aero.stall_speed(s, v.max.mass)], " m/s", "Full payload", 1)
        top = aero.max_level_speed(v)
        if top is not None:
            add("Top speed", [top], " m/s", "Level flight, full payload" + (", sea level" if s.site else ""), 1)
    return out


def _sections(s) -> list[dict]:
    """The section of each wing for the drawings (x aft from the leading edge, z up, for a chord of 1), and its values at cruise."""
    from . import aero, airfoil

    return [{"airfoil": w.airfoil, "own": w.airfoil is None and (w.zero_lift, w.cm0, w.stall) != (0.0, 0.0, aero.STALL),
             "outline": airfoil.outline(w.airfoil).round(5).tolist(), "zero_lift_deg": math.degrees(w.zero_lift),
             "cl_max": aero.wing_cl_max(w), "cm0": w.cm0, "reynolds": s.cruise * w.area / w.span / airfoil.VISCOSITY} for w in s.wings]


def check(d: dict) -> dict:
    """What ArduMorph understands from a specification, to compare with the vehicle."""
    from .frames import motor_channels, motor_test_letters
    from .physics import battery_capacity

    s = spec.parse_spec(d)
    v = analyze(s)
    air = at_site(v)
    full, estimated = spec.complete(d)
    raw_motors = full.get("motors", [])
    channels = motor_channels(s.frame_class, len(raw_motors))
    letters = motor_test_letters(s.frame_class, s.frame_type, [(m["position_m"][0], m["position_m"][1]) for m in raw_motors])
    motors = [{
        "x": float(r.position[0]), "y": float(r.position[1]), "z": float(r.position[2]),  # as placed (a bicopter has its height)
        "spin": m["spin"], "axis": [float(a) for a in r.axis],
        "number": ch + 1, "test_letter": letter,
    } for m, r, ch, letter in zip(raw_motors, s.rotors, channels, letters)]
    prop_m = s.heli.rotor_diameter if s.heli else s.prop_diameter
    return {"motors": motors, "warnings": warnings(air), "hover": [air.min.learned_hover, air.max.learned_hover], "thrust_to_weight": [air.min.twr, air.max.twr],
            "prop_m": prop_m, "lua_mixer": s.frame_class is None and bool(motors), "wing": bool(s.wings), "wings": _sections(s), "figures": _figures(v),
            "estimated": {name: full[name.split(".")[0]][name.split(".")[1]] for name in estimated},
            "capacity_mah": 1000 * battery_capacity(s),
            "parts_kg": s.battery_mass + sum((r.motor_mass or s.motor_mass) + (r.prop_mass or s.prop_mass) for r in s.rotors) if s.rotors and s.heli is None else None}


def tune(d: dict, first_flight=True, model=None, profile="standard", progress=None, iters=300) -> dict:
    """model: path of a surrogate model file; None is the model of the package. profile: predict.predict."""
    from . import export, surrogate
    from .predict import predict
    from .tune import PROFILES

    s = spec.parse_spec(d)
    checked = check(d)
    p = predict(s, surrogate.load(model) if model else None, iters, first_flight, progress, profile=profile)
    cases, cross, stall = _margin_groups(list(p.checks), s.mass_max > s.mass_min)
    worst = lambda names, k: [min(float(p.checks[case][k][axis]) for case in names) for axis in range(3)]
    out = checked | {"files": export.files(p.vehicle, p.values, p.script, p.report), "maiden": p.maiden, "factor": float(p.factor),
                     "phase_margin": worst(cases, 0), "gain_margin": worst(cases, 1), "limits": list(PROFILES[profile][:2])}
    if cross:
        out |= {"cross_phase_margin": worst(cross, 0), "cross_gain_margin": worst(cross, 1)}
    if stall:
        out |= {"stall_phase_margin": worst(stall, 0), "stall_gain_margin": worst(stall, 1)}
    out["gains"] = _gains(p)
    out["response"] = _response(p)
    if p.upset is not None:  # motor-only tailsitter; not ok: no rung of WING_LADDER passes, the tune is the best of them
        from . import upset
        out["disturbance"] = {"ok": bool(p.upset.ok), "error": float(p.upset.worst), "limit": upset.LIMIT, "dash": float(p.upset.dash),
                              "dash_limit": upset.DASH_LIMIT, "ground": bool(p.upset.alt_min < upset.GROUND)}
    return out


def _margin_groups(names: list, payload_range: bool) -> tuple:
    """The check names for the app rows: (each mass and airspeed, own limits), (the gains of one payload end at the other,
    only with a payload range), (through the wing stall). The cross rows have lower limits. Hover gains flown at airspeed
    (predict.kind "hover") are for the hover_limit warning only and can fail by design: in no group."""
    from .predict import kind

    group = lambda k: [n for n in names if kind(n) == k]
    return group("own") or list(names), group("cross") if payload_range else [], group("stall")


_AXES = (("Roll", "RLL"), ("Pitch", "PIT"), ("Yaw", "YAW"))


def _gains(p) -> list:
    """The tuned gains for the app table: [{"label", "axes": [{"axis", "P", "I", "D", "FF", "angle_P", "names"}]}], the parameter
    file set (minimum mass). A vehicle with a wing has one entry for hover and one for each airspeed of the Lua schedule.
    "names": the firmware parameter of each gain (None: not in the file, the firmware default); None for a point that ardumorph.lua
    sets in flight."""
    from .params import plane

    wing = bool(p.vehicle.spec.wings)
    rename = (lambda n: next(iter(plane({n: 0.0})))) if wing else (lambda n: n)

    def copter(values, named=True):
        return [{"axis": name, **{k: float(values.get(f"ATC_RAT_{a}_{k}", 0.0)) for k in ("P", "I", "D", "FF")},
                 "angle_P": float(values.get(f"ATC_ANG_{a}_P", 0.0)),
                 "names": {k: rename(n) if n in values else None for k, n in (*((k, f"ATC_RAT_{a}_{k}") for k in ("P", "I", "D", "FF")), ("angle_P", f"ATC_ANG_{a}_P"))}
                 if named else None}
                for name, a in _AXES]
    if p.speed:
        return [{"label": "Hover" if k == 0 else f"{round(sp.sensor, 1):g} m/s", "axes": copter(sp.low if k else p.values, k == 0)} for k, sp in enumerate(p.speed)]
    out = [{"label": "Hover", "axes": copter(p.values)}] if any(k.startswith("ATC_RAT_") for k in p.values) else []
    if "RLL_RATE_P" in p.values:  # ArduPlane fixed-wing loops; the angle P is 1 / TCONST
        v = p.values
        out.append({"label": f"{v['AIRSPEED_CRUISE']:g} m/s", "axes": [
            {"axis": name, **{k: float(v[f"{a}_RATE_{k}"]) for k in ("P", "I", "D", "FF")}, "angle_P": 1.0 / float(v[f"{a}2SRV_TCONST"]),
             "names": {**{k: f"{a}_RATE_{k}" for k in ("P", "I", "D", "FF")}, "angle_P": f"{a}2SRV_TCONST (1 / value)"}}
            for name, a in (("Roll", "RLL"), ("Pitch", "PTCH"))]})
    return out


def _response(p, seconds: float = 1.2, points: int = 120):
    """Predicted closed-loop step response in hover at minimum mass (the plant model of the tuner, with the exported gains):
    the shaped target angle (Stabilize input shaping) and the angle of each axis, as a fraction of the step. None without rotors.
    No default-gain curve: on the nominal model the defaults track a step well too; they fail on the margins (delay, flex)."""
    from . import sim, tune
    v = p.values
    if not any(k.startswith("ATC_RAT_") for k in v):
        return None
    plant = tune.axis_plants(p.vehicle, p.vehicle.min)
    dt = p.vehicle.dt
    # rate P, I, D, filters, angle P and the exported rate FF (a first-flight helicopter scales it)
    tuned = np.array([[float(v.get(f"ATC_RAT_{a}_{k}", 0.0)) for k in ("P", "I", "D", "FLTD", "FLTE")]
                      + [float(v.get(f"ATC_ANG_{a}_P", 4.5)), float(v.get(f"ATC_RAT_{a}_FF", 0.0))] for _, a in _AXES])
    angle, rate, _ = tune.scenarios(plant, dt)
    zero = np.zeros_like(angle)
    d = sim.discretize(plant, dt)
    n = min(angle.shape[1], int(seconds / dt))
    keep = np.linspace(0, n - 1, points).astype(int)
    angle, rate, zero = angle[:, :n], rate[:, :n], zero[:, :n]  # fly only the plotted part
    ours = np.clip((angle - sim.rollout(plant, d, tuned, angle, rate, zero, zero, dt)[0]) / tune.ANGLE_STEP, -1.0, 2.0)
    r = lambda x: [round(float(y), 4) for y in x]
    return {"t": r(keep * dt), "axes": {name: {"target": r(angle[i, keep] / tune.ANGLE_STEP), "angle": r(ours[i, keep])}
                                         for i, (name, _) in enumerate(_AXES)}}


def calibrate(d: dict, log: str) -> dict:
    """log: path of a dataflash log."""
    from . import calibrate as calibration

    before = analyze(spec.parse_spec(d)).min
    out, m = calibration.calibrate(d, log)
    try:
        flown = {"flown": calibration.flown(out, m, log)}
    except calibration.LogError as error:  # the calibration is good
        flown = {"flown": [], "flown_problem": str(error)}
    return {"spec": out, **flown, "hover": [before.hover, m.hover], "response": [None if m.misfit is not None and x > calibration.MISFIT else float(ka) for ka, x in zip(m.ka, m.misfit if m.misfit is not None else m.ka)], "motor_lag": m.tau, "warnings": list(m.warnings)}


def analyze_log(d: dict | None, log: str) -> dict:
    """logs.summary of the dataflash log at the path log, for the Log tab. d: the specification of the vehicle: then "calibration" has the
    result of calibrate(), with the margins of the gains that flew, or "calibration_problem" tells why not. A gain margin that is infinite (no crossing in the band of
    the chirp) becomes null: JSON has no such number. A margin that noise hides becomes "not measured". noise_text: the lines of noise.text."""
    from . import logs, noise

    out = logs.summary(log)
    out["noise_text"] = [line[:1].upper() + line[1:] for line in noise.text(out["noise"])]
    for row in out["surfaces"] + out["axes"]:
        row |= {k: "not measured" if math.isnan(row[k]) else row[k] if math.isfinite(row[k]) else None for k in ("pm", "gm") if k in row}
    if d is not None:
        try:
            out["calibration"] = calibrate(d, log)
        except ValueError as error:
            out["calibration_problem"] = str(error)
    return out


def train(vehicles: int, seed: int, path: str, progress=None) -> dict:
    """Tune `vehicles` random vehicles and train the surrogate model on them (needs torch). path: the new model file."""
    import numpy as np
    import torch

    from . import surrogate

    path = path if path.endswith(".npz") else path + ".npz"  # np.savez_compressed adds it
    chunks, done = math.ceil(vehicles / 84), []
    def tuned(_):
        done.append(1)
        if progress:
            progress(0.95 * len(done) / chunks)
    data = surrogate.make_dataset(vehicles, seed, "cuda" if torch.cuda.is_available() else "cpu", chunk=84, progress=tuned)
    trained = [0]
    def on_member(msg):
        if progress and msg.startswith("ensemble member "):
            trained[0] += 1
            progress(0.95 + 0.05 * min(trained[0] / surrogate.ENSEMBLE, 1.0))
    model = surrogate.train(data, progress=on_member)
    np.savez_compressed(path, **model)
    return {"path": path, "vehicles": int(model["vehicles"]), "dropped": int(len(data["ok"]) - model["vehicles"])}


def motors() -> list[dict]:
    """The motor catalog (data/motors.json), sorted by name. The values are from the manufacturer page in "source". For a
    stator size that the manufacturer does not publish, "notes" tells where it comes from."""
    from pathlib import Path

    return sorted(json.loads((Path(__file__).parent / "data" / "motors.json").read_text(encoding="utf-8")), key=lambda m: m["name"])


def parts(kind: str) -> list[dict]:
    """The propeller or battery catalog (data/props.json, data/batteries.json, from FPV-DB, CC BY 4.0, and OpenCopterCalc, MIT). Sorted by name."""
    from pathlib import Path

    if kind not in ("props", "batteries"):
        raise ValueError(f"no catalog {kind!r}")
    return json.loads((Path(__file__).parent / "data" / f"{kind}.json").read_text(encoding="utf-8"))["items"]


def design(requirements: dict) -> dict:
    from .design import design

    return design(requirements)


def step(d: dict, path: str, front_deg: float | None = None, propellers: str | None = None) -> dict:
    """The specification with the geometry of a STEP file: cad.py."""
    from . import cad

    g = cad.read(path, front_deg, propellers)
    return {"spec": cad.apply(d, g), "front_deg": round(g.front_deg, 1) % 360, "text": cad.text(g)}


def gazebo(d: dict, folder: str, step_file: str | None = None, front_deg: float | None = None, propellers: str | None = None) -> str:
    """Write the Gazebo model, with the shape of the STEP file if there is one: gazebo_export.py."""
    from . import cad, gazebo_export

    vehicle = spec.parse_spec(d)
    out = gazebo_export.export(vehicle, folder, shape=cad.read(step_file, front_deg, propellers) if step_file else None)
    return f"The Gazebo model of {vehicle.name} is in {out['readme'].parent}. README.txt tells how to start it."


def ports() -> list[str]:
    """The serial ports of this computer (flight controllers on USB), or [] without pyserial."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return sorted(p.device for p in list_ports.comports())


@contextlib.contextmanager
def _link_errors():
    try:
        yield
    except ModuleNotFoundError as error:
        raise ValueError("the upload needs pymavlink and pyserial: run uv sync --extra upload") from error
    except RuntimeError as error:  # no heartbeat, armed, missing parameters: the message is for the user
        raise ValueError(str(error)) from error


def upload(files: dict | str, device: str, dry_run: bool = False, vehicle: str | None = None) -> dict:
    """Load the exported files (name -> text, or the path of their folder) into the flight controller at device: ardumorph.upload.upload.
    dry_run: only compare the tune with the parameters of the vehicle.
    The backup of the old parameters and the undo folder go to ~/ArduMorph/backups: the folder of the files is temporary."""
    import tempfile
    from pathlib import Path

    from . import upload as uploader

    with tempfile.TemporaryDirectory() as folder:
        if isinstance(files, str):
            folder = files
        else:
            for name, text in files.items():
                Path(folder, Path(name).name).write_text(text, encoding="utf-8", newline="\n")
        with _link_errors():
            return uploader.upload(folder, device, log=lambda *_: None, backup_dir=Path.home() / "ArduMorph" / "backups", dry_run=dry_run, vehicle_id=vehicle)


def undo(device: str | None = None) -> dict | None:
    """The last upload to the vehicle at device (None: to any vehicle): {"when": its time, "folder": its undo folder}. The upload of this folder
    is the undo."""
    from pathlib import Path

    from . import upload as uploader

    with _link_errors():
        vehicle = uploader.vehicle_id(device) if device else None
    folders = uploader.undo_folders(Path.home() / "ArduMorph" / "backups", vehicle)
    if not folders:
        return None
    path, info = folders[-1]
    if not info["finished"] and info["undoes"] and (again := uploader._undo_info(info["undoes"])):  # an undo that broke off: the same undo again
        path, info = Path(info["undoes"]), again
    return {"when": info["when"], "folder": str(path)}


FUNCTIONS = {"check": check, "tune": tune, "calibrate": calibrate, "analyze": analyze_log, "train": train, "read": tomllib.loads, "write": spec.to_toml,
             "ports": ports, "upload": upload, "undo": undo, "motors": motors, "parts": parts, "design": design, "step": step, "gazebo": gazebo}


def _plain(x):
    """A numpy number as a float, and a date of a TOML file as text."""
    return x.isoformat() if hasattr(x, "isoformat") else _finite(float(x))


def _finite(x):
    if isinstance(x, dict):
        return {k: _finite(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_finite(v) for v in x]
    return None if isinstance(x, float) and not math.isfinite(x) else x


def call(name: str, arguments: str, progress=None) -> str:
    """Call one of FUNCTIONS with JSON arguments."""
    try:
        result = FUNCTIONS[name](*json.loads(arguments), **({"progress": progress} if progress else {}))
        try:
            return json.dumps({"result": result}, default=_plain, allow_nan=False)
        except ValueError:  # JSON has no nan or inf: the app shows such a value as absent
            return json.dumps({"result": _finite(result)}, default=_plain)
    except TuneError as error:
        return json.dumps({"error": "No tune is stable enough for this drone. Try a smaller payload, and check the motor, propeller and weight values.", "details": str(error)})
    except ValueError as error:  # SpecError, LogError, TOML errors
        text = re.sub(r"wings\[(\d+)\]\.(\w+)", lambda m: f"wing.{m[2]} (wing {int(m[1]) + 1})", str(error))
        text = re.sub(r"surfaces\[(\d+)\]\.(\w+)", lambda m: f"surface {int(m[1]) + 1} {m[2].replace('_', ' ')}", text)
        text = re.sub(r"motors\[(\d+)\]\.(\w+)", lambda m: f"motor {int(m[1]) + 1} {m[2].replace('_', ' ')}", text)
        for field, plain in _PLAIN.items():
            text = text.replace(field, plain)
        fields = _fields(str(error))
        return json.dumps({"error": text[:1].upper() + text[1:]} | ({"fields": fields} if fields else {}))
    except Exception as error:  # noqa: BLE001 - the app shows it
        return json.dumps({"error": "The tuner stopped with an error.", "details": f"{type(error).__name__}: {error}"})


def _serve():
    """Persistent JSON-lines worker for fast desktop check/read/write requests."""
    for raw in sys.stdin:
        line = raw.strip()
        if not line:
            continue
        try:
            req = json.loads(line)
            name = req["name"]
            args = req["arguments"]
            args_str = args if isinstance(args, str) else json.dumps(args)
            print(call(name, args_str), flush=True)
        except Exception as error:  # noqa: BLE001 - keep worker alive on malformed request
            print(json.dumps({"error": "Invalid request.", "details": f"{type(error).__name__}: {error}"}), flush=True)


if __name__ == "__main__":
    from . import upset
    upset.use_workers()  # a long tune flies the tailsitter check in worker processes
    if len(sys.argv) > 1 and sys.argv[1] == "--serve":
        _serve()
    else:
        progress = lambda x: print(json.dumps({"progress": x}), flush=True)
        print(call(sys.argv[1], sys.stdin.read(), progress if sys.argv[1] in ("tune", "train") else None))
