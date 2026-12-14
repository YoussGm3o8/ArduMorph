"""The functions that the ArduMorph app (app/) calls. Arguments and results are JSON, and an error is a result: {"error": text}.

Desktop: python -m ardumorph.app NAME, with the JSON list of arguments on stdin. It prints {"progress": x} lines, then the result.
Browser: the app calls call() in Pyodide.
"""

import json
import math
import re
import sys
import tomllib

from . import spec
from .physics import analyze, warnings
from .spec import TuneError

# ponytail: the tuner modules are imported in the functions that use them: the app starts a new process for each check

# spec names in error messages -> the names in the app
_PLAIN = {"mass.min_kg": "the weight", "mass.max_kg": "the weight with payload", "frame.size_m": "the frame size", "battery.cells": "the battery cells",
          "motor.stator_diameter_mm": "the stator diameter", "motor.stator_height_mm": "the stator height", "motor.kv": "the motor KV",
          "prop.diameter_in": "the propeller diameter", "prop.pitch_in": "the propeller pitch", "prop.thrust_max_n": "the thrust of one motor", "mass.inertia_kgm2": "the inertia",
          "prop pitch/diameter": "propeller pitch divided by diameter", "wing.span_m": "the wing span", "wing.area_m2": "the wing area",
          "wing.incidence_deg": "the wing angle", "wing.position_m": "the wing centre", "wing.mass_kg": "the wing weight", "wing.cruise_ms": "the cruise airspeed", "aero.cruise_ms": "the cruise airspeed",
          "missing field": "enter"}


def check(d: dict) -> dict:
    """What ArduMorph understands from a specification, to compare with the vehicle."""
    s = spec.parse_spec(d)
    v = analyze(s)
    full, estimated = spec.complete(d)
    motors = [{"x": m["position_m"][0], "y": m["position_m"][1], "spin": m["spin"]} for m in full.get("motors", [])]
    prop_m = s.heli.rotor_diameter if s.heli else s.prop_diameter
    return {"motors": motors, "warnings": warnings(v), "hover": [v.min.hover, v.max.hover], "thrust_to_weight": [v.min.twr, v.max.twr],
            "prop_m": prop_m, "lua_mixer": s.frame_class is None and bool(motors), "wing": bool(s.wings),
            "estimated": {name: full[name.split(".")[0]][name.split(".")[1]] for name in estimated}}


def tune(d: dict, first_flight=True, model=None, progress=None, iters=300) -> dict:
    """model: path of a surrogate model file; None is the model of the package."""
    from . import export, surrogate
    from .predict import predict

    s = spec.parse_spec(d)
    checked = check(d)
    p = predict(s, surrogate.load(model) if model else None, iters, first_flight, progress)
    # each mass, and each airspeed of a wing; not the cross checks, which have lower limits
    cases = [name for name in p.checks if "gains at" not in name and not name.startswith("through the stall")] or list(p.checks)
    worst = lambda k: [min(float(p.checks[case][k][axis]) for case in cases) for axis in range(3)]
    return checked | {"files": export.files(p.vehicle, p.values, p.script, p.report), "maiden": p.maiden, "factor": float(p.factor),
                      "phase_margin": worst(0), "gain_margin": worst(1)}


def calibrate(d: dict, log: str) -> dict:
    """log: path of a dataflash log."""
    from . import calibrate as calibration

    before = analyze(spec.parse_spec(d)).min
    out, m = calibration.calibrate(d, log)
    return {"spec": out, "hover": [before.hover, m.hover], "response": m.ka.tolist(), "motor_lag": m.tau, "warnings": list(m.warnings)}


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


FUNCTIONS = {"check": check, "tune": tune, "calibrate": calibrate, "train": train, "read": tomllib.loads, "write": spec.to_toml}


def call(name: str, arguments: str, progress=None) -> str:
    """Call one of FUNCTIONS with JSON arguments."""
    try:
        result = FUNCTIONS[name](*json.loads(arguments), **({"progress": progress} if progress else {}))
        return json.dumps({"result": result}, default=float)
    except TuneError as error:
        return json.dumps({"error": "No tune is stable enough for this drone. Try a smaller payload, and check the motor, propeller and weight values.", "details": str(error)})
    except ValueError as error:  # SpecError, LogError, TOML errors
        text = re.sub(r"wings\[(\d+)\]\.(\w+)", lambda m: f"wing.{m[2]} (wing {int(m[1]) + 1})", str(error))
        for field, plain in _PLAIN.items():
            text = text.replace(field, plain)
        return json.dumps({"error": text[:1].upper() + text[1:]})
    except Exception as error:  # noqa: BLE001 - the app shows it
        return json.dumps({"error": "The tuner stopped with an error.", "details": f"{type(error).__name__}: {error}"})


if __name__ == "__main__":
    progress = lambda x: print(json.dumps({"progress": x}), flush=True)
    print(call(sys.argv[1], sys.stdin.read(), progress if sys.argv[1] in ("tune", "train") else None))
