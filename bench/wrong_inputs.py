"""Typing and unit errors in a specification: is each refused, or does a new warning come?

    python bench/wrong_inputs.py

Each case changes one value of an example. A number is a factor on the value, ("=", x) replaces it. The errors that it misses are
values that a real vehicle can have.
"""
import copy
import tomllib
import warnings as python_warnings
from pathlib import Path

from ardumorph.physics import analyze, warnings
from ardumorph.spec import SpecError, parse_spec

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
CASES = {
    "quad10": {
        "mass.min_kg": (1000, 2.205), "mass.max_kg": (1000,), "mass.arm_kg": (1000, 10), "mass.body_size_m": (1000, 100, 0.1),
        "mass.payload_position_m": (1000,), "battery.mass_kg": (1000, 0.1), "battery.cells": (("=", 12), ("=", 2)),
        "battery.position_m": (1000, ("=", [0.3, 0.0, 0.0])), "battery.size_m": (1000, 10), "motor.kv": (10, 0.1, 2.5),
        "motor.resistance_ohm": (1000, 0.001, 10), "motor.no_load_current_a": (1000, 20), "motor.mass_kg": (1000, 10, 0.1),
        "motor.stator_diameter_mm": (0.1, ("=", 2212)), "prop.diameter_in": (2.54, 25.4), "prop.pitch_in": (("=", 45), 2.54),
        "prop.blades": (("=", 20),), "prop.mass_kg": (1000, 10), "prop.thrust_max_n": (1 / 9.81, 1000 / 9.81, 4)},
    "plane": {
        "aero.cruise_ms": (3.6, 0.5), "aero.airspeed_min_ms": (("=", 8.0),), "aero.cd0": (10,), "mass.min_kg": (1000, 2.205),
        "wings.0.span_m": (1000, 100), "wings.0.area_m2": (100, 10000, 0.1), "wings.0.incidence_deg": (("=", 90),),
        "wings.0.position_m": (-1, ("=", [-0.3, 0.0, 0.0]), ("=", [0.3, 0.0, 0.0])), "wings.0.mass_kg": (1000,),
        "wings.0.dihedral_deg": (("=", 45),)}}


def changed(base: dict, path: str, change) -> dict:
    d = copy.deepcopy(base)
    *parents, key = path.split(".")
    table = d
    for name in parents:
        table = table[int(name)] if isinstance(table, list) else table[name]
    if isinstance(change, tuple):
        table[key] = change[1]
    else:
        table[key] = [change * x for x in table[key]] if isinstance(table[key], list) else change * table[key]
    return d


def answer(d: dict, known: set) -> str | None:
    """The refusal or the first warning that the example does not have. None: the error passes in silence."""
    try:
        new = [w for w in warnings(analyze(parse_spec(d))) if w[:25] not in known]
    except SpecError as error:
        return f"refused: {error}"
    return f"warning: {new[0]}" if new else None


def main():
    python_warnings.simplefilter("ignore", RuntimeWarning)  # impossible values overflow in the wing model before the check
    found = total = 0
    for name, cases in CASES.items():
        base = tomllib.loads((EXAMPLES / f"{name}.toml").read_text(encoding="utf-8"))
        known = {w[:25] for w in warnings(analyze(parse_spec(base)))}
        for path, changes in cases.items():
            for change in changes:
                text = answer(changed(base, path, change), known)
                total, found = total + 1, found + (text is not None)
                label = f"= {change[1]}" if isinstance(change, tuple) else f"x {change:.4g}"
                print(f"{name:7} {path:25} {label:20} {(text or 'NOT FOUND')[:110]}")
    print(f"{found} of {total} found")


if __name__ == "__main__":
    main()
