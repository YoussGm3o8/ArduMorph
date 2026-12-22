"""Compare the figures of ArduMorph with those of eCalc xcopterCalc (https://www.ecalc.ch/xcoptercalc.php).

    python bench/ecalc.py sheet      what to type in eCalc for each vehicle
    python bench/ecalc.py compare    the comparison with local/ecalc.toml

A person types the values and reads the results. The terms of eCalc (section 2.4) do not allow automated calculations, and
its results have a copyright (section 9.1). Thus this script does not open eCalc, and git ignores local/ecalc.toml. Do not commit
or publish the results. This is a check by hand, not a test.
"""

import sys
import tomllib
from dataclasses import replace
from pathlib import Path

from ardumorph import physics
from ardumorph.spec import CHEMISTRIES, load_spec

ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "local" / "ecalc.toml"
VEHICLES = ("quad5", "quad10", "hexa15", "x8_coax")
TOLERANCE = 0.15  # eCalc gives +/-15 % as its own accuracy
FIGURES = {"hover_min": "Hover Flight Time (min)", "twr": "Thrust-Weight", "hover_current_a": "Total Drive, Current @ Hover (A)",
           "full_current_a": "Total Drive, Current @ Maximum (A)"}


def ours(name: str) -> dict[str, float]:
    """The figures of ArduMorph at maximum mass, full pack, sea level, without prop.thrust_max_n: eCalc has no such input."""
    v = physics.analyze(replace(load_spec(ROOT / "examples" / f"{name}.toml"), thrust_max=None))
    ends, idle = physics.pack_ends(v, v.max), v.spec.avionics_power / (v.spec.cells * v.spec.cell_v_max)
    return {"hover_min": physics.hover_minutes(v, v.max, ends), "twr": ends.twr_full, "hover_current_a": ends.hover_current_full - idle,
            "full_current_a": ends.full_current - idle}


def compare(results: dict) -> list[tuple[str, str, float, float, float]]:
    """(vehicle, figure, ArduMorph, eCalc, ArduMorph / eCalc - 1) for each figure in the results."""
    rows = []
    for name, given in results.items():
        if name not in VEHICLES or set(given) - set(FIGURES):
            raise ValueError(f"[{name}]: use {', '.join(VEHICLES)} with {', '.join(FIGURES)}")
        model = ours(name)
        rows += [(name, k, model[k], x, model[k] / x - 1) for k, x in given.items() if x]
    return rows


def sheet(name: str) -> str:
    s = load_spec(ROOT / "examples" / f"{name}.toml")
    coax = s.frame_class in (4, 5)
    n = len(s.rotors)
    nominal = CHEMISTRIES[s.battery_chemistry]
    lines = [
        ("Model weight", f"{1000 * s.mass_max:.0f} g, incl. Drive"),
        ("Rotors", f"{n}, {'coax' if coax else 'flat'}"),
        ("FCU tilt limit, elevation, temperature, pressure", "no limit, 0 m, 15 °C, 1013 hPa"),
        ("Battery", f"custom, {s.cells}S 1P, {1000 * physics.battery_capacity(s):.0f} mAh, max. discharge {100 * physics.USABLE:.0f} %, charge state full"),
        ("Battery cell", f"{physics.battery_resistance(s) / s.cells:.4f} Ohm, {1000 * s.battery_mass / s.cells:.0f} g, {nominal[0]:g} V when full"),
        ("Controller", "custom, 0 Ohm, a current that is high enough"),
        ("Accessories", f"{s.avionics_power / (s.cells * 3.7):.2f} A, 0 g"),
        ("Motor", f"custom, {s.kv:g} KV, no-load {s.no_load_current:g} A, {s.resistance:g} Ohm, {1000 * s.motor_mass:.0f} g"),
        ("Propeller", f"APC Electric or the nearest type, {s.prop_diameter / 0.0254:.1f} x {s.prop_pitch / 0.0254:.1f} in, {s.prop_blades} blades, gear 1:1"),
    ]
    return "\n".join([f"[{name}]", *(f"  {a + ':':50}{b}" for a, b in lines)])


def main() -> None:
    if sys.argv[1:] == ["sheet"]:
        print("\n\n".join(sheet(n) for n in VEHICLES))
        print(f"\nWrite the results in {RESULTS}, one table for each vehicle:\n\n[{VEHICLES[0]}]")
        print("\n".join(f"{k} = 0  # {label}" for k, label in FIGURES.items()))
    elif sys.argv[1:] == ["compare"]:
        print(f"{'vehicle':10}{'figure':18}{'ArduMorph':>10}{'eCalc':>9}{'':>8}")
        for name, k, a, b, off in compare(tomllib.loads(RESULTS.read_text(encoding="utf-8"))):
            print(f"{name:10}{k:18}{a:10.1f}{b:9.1f}{100 * off:+7.0f} %{'  <- more than the tolerance' if abs(off) > TOLERANCE else ''}")
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
