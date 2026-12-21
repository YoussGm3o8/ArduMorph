"""The propulsion model against thrust-stand data that the model was not fitted to: the MAD Components 2026 brochure
tables (tests/data/mad_bench.json) with the motor data of the catalog. docs/results.md section 4 gives these numbers."""

import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from ardumorph import physics
from ardumorph.spec import load_spec

ROOT = Path(__file__).resolve().parent.parent
IN, GF = 0.0254, 9.80665e-3


def _ratios():
    """Model over measured, for each row at 30 % throttle or more: rotor speed and thrust at the throttle and voltage of
    the row, and the battery current that the model needs for the measured thrust (the hover current)."""
    data = json.loads((ROOT / "tests/data/mad_bench.json").read_text(encoding="utf8"))
    catalog = {m["name"]: m for m in json.loads((ROOT / "ardumorph/data/motors.json").read_text(encoding="utf8"))}
    base = load_spec(ROOT / "examples/quad10.toml")
    out = []
    for t in data["tables"]:
        m = catalog.get(t["motor"], {})
        if not all(k in m for k in ("resistance_ohm", "no_load_current_a")) or not t["blades"] or not t["cells"]:
            continue  # no cells: the tables at 400 V
        spec = replace(base, kv=m["kv"], resistance=m["resistance_ohm"], no_load_current=m["no_load_current_a"],
                       motor_mass=m.get("mass_kg", base.motor_mass), stator_diameter=m["stator_diameter_mm"] / 1000,
                       prop_diameter=t["prop_diameter_in"] * IN, prop_pitch=t["prop_pitch_in"] * IN, prop_blades=t["blades"],
                       cells=t["cells"], thrust_max=None, torque_scale=1.0)
        pr0 = physics.propulsion(spec)
        for throttle, volts, current, rpm, thrust_gf in t["rows"]:
            if throttle < 30 or thrust_gf <= 0 or current <= 0:
                continue
            pr = replace(pr0, volts=volts)
            w = float(pr.omega(throttle / 100))
            w_t = np.sqrt(thrust_gf * GF / pr.k_t)
            i_t = pr.no_load_current + pr.kv * pr.k_q * w_t * w_t
            duty_t = (w_t / pr.kv + pr.resistance * i_t) / pr.volts
            out.append((throttle, w * 60 / (2 * np.pi) / rpm, pr.k_t * w * w / (thrust_gf * GF), duty_t * i_t / current))
    return np.array(out)


def test_the_propulsion_model_agrees_with_the_mad_thrust_stand_tables():
    r = _ratios()
    assert len(r) > 3200  # 218 tables of 136 motors
    error = lambda x: np.abs(x - 1)
    assert np.median(error(r[:, 1])) < 0.05  # rotor speed: 4.1 %
    assert np.median(error(r[:, 2])) < 0.11  # thrust at the throttle: 9.5 %
    assert np.median(error(r[:, 3])) < 0.08  # battery current for a thrust (hover current): 6.4 %
    assert np.median(r[:, 3]) == pytest.approx(0.967, abs=0.02)  # the model current is about 3 % low
