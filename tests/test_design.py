import math
from types import SimpleNamespace

import numpy as np
import pytest

from ardumorph import aero, app, design, export
from ardumorph.physics import SPIN_MAX, analyze, at_site, hover_minutes, pack_ends, warnings
from ardumorph.spec import SpecError, parse_spec


def test_the_options_meet_the_requirements_in_the_full_model():
    asked = {"hover_min": 20, "payload_kg": 0.5, "speed_ms": 15, "rotors": 4}
    r = design.design(asked)
    assert len(r["options"]) == design.OPTIONS
    masses = [o["takeoff_kg"] for o in r["options"]]
    assert masses == sorted(masses)  # the default goal is the lightest vehicle
    for o in r["options"]:
        s = parse_spec(o["spec"])
        v = analyze(s)
        assert s.mass_max - s.mass_min == pytest.approx(0.5, abs=1e-6)
        assert hover_minutes(v, v.max) >= 20 * design.HOVER_MARGIN * 0.975
        assert pack_ends(v, v.max).twr_full >= 2 * 0.975
        assert o["speed_ms"] >= 14.7 and o["lean_deg"] <= design.LEAN_MAX
        assert app.check(o["spec"])["figures"]  # the app can load it


def test_a_motor_near_each_answer_is_sold():
    for asked in ({"hover_min": 20, "payload_kg": 0.5}, {"twr": 5, "hover_min": 5, "prop_in": 5.1, "cells": 6}):
        for o in design.design(asked)["options"]:
            m, cells = o["spec"]["motor"], o["spec"]["battery"]["cells"]
            assert [c["name"] for c in app.motors() if abs(c["kv"] / m["kv"] - 1) <= 0.21 and abs(c.get("mass_kg", 0) / m["mass_kg"] - 1) <= 0.3
                    and abs(c["stator_diameter_mm"] / m["stator_diameter_mm"] - 1) <= 0.2 and c.get("cells_max", 6) >= cells], (asked, m)


def test_each_requirement_is_optional_and_a_limit_is_kept():
    assert design.design({"payload_kg": 1.0, "cells": 6})["options"]
    r = design.design({"hover_min": 15, "size_m": 0.35, "cells": 4, "rotors": 4})
    for o in r["options"]:
        assert o["size_m"] <= 0.35 and o["spec"]["battery"]["cells"] == 4 and o["rotors"] == 4


def test_the_longest_flight_needs_a_limit_and_uses_it():
    with pytest.raises(SpecError, match="limit"):
        design.design({"goal": "time"})
    light = design.design({"hover_min": 10, "takeoff_kg": 2.0, "cells": 6})["options"][0]
    long = design.design({"goal": "time", "takeoff_kg": 2.0, "cells": 6})["options"][0]
    assert long["takeoff_kg"] <= 2.0 and long["hover_min"] > 2 * light["hover_min"]


def test_an_impossible_set_tells_which_requirement_to_change():
    r = design.design({"hover_min": 30, "payload_kg": 1.0, "takeoff_kg": 2.0})
    assert r["options"] == []
    keys = {b["key"]: b["best"] for b in r["blocked"]}
    assert keys["hover_min"] < 30 and keys["takeoff_kg"] > 2.0
    # the value that it gives does work
    assert design.design({"hover_min": 30, "payload_kg": 1.0, "takeoff_kg": 1.05 * keys["takeoff_kg"]})["options"]


def test_a_separate_avionics_battery_adds_mass_and_not_current():
    asked = {"hover_min": 20, "payload_kg": 0.3, "avionics_w": 40, "cells": 6, "rotors": 4}
    one, two = design.design(asked)["options"][0], design.design({**asked, "avionics_separate": True})["options"][0]
    assert one["spec"]["battery"]["avionics_w"] == 40 and "avionics_wh" not in one["spec"]["battery"]
    pack = two["spec"]["battery"]
    assert pack["avionics_wh"] * 0.8 / 40 * 60 >= 20
    s = parse_spec(two["spec"])
    assert s.avionics_energy == pytest.approx(pack["avionics_wh"])
    listed = sum(m["kg"] for m in two["masses"])
    assert listed == pytest.approx(two["takeoff_kg"], abs=0.005) and any(m["part"] == "Avionics battery" for m in two["masses"])


def test_the_weight_estimate_against_a_published_kit():
    """Holybro X650: 2.0 kg without battery with 4 T-Motor MN4014 (about 0.16 kg) and 15 inch propellers, 6.3 kg takeoff limit."""
    rest = design.frame_mass(0.65, 4, 6.3) + design.electronics_mass(6.3)
    assert rest == pytest.approx(2.0 - 4 * (0.16 + 0.03), rel=0.15)


@pytest.mark.parametrize("asked", [{"hover_min": -1}, {"rotors": 5}, {"payload": 1}, {"goal": "cheap"}, {"chemistry": "coal"}, {"hover_min": "x"}, {"cells": 99}])
def test_a_wrong_requirement_is_an_error(asked):
    with pytest.raises(SpecError):
        design.design(asked)


def test_the_array_drag_is_that_of_the_simulator():
    spec = SimpleNamespace(prop_diameter=0.254, air=0.9, prop_pitch=0.114, prop_blades=2)
    prop = SimpleNamespace(k_t=1.2e-5, k_q=1.8e-7, pitch=0.114)
    for thrust, v, lean in ((3.0, 12.0, 0.3), (8.0, 25.0, 0.9)):
        a = design._rotor_drag(0.254, 0.9, 0.114, 2, 1.2e-5, 1.8e-7, np.array([thrust]), v, np.array([lean]))
        assert float(a[0]) == pytest.approx(aero.rotor_drag(spec, prop, thrust, v, lean), rel=1e-9)


def test_the_avionics_battery_must_last_the_flight():
    from ardumorph.physics import warnings

    d = design.design({"hover_min": 15, "avionics_w": 20, "avionics_separate": True, "cells": 4, "rotors": 4})["options"][0]["spec"]
    say = lambda x: [w for w in warnings(analyze(parse_spec(x))) if "avionics battery" in w]
    assert say(d) == []
    d["battery"]["avionics_wh"] = 1.0
    assert "2 min" in say(d)[0]
    assert math.isfinite(parse_spec(d).avionics_energy)


def full(option):
    """The option in the full model, in the air of its site: (vehicle, PackEnd at maximum mass)."""
    v = at_site(analyze(parse_spec(option["spec"])))
    return v, pack_ends(v, v.max)


@pytest.mark.parametrize("asked", [{"twr": 1.5, "hover_min": 30}, {"hover_min": 20, "payload_kg": 0.5}, {"goal": "time", "takeoff_kg": 2.0, "chemistry": "liion"},
                                   {"hover_min": 12, "avionics_w": 300, "payload_kg": 1.0}, {"hover_min": 15, "altitude_m": 2500, "temperature_c": 30},
                                   {"twr": 8, "hover_min": 2},
                                   {"hover_min": 8, "payload_kg": 10, "prop_in": 20}, {"hover_min": 20, "payload_kg": 1, "chemistry": "liion"}])
def test_each_option_flies_to_the_end_of_the_pack(asked):
    """Before, the first option for 30 min at a thrust to weight of 1.5 had 0.78 at the empty pack: it could not hover there, and its own report said so."""
    options = design.design(asked)["options"]
    assert options
    for o in options:
        v, ends = full(o)
        s, mah = v.spec, o["spec"]["battery"]["capacity_mah"]
        assert ends.lean_empty >= 30.0 and o["spec"]["prop"]["diameter_in"] <= asked.get("prop_in", 60)
        assert not [w for w in warnings(v) if "battery" in w or "ESC" in w]
        assert hover_minutes(v, v.max) / design.HOVER_MARGIN == pytest.approx(o["hover_min"]) and o["hover_min"] >= 0.975 * asked.get("hover_min", 0)
        assert ends.full_current <= 1.03 * design.PACKS[s.battery_chemistry] * mah / 1000 and ends.full_current <= 1.03 * design.AMPS_PER_CELL * s.cells
        power = SPIN_MAX * s.cells * s.cell_v_max * ends.motor_current_max
        assert power <= 1.03 * s.motor_mass * design._load_limit(s.motor_mass)  # the motor does not overheat
        assert s.esc_current >= 1.1 * ends.motor_current_max or s.esc_current == math.ceil(1.1 * ends.motor_current_max)
        assert o["spec"]["battery"]["c_rating"] * mah / 1000 >= ends.full_current
        assert s.battery_chemistry == asked.get("chemistry", s.battery_chemistry)
        frame = next(m["kg"] for m in o["masses"] if m["part"] == "Frame")
        assert frame >= 0.119 * o["takeoff_kg"] and frame >= 0.99 * design.frame_mass(o["size_m"], o["rotors"], 0.0)


@pytest.mark.parametrize("asked", [{"speed_ms": 40, "hover_min": 25}, {"goal": "time", "takeoff_kg": 7, "speed_ms": 38}])
def test_a_fast_design_is_found_among_all_the_combinations(asked):
    """Before, the search looked at the speed of the 40000 lightest (or longest-flying) combinations only, and said that there is no design."""
    options = design.design(asked)["options"]
    assert options
    for o in options:
        v, _ = full(o)
        assert export.level_speed(v, v.max, min(design.LEAN_MAX, export.lean_limit(v.max))) == pytest.approx(o["speed_ms"])
        assert o["speed_ms"] >= 0.975 * asked["speed_ms"] and o["takeoff_kg"] <= asked.get("takeoff_kg", 1e3)


@pytest.mark.parametrize("asked", [{"hover_min": 10, "payload_kg": 2, "takeoff_kg": 5.5, "avionics_w": 100}, {"goal": "time", "takeoff_kg": 2, "avionics_w": 40},
                                   {"hover_min": 20, "payload_kg": 0.3, "avionics_w": 40}])
def test_the_separate_avionics_battery_fits_the_flight_and_the_weight_limit(asked):
    """Before, the size of this battery came from a guess of the flight time: the takeoff weight went above the limit, or the battery was empty first."""
    options = design.design({**asked, "avionics_separate": True})["options"]
    assert options
    for o in options:
        v, _ = full(o)
        assert o["takeoff_kg"] <= asked.get("takeoff_kg", 1e3)
        assert not [w for w in warnings(v) if "avionics battery" in w]
        own, flight = 60 * 0.8 * v.spec.avionics_energy / v.spec.avionics_power, hover_minutes(v, v.min)
        assert flight <= own <= 1.12 * flight  # not much too large: it is dead weight
        assert sum(m["kg"] for m in o["masses"]) == pytest.approx(o["takeoff_kg"], abs=0.005)


@pytest.mark.parametrize("asked, names", [
    ({"hover_min": 30, "payload_kg": 1.0, "takeoff_kg": 2.0}, {"hover_min", "takeoff_kg", "payload_kg"}),
    ({"payload_kg": 3, "cells": 3, "hover_min": 20, "rotors": 4}, {"payload_kg", "cells"}),
    ({"speed_ms": 55, "hover_min": 40}, {"speed_ms"}),
    ({"hover_min": 25, "chemistry": "liion", "speed_ms": 38, "takeoff_kg": 3}, {"speed_ms"}),
])
def test_each_change_that_the_tool_names_gives_a_design(asked, names):
    """The value as it is written works. Before, about half of the values were rounded to the wrong side, a thrust to weight of 0.59 was
    an error, and the payload, the cells, the rotors and the battery type were never named."""
    r = design.design(asked)
    assert r["options"] == [] and names <= {b["key"] for b in r["blocked"]}
    for b in r["blocked"]:
        assert b["asked"] == {"twr": 2.0, "hover_min": 10.0, **asked}[b["key"]] != b["best"]
        assert design.design({**asked, b["key"]: b["best"]})["options"], b


def test_the_closed_form_agrees_with_the_full_model():
    """Hover time, thrust to weight at both ends of the pack and top speed of random combinations."""
    rng, (grid, sizes) = np.random.default_rng(3), design._grid()
    checked = 0
    q = design._parse({"avionics_w": 20, "takeoff_kg": 100})[0]
    q["hover_min"] = q["twr"] = 0.0
    for _ in range(1500):
        rotors, cells = int(rng.choice([4, 6, 8])), int(rng.choice([3, 4, 6, 12]))
        i, j = rng.integers(len(grid["kv"])), rng.integers(len(sizes))
        pair, pack = {k: x[i:i + 1] for k, x in grid.items()}, {k: x[j:j + 1] for k, x in design._packs().items()}
        f = design._evaluate(q, rotors, cells, 1.0, pair, pack)
        if not f["ok"][0] or grid["rated_cells"][i] < cells or (o := design._option(q, 1.0, rotors, cells, int(i), int(j))) is None:
            continue
        _, ends = full(o)
        checked += 1
        assert f["hover_min"][0] == pytest.approx(o["hover_min"], rel=0.03)
        assert f["twr"][0] == pytest.approx(o["twr"], rel=0.02) and f["twr_empty"][0] == pytest.approx(ends.twr_empty, rel=0.02)
        assert design._has_speed(rotors, 1.0, pair, f, 0.96 * o["speed_ms"])[0] and not design._has_speed(rotors, 1.0, pair, f, 1.04 * o["speed_ms"])[0]
    assert checked >= 10


@pytest.mark.parametrize("asked", [{"cells": 12, "prop_in": 5}, {"cells": 14, "prop_in": 10}, {"prop_in": 1.5}, {"cells": 6, "size_m": 0.1}])
def test_limits_that_no_propeller_meets_give_an_answer(asked):
    """Before, no motor and propeller was left after the size limit, and the search stopped with an IndexError."""
    r = design.design(asked)
    assert r["options"] or r["blocked"]
