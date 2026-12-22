import math
from types import SimpleNamespace

import numpy as np
import pytest

from ardumorph import aero, app, design
from ardumorph.physics import analyze, hover_minutes, pack_ends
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
