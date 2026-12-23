import json
import math
import re
import time
import tomllib
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from ardumorph import aero, app, cli, cruise, design, design_plane, fixedwing
from ardumorph.physics import analyze, warnings
from ardumorph.predict import predict
from ardumorph.spec import SpecError, load_spec, parse_spec

ROOT = Path(__file__).parent.parent
CASES = [{}, {"flight_min": 60, "payload_kg": 0.5}, {"range_km": 60, "payload_kg": 0.3, "chemistry": "liion"}, {"flight_min": 20, "speed_ms": 35, "stall_ms": 14},
         {"payload_kg": 3, "flight_min": 45, "stall_ms": 14}, {"goal": "time", "takeoff_kg": 3}, {"goal": "small", "payload_kg": 0.5, "climb_ms": 6},
         {"flight_min": 40, "altitude_m": 2500, "temperature_c": 25, "cells": 4}, {"flight_min": 40, "cruise_ms": 20, "payload_kg": 0.5}]


def plane(**asked):
    return design.design({"vehicle": "plane", **asked})


def _static_amps(v):
    p = v.prop
    return p.no_load_current + p.kv * p.k_q * aero.full_throttle_omega(p, p.pitch, 0.0)**2


@pytest.mark.parametrize("asked", CASES)
def test_each_option_meets_the_requirements_in_the_full_model(asked):
    r = plane(**asked)
    assert 1 <= len(r["options"]) <= design.OPTIONS
    for o in r["options"]:
        s = parse_spec(o["spec"])
        air = design._parse_site({"site": {k: asked[k] for k in ("altitude_m", "temperature_c")}}, True)["site_density"] if "altitude_m" in asked else 1.0
        v = analyze(replace(s, site_density=air))
        assert s.mass_max == pytest.approx(o["takeoff_kg"], abs=0.002) and s.mass_max - s.mass_min == pytest.approx(asked.get("payload_kg", 0), abs=1e-6)
        flight = cruise.cruise(v, v.max)
        # the figures are for the speed that the tune flies
        assert s.cruise == o["cruise_ms"] == asked.get("cruise_ms", o["cruise_ms"])
        for figure, curve in (("flight_min", flight.minutes), ("range_km", flight.km)):
            assert np.interp(s.cruise / math.sqrt(air), flight.speed, curve) / design_plane.FLIGHT_MARGIN == pytest.approx(o[figure], rel=0.002)
        if "cruise_ms" not in asked:
            best = flight.speed[flight.range_index] * math.sqrt(air)
            assert max(best, 1.4 * o["stall_ms"]) - 0.11 <= s.cruise <= max(best, 1.4 * o["stall_ms"], math.ceil(s.airspeed_min) + 0.6) + 0.11
        assert s.airspeed_max >= asked.get("speed_ms", 0) and o["speed_ms"] >= s.airspeed_max / 0.95
        load = s.cells * s.cell_v_max * _static_amps(v)
        assert load <= 1.01 * 0.5 * design._load_limit(s.motor_mass) * s.motor_mass  # a climb takes 20 to 30 s: more than a static test
        assert o["flight_min"] >= 0.975 * asked.get("flight_min", 0) and o["range_km"] >= 0.975 * asked.get("range_km", 0)
        assert aero.stall_speed(s, s.mass_max) == pytest.approx(o["stall_ms"]) and o["stall_ms"] <= asked.get("stall_ms", 12) * 1.005
        assert aero.max_level_speed(v) == pytest.approx(o["speed_ms"]) and o["speed_ms"] >= 0.975 * asked.get("speed_ms", 0)
        assert cruise.climb_rate(v, v.max) == pytest.approx(o["climb_ms"]) and o["climb_ms"] >= 0.975 * asked.get("climb_ms", 3)
        assert o["takeoff_kg"] <= asked.get("takeoff_kg", 99) and s.battery_chemistry == asked.get("chemistry", s.battery_chemistry) and s.cells == asked.get("cells", s.cells)
        assert sum(m["kg"] for m in o["masses"]) == pytest.approx(o["takeoff_kg"], abs=0.005) and all(m["kg"] > 0 for m in o["masses"])
        assert warnings(v) == []
        assert not [x for x in re.findall(r"\d+\.\d+", json.dumps(o["spec"])) if len(x) > 8]  # no 939.00001049 in a field of the app
        assert {f["label"] for f in app.check(o["spec"])["figures"]} >= {"Range", "Longest flight", "Climb, full throttle", "Stall speed", "Top speed"}


@pytest.mark.parametrize("asked", [CASES[0], CASES[4], CASES[5]])
def test_the_tuner_accepts_each_option(asked):
    for o in plane(**asked)["options"]:
        p = predict(parse_spec(o["spec"]), first_flight=True)
        assert all(pm.min() >= 45 and gm.min() >= 6 for pm, gm in p.checks.values()) and p.values["RLL_RATE_P"] > 0 and p.values["YAW2SRV_DAMP"] > 0
        assert p.values["AIRSPEED_MIN"] < p.values["AIRSPEED_CRUISE"] < p.values["AIRSPEED_MAX"]


def test_an_option_is_a_complete_conventional_plane():
    """Tail volumes and static margin near those of examples/plane.toml."""
    with open(ROOT / "examples" / "plane.toml", "rb") as f:
        example = tomllib.load(f)

    def shape(d):
        main, tail, fin = d["wings"]
        arm = main["position_m"][0] - tail["position_m"][0]
        s = parse_spec(d)
        margins = [design_plane.static_margin(s, payload) for payload in (0.0, s.mass_max - s.mass_min)]
        return tail["area_m2"] * arm * main["span_m"] / main["area_m2"]**2, fin["area_m2"] * arm / main["area_m2"] / main["span_m"], margins

    h0, v0, m0 = shape(example)
    assert 0.1 < min(m0) and max(m0) < 0.21  # the comment in the example: 11 to 20 %
    for asked in CASES[:6]:
        for o in plane(**asked)["options"]:
            h, v, m = shape(o["spec"])
            assert h == pytest.approx(h0, rel=0.1) and v == pytest.approx(v0, rel=0.1) and 0.09 < min(m) and max(m) < 0.25
            assert [x["type"] for x in o["spec"]["surfaces"]] == ["aileron", "elevator", "rudder"]
            assert {"motor", "prop", "battery", "esc", "aero"} <= o["spec"].keys()


def test_the_goal_orders_the_options():
    light, small = plane(payload_kg=0.5, flight_min=45), plane(payload_kg=0.5, flight_min=45, goal="small")
    masses, spans = [o["takeoff_kg"] for o in light["options"]], [o["span_m"] for o in small["options"]]
    assert masses == sorted(masses) and spans == sorted(spans)
    assert masses[0] <= small["options"][0]["takeoff_kg"] + 1e-6 and spans[0] <= light["options"][0]["span_m"] + 1e-6
    long = plane(goal="time", takeoff_kg=masses[0] + 0.001, payload_kg=0.5)["options"][0]
    assert long["takeoff_kg"] <= masses[0] + 0.001 and long["flight_min"] >= 0.99 * light["options"][0]["flight_min"]
    with pytest.raises(SpecError, match="limit"):
        plane(goal="time")


@pytest.mark.parametrize("asked", [{"flight_min": 180, "payload_kg": 1, "takeoff_kg": 2.5}, {"stall_ms": 8, "span_m": 1.0, "payload_kg": 0.5},
                                   {"speed_ms": 60, "flight_min": 60, "takeoff_kg": 3}, {"cells": 12, "takeoff_kg": 0.5}, {"cruise_ms": 11, "stall_ms": 14, "payload_kg": 2, "span_m": 1.6},
                                   {"cruise_ms": 40, "flight_min": 60, "takeoff_kg": 1.5}])
def test_each_change_that_the_tool_names_gives_a_design(asked):
    started = time.perf_counter()
    r = plane(**asked)
    print(f"{time.perf_counter() - started:.1f} s", r["blocked"])
    assert r["options"] == [] and r["blocked"]
    for b in r["blocked"]:
        assert b["asked"] == {"flight_min": 30.0, "stall_ms": 12.0, "climb_ms": 3.0, **asked}[b["key"]] != b["best"]
        assert plane(**{**asked, b["key"]: b["best"]})["options"], b


def test_the_largest_payload_keeps_the_cruise_speed_above_the_stall():
    """The payload raises the stall speed, so the cruise speed of the user can be too near to it."""
    q = design_plane._parse({"cruise_ms": 14, "payload_kg": 5, "stall_ms": 20})[0]
    empty = q | {"payload_kg": 0.0}
    rows = design_plane._search(empty, 1.0, design_plane._candidates(empty, 1.0))
    for payload in (0.5, 1.5):
        good = design_plane._with_payload(q, 1.0, rows, payload)
        stall = design_plane._reload(q | {"payload_kg": payload}, 1.0, rows)[0]["stall_ms"][good]
        assert (design_plane._lowest(stall) <= 14.0).all()


def test_the_assumed_values_are_named():
    text = " ".join(plane()["assumed"])
    for part in ("30 min", "12 m/s", "3 m/s", "5 W", "20 %", "estimates"):
        assert part in text
    assert "·" not in text
    assert "Flight time: at least" not in " ".join(plane(range_km=30)["assumed"])  # a range is enough
    assert "0.65 kg" in text and "0.65 kg" not in " ".join(plane(payload_kg=0.5)["assumed"])  # lighter than the planes of the weight estimate
    assert "7 kg" in " ".join(plane(payload_kg=5, stall_ms=16)["assumed"]) and "7 kg" not in text
    assert "sea level" in " ".join(plane(altitude_m=2000)["assumed"])  # the specification of a plane has no site


@pytest.mark.parametrize("asked", [{"hover_min": 10}, {"flight_min": -1}, {"goal": "cheap"}, {"chemistry": "coal"}, {"stall_ms": "x"}, {"cells": 99}])
def test_a_wrong_requirement_is_an_error(asked):
    with pytest.raises(SpecError):
        plane(**asked)


def test_the_vehicle_choice_is_checked_and_the_multirotor_is_the_default():
    with pytest.raises(SpecError, match="vehicle"):
        design.design({"vehicle": "boat"})
    asked = {"hover_min": 10, "cells": 4, "rotors": 4}
    assert design.design({"vehicle": "multirotor", **asked}) == design.design(asked)


def test_the_closed_form_agrees_with_the_full_model():
    rng, checked = np.random.default_rng(5), 0
    q = design_plane._parse({"takeoff_kg": 20, "stall_ms": 25, "payload_kg": 0.3})[0]
    q |= {"flight_min": 0.0, "climb_ms": 0.0}
    for air in (1.0, 0.8):
        rows = design_plane._search(q, air, design_plane._candidates(q, air))
        for n in rng.integers(len(rows["pair"]), size=40):
            row = {k: x[n:n + 1] for k, x in rows.items()}
            if (o := design_plane._option(q, air, {k: x[n].item() for k, x in rows.items()})) is None:
                continue
            checked += 1
            assert row["takeoff_kg"][0] == pytest.approx(o["takeoff_kg"], rel=0.002) and row["stall_ms"][0] == pytest.approx(o["stall_ms"], rel=0.005)
            assert row["flight_min"][0] == pytest.approx(o["flight_min"], rel=0.04) and row["range_km"][0] == pytest.approx(o["range_km"], rel=0.06)
            assert row["cruise_ms"][0] == pytest.approx(o["cruise_ms"], rel=0.08)
            assert row["climb_ms"][0] == pytest.approx(o["climb_ms"], rel=0.06)
            assert design_plane._has_speed(row, 0.97 * o["speed_ms"])[0] and not design_plane._has_speed(row, 1.03 * o["speed_ms"])[0]
    assert checked >= 20


# name: span (m), wing area (m2), published takeoff weight, battery (Ah, cells), motor and propeller (kg), published airframe weight or None. docs/method.md has the sources
FITTED = {"EasyStar II": (1.366, 0.28, 0.70, 1.3, 3, 0.055, None), "EasyGlider 4": (1.8, 0.40, 1.10, 2.2, 3, 0.075, None), "Radian XL": (2.6, 0.6105, 2.254, 3.2, 3, 0.17, None),
          "Apprentice": (1.5, 0.332, 1.39, 3.2, 3, 0.15, None), "Bixler 1.1": (1.4, 0.26, 0.65, 1.3, 3, 0.055, None), "Skywalker 1900": (1.9, 0.4628, 2.35, 0, 0, 0, 1.05)}


def test_the_airframe_mass_against_published_planes():
    errors = []
    for span, area, takeoff, ah, cells, drive, airframe in FITTED.values():
        real = airframe or takeoff - ah * cells / 33 - drive - design.electronics_mass(takeoff)
        errors.append(design_plane.airframe_mass(area, span**2 / area, takeoff) / real - 1)
    assert np.sqrt(np.mean(np.square(errors))) < 0.15 and max(map(abs, errors)) < 0.32
    for span, area, takeoff, real in ((1.96, 0.514, 6.1, 1.47), (2.24, 0.49, 4.6, 1.685)):  # Believer and EVE-2000: not in the fit
        assert design_plane.airframe_mass(area, span**2 / area, takeoff) == pytest.approx(real, rel=0.25)


# takeoff weight (kg), span, wing area, tail, cells, Ah, chemistry, stator (mm), KV, propeller (in), motors, published minutes and speed (m/s), model / published at the speed of the tune and at the published speed: docs/method.md
FLOWN = {"Believer": (6.1, 1.96, 0.514, True, 6, 42.0, "liion", 39, 15, 500, 12, 12, 2, 282, 18, 0.71, 0.80), "EVE-2000": (4.6, 2.24, 0.49, True, 6, 16.0, "lipo", 39, 15, 500, 13, 8, 2, 120, 16, 0.93, 1.00),
         "eBee Plus": (1.1, 1.10, 0.32, False, 3, 4.9, "lipo", 28, 14, 900, 9, 6, 1, 59, None, 1.48, None), "Penguin BE": (17.7, 3.3, 0.79, True, 12, 14.4, "lipo", 50, 30, 250, 18, 12, 1, 110, 22, 0.45, 0.59),
         "Ranger 2000": (1.9, 2.0, 0.36, True, 4, 5.0, "lipo", 28, 12, 1050, 8, 4, 1, 65, 15, 1.24, 0.90)}


@pytest.mark.parametrize("name", FLOWN)
def test_the_flight_time_against_published_planes(name, monkeypatch):
    """The drag of the search on planes that it was not fitted to. This test keeps the table of docs/method.md true. It is not a proof that the model is exact."""
    kg, span, area, tailed, cells, ah, chemistry, wide, high, kv, diameter, pitch, motors, published, speed, ratio, ratio_there = FLOWN[name]
    arm = design_plane.TAIL_ARM * span
    tail, fin = design_plane.TAIL_VOLUME * area**2 / span / arm, design_plane.FIN_VOLUME * area * span / arm
    wings = [(span, area, 0.0, 2.0)] + ([((design_plane.TAIL_ASPECT * tail)**0.5, tail, -arm, 0.0), ((design_plane.FIN_ASPECT * fin)**0.5, fin, -arm, 0.0)] if tailed else [])
    d = {"mass": {"min_kg": kg}, "aero": {"cruise_ms": 15.0, "cd0": design_plane.CD0, "body_drag_area_m2": design_plane.BODY_DRAG * kg**(2 / 3)},
         "wings": [{"span_m": b, "area_m2": s, "position_m": [x, 0.0, 0.0], "incidence_deg": i, "mass_kg": 0.05 * kg, "dihedral_deg": 90.0 * (n == 2)} for n, (b, s, x, i) in enumerate(wings)],
         "surfaces": [{"type": "aileron", "wing": 0}, {"type": "elevator", "wing": int(tailed)}],
         "battery": {"cells": cells, "capacity_mah": 1000 * ah, "chemistry": chemistry, "avionics_w": 10.0 if kg > 3 else 5.0},
         "motor": {"kv": kv, "stator_diameter_mm": wide, "stator_height_mm": high}, "prop": {"diameter_in": diameter, "pitch_in": pitch}}
    v, one = analyze(parse_spec(d)), aero._forward_motors
    monkeypatch.setattr(aero, "_forward_motors", lambda vehicle: one(vehicle) * motors)
    flight = cruise.cruise(v, v.max)
    ours = max(flight.speed[flight.range_index], design_plane._slowest(aero.stall_speed(v.spec, kg)))
    at = lambda x: float(np.interp(x, flight.speed, flight.minutes))
    print(f"{name}: {at(ours):.0f} min at {ours:.1f} m/s, {at(ours) / published:.2f}; at the published speed {at(speed) if speed else 0:.0f} min, {at(speed) / published if speed else 0:.2f}")
    assert at(ours) / published == pytest.approx(ratio, abs=0.02)
    assert speed is None or at(speed) / published == pytest.approx(ratio_there, abs=0.02)


def test_a_search_is_fast():
    """The brief: under 5 s. A shared CI machine is slower."""
    plane()
    started = time.perf_counter()
    plane(flight_min=50, payload_kg=0.7)
    assert time.perf_counter() - started < 15


def test_the_command_line_writes_a_plane(tmp_path, capsys):
    out = tmp_path / "plane.toml"
    cli.main(["design", "--plane", "--flight-min", "40", "--payload-kg", "0.3", "-o", str(out)])
    text = capsys.readouterr().out
    assert "option 1: wing" in text and "flight 4" in text and "·" not in text
    s = load_spec(out)
    assert not s.rotors and len(s.wings) == 3 and fixedwing._airspeed_bounds(analyze(s))[0] == s.airspeed_min
    for wrong in (["design", "--flight-min", "40"], ["design", "--plane", "--hover-min", "20"]):  # an option of the other vehicle
        with pytest.raises(SystemExit) as stop:
            cli.main(wrong)
        assert "unknown requirement" in str(stop.value)
    assert math.isfinite(s.cruise)
