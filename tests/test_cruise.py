"""Range and endurance against published flights, and the limits of the model."""

import math

import numpy as np
import pytest
from conftest import example

from ardumorph import cruise, physics
from ardumorph.spec import parse_spec

# kg, diagonal (m), pitch / diameter, Wh, cells, published hover time (min), [(m/s, published flight time in min)]. From the
# specification pages of DJI (2026-12-22); a distance at a speed is a time. Flights to an empty battery, no wind.
DJI = {
    "Mini 3 Pro": (0.249, 0.247, 0.50, 18.1, 2, 30, [(6.0, 34), (12.0, 25.0)]),
    "Mavic 2 Pro": (0.907, 0.354, 0.46, 59.3, 4, 29, [(6.94, 31), (13.9, 21.6)]),
    "Mavic 3": (0.895, 0.380, 0.56, 77.0, 4, 40, [(9.0, 46), (14.0, 35.7)]),
    "Mavic 3 Pro": (0.958, 0.380, 0.56, 77.0, 4, 37, [(9.0, 43), (14.0, 33.3)]),
    "Mavic 3E": (0.915, 0.380, 0.56, 77.0, 4, 38, [(9.0, 45)]),
    "Matrice 4E": (1.219, 0.4388, 0.50, 99.5, 4, 42, [(9.0, 49), (14.0, 41.7)]),
    "Inspire 3": (3.995, 0.695, 0.45, 197.6, 6, 25, [(10.0, 28)]),
}


def test_the_change_of_the_flight_time_with_speed_agrees_with_published_flights():
    """The ratio to the hover time: it does not depend on the motor, which DJI does not publish. The propeller diameter is 0.625 of the
    diagonal (Mavic 2, Mavic 3E, Matrice 4E). The electronics take 9 to 18 W."""
    errors = []
    for kg, diagonal, slope, wh, cells, hover, flights in DJI.values():
        d = 0.625 * diagonal
        omega = math.sqrt(kg * 9.81 / 4 / (physics.CT_COEF * slope * physics.RHO * d**4 / (2 * math.pi) ** 2))
        v = physics.analyze(parse_spec({
            "frame": {"class": 1, "type": 1, "size_m": diagonal}, "mass": {"min_kg": kg, "max_kg": kg},
            "battery": {"cells": cells, "capacity_mah": 1000 * wh / (3.7 * cells), "mass_kg": wh / 220},
            "motor": {"kv": 60 / (2 * math.pi) * 3 * omega / (4 * cells), "mass_kg": 0.05 * kg, "resistance_ohm": 0.0025 * cells**2 / kg + 0.02,
                      "no_load_current_a": 0.3, "stator_diameter_mm": 20 * kg**0.33},
            "prop": {"diameter_in": d / 0.0254, "pitch_in": slope * d / 0.0254, "mass_kg": 0.006 * kg}}))
        total, electronics = 60 * wh / hover, 6 + 6 * math.sqrt(kg)
        still = cruise._rotor_power(v, v.max, 0.0)
        for speed, minutes in flights:
            power = electronics + (total - electronics) * cruise._rotor_power(v, v.max, speed) / still
            errors.append(math.log(total / power * hover / minutes))
    assert np.sqrt(np.mean(np.square(errors))) < 0.12 and abs(np.mean(errors)) < 0.03  # eCalc gives 15 % as its accuracy


def test_a_small_wing_flies_as_long_as_the_published_one():
    """senseFly eBee: 0.69 kg, 0.96 m, 0.25 m^2, 3S 2150 mAh, 50 min. The motor and the drag are typical values."""
    v = physics.analyze(parse_spec({
        "name": "ebee", "mass": {"min_kg": 0.69, "max_kg": 0.69}, "battery": {"cells": 3, "mass_kg": 0.15, "capacity_mah": 2150},
        "motor": {"kv": 1400, "stator_diameter_mm": 22, "stator_height_mm": 8}, "prop": {"diameter_in": 9, "pitch_in": 6},
        "aero": {"cruise_ms": 12.5, "airspeed_min_ms": 10, "cd0": 0.02, "body_drag_area_m2": 0.004},
        "wings": [{"span_m": 0.96, "area_m2": 0.25, "incidence_deg": 2, "position_m": [0, 0, 0], "mass_kg": 0.15}],
        "surfaces": [{"type": "elevon", "wing": 0, "span_fraction": [0.3, 0.9], "chord_fraction": 0.2, "max_deg": 25, "tau_s": 0.04}]}))
    c = cruise.cruise(v, v.max)
    assert np.interp(12.5, c.speed, c.minutes) / physics.USABLE == pytest.approx(50, rel=0.15)
    assert c.speed[0] >= 10  # not slower than the lowest airspeed of the autopilot


@pytest.mark.parametrize("name", ["quad10", "hexa15", "x8_coax", "tricopter", "y6"])
def test_a_multirotor_starts_at_its_hover_time_and_flies_farther_than_it_hovers(name):
    v = physics.analyze(parse_spec(example(name)))
    for case in (v.min, v.max):
        c = cruise.cruise(v, case)
        assert c.speed[0] == 0 and c.minutes[0] == pytest.approx(physics.hover_minutes(v, case))
        assert 0 < c.endurance_index <= c.range_index and 1.0 < c.minutes.max() / c.minutes[0] < 1.35
    assert cruise.climb_rate(v, v.min) > cruise.climb_rate(v, v.max) > 0


def test_no_figure_without_the_data_for_it():
    for name in ("heli500", "plane"):  # no rotor model of a helicopter battery, and a plane without a motor
        v = physics.analyze(parse_spec(example(name)))
        assert cruise.cruise(v, v.max) is None and cruise.climb_rate(v, v.max) is None


def test_a_wing_does_not_climb_faster_than_it_flies_and_thin_air_gives_no_range():
    for name in ("tandem", "wing45"):  # more thrust than weight
        v = physics.analyze(parse_spec(example(name)))
        assert cruise.climb_rate(v, v.min) <= cruise.aero.max_level_speed(v)  # before: 23 m/s of climb at 14 m/s
    d = example("quadplane")
    high, sea = (physics.analyze(parse_spec(d | {"site": {"altitude_m": h}})) for h in (4000, 0))
    a, b = cruise.cruise(high, high.max), cruise.cruise(sea, sea.max)
    assert a.speed[0] == pytest.approx(b.speed[0] / math.sqrt(physics.at_site(high).spec.air), rel=0.01)  # the stall speed goes up
    assert a.km.max() == pytest.approx(b.km.max(), rel=0.15)  # a little more: the electronics run for less time per km. Before: 34 % more


def test_a_plane_with_motor_data_shows_its_range():
    from ardumorph.app import _figures

    d = example("plane")
    d |= {"motor": {"kv": 900, "stator_diameter_mm": 28, "stator_height_mm": 12}, "prop": {"diameter_in": 10, "pitch_in": 7}, "battery": {"cells": 4, "mass_kg": 0.4}}
    v = physics.analyze(parse_spec(d))
    assert cruise.cruise(v, v.max) is not None
    assert {"Range", "Longest flight", "Climb, full throttle"} <= {f["label"] for f in _figures(v)}


@pytest.mark.parametrize("name", ["tandem", "wing45", "quadplane", "tiltrotor"])
def test_a_wing_flies_longer_than_the_rotors_hover(name):
    v = physics.analyze(parse_spec(example(name)))
    c = cruise.cruise(v, v.max)
    assert c.minutes.max() > 1.5 * physics.hover_minutes(v, v.max) and c.speed[0] >= 1.2 * 0.99 * cruise.aero.stall_speed(v.spec, v.max.mass)
