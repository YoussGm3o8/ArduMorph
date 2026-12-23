"""Values that are wrong but possible to type: the figures looked good before, and the vehicle was not safe."""

import copy
import json
import math
import subprocess
import sys
import tomllib
from importlib import resources
from pathlib import Path

import pytest

from ardumorph import aero, fixedwing, physics
from ardumorph.physics import analyze, warnings
from ardumorph.spec import SpecError, parse_spec

EXAMPLES = Path(__file__).parent.parent / "examples"
ALL = sorted(p.stem for p in EXAMPLES.glob("*.toml"))


def vehicle(name, **changes):
    """changes: section={key: value}; the value None removes the key."""
    d = copy.deepcopy(tomllib.loads((EXAMPLES / f"{name}.toml").read_text(encoding="utf-8")))
    for section, values in changes.items():
        for key, value in values.items():
            d[section].pop(key, None)
            if value is not None:
                d[section][key] = value
    return analyze(parse_spec(d))


def said(v, start):
    return [w for w in warnings(v) if w.startswith(start)]


def test_a_payload_far_from_the_middle_is_refused():
    """97 % of the weight on the front pair of quad10: 10 N on motors of 10.2 N. The thrust to weight ratio still says 2."""
    with pytest.raises(SpecError, match="mm forward.*move the battery or the payload"):
        vehicle("quad10", mass={"payload_position_m": [0.35, 0.0, 0.06]})


@pytest.mark.parametrize(("x", "word"), [(0.40, "forward"), (-0.40, "aft")])
def test_an_unbalanced_vehicle_has_a_warning(x, word):
    text = said(vehicle("quad10", battery={"position_m": [x, 0.0, 0.0]}), "Balance")
    assert len(text) == 1 and word in text[0]


def test_the_hover_demand_carries_the_weight_without_a_moment():
    v = vehicle("quad10", battery={"position_m": [0.15, 0.03, 0.0]})
    demand = physics.hover_demand(v, v.max)
    lift = v.prop.thrust(1.0) * demand
    b = physics.effectiveness(v.spec, v.prop, v.max.cg, v.derate, v.props)
    assert b[3] @ lift == pytest.approx(v.max.mass * physics.G, rel=1e-6) and abs(b[:3] @ lift).max() < 1e-6


@pytest.mark.parametrize("name", ALL)
def test_an_example_has_none_of_these_warnings(name):
    v = vehicle(name)
    assert not said(v, "Balance") and not said(v, "Motor data") and not said(v, "Thrust data") and not said(v, "Stall in a turn")


def test_more_thrust_than_the_power_can_make():
    assert said(vehicle("quad10", prop={"thrust_max_n": 20.0}), "Thrust data")


def test_a_resistance_that_no_motor_has():
    assert said(vehicle("quad10", motor={"resistance_ohm": 0.000117}, prop={"thrust_max_n": None}), "Motor data")


def test_each_motor_of_the_catalog_is_possible():
    motors = json.loads(resources.files("ardumorph").joinpath("data/motors.json").read_text(encoding="utf-8"))
    values = [physics.motor_constant(m["kv"] * math.pi / 30, m["resistance_ohm"], m["mass_kg"]) for m in motors if m.get("resistance_ohm") and m.get("mass_kg")]
    assert len(values) > 200 and physics.MOTOR_CONSTANT[0] < min(values) and max(values) < physics.MOTOR_CONSTANT[1]


def test_a_minimum_airspeed_below_the_stall_is_refused():
    with pytest.raises(SpecError, match="airspeed_min_ms.*stall"):
        warnings(vehicle("plane", aero={"airspeed_min_ms": 8.0}))


@pytest.mark.parametrize(("speed", "warned"), [(9.6, True), (11.0, True), (11.6, False)])
def test_a_stall_in_a_turn_has_a_warning(speed, warned):
    v = vehicle("plane", aero={"airspeed_min_ms": speed})
    assert (speed < aero.stall_speed(v.spec, v.max.mass) * math.sqrt(fixedwing.BANK_LOAD)) is warned
    assert bool(said(v, "Stall in a turn")) is warned


@pytest.mark.parametrize("args", [["predict", "examples/quad10.toml", "--iters", "-5"], ["--help"]])
def test_the_command_line_as_a_module(args):
    r = subprocess.run([sys.executable, "-m", "ardumorph", *args], capture_output=True, text=True, cwd=EXAMPLES.parent, timeout=60)
    assert "Traceback" not in r.stderr and "No module" not in r.stderr
    assert (r.returncode == 0) is (args == ["--help"])
