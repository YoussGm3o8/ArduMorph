"""Values that are wrong but possible to type: the figures looked good before, and the vehicle was not safe."""

import copy
import json
import math
import re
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
    """97 % of the weight on the front pair of quad10: 10 N on motors of 10.2 N."""
    with pytest.raises(SpecError, match="mm forward.*move the battery or the payload"):
        vehicle("quad10", mass={"payload_position_m": [0.35, 0.0, 0.06]})


@pytest.mark.parametrize(("x", "word"), [(0.33, "forward"), (-0.33, "aft")])
def test_an_unbalanced_vehicle_has_a_warning(x, word):
    text = said(vehicle("quad10", battery={"position_m": [x, 0.0, 0.0]}), "Balance")
    assert len(text) == 1 and word in text[0]


def test_the_hover_demand_carries_the_weight_without_a_moment():
    v = vehicle("quad10", battery={"position_m": [0.15, 0.03, 0.0]})
    lift = v.prop.thrust(v.max.demand)
    b = physics.effectiveness(v.spec, v.prop, v.max.cg, v.derate, v.props)
    assert b[3] @ lift == pytest.approx(v.max.mass * physics.G, rel=1e-9) and abs(b[:3] @ lift).max() < 1e-9


@pytest.mark.parametrize("name", ALL)
def test_an_example_has_none_of_these_warnings(name):
    v = vehicle(name)
    assert not said(v, "Weak yaw control") and not said(v, "Balance") and not said(v, "Motor data") and not said(v, "Thrust data") and not said(v, "Stall in a turn")


def test_more_thrust_than_the_power_can_make():
    assert said(vehicle("quad10", prop={"thrust_max_n": 20.0}), "Thrust data")


@pytest.mark.parametrize("scale", [0.001, 0.05])
def test_a_resistance_that_no_motor_has(scale):
    assert said(vehicle("quad10", motor={"resistance_ohm": 0.117 * scale}, prop={"thrust_max_n": None}), "Motor data")


def test_an_off_centre_payload_takes_thrust_to_weight_and_control_room():
    """The figures used the mean demand: they were the same for each position of the payload."""
    middle, front = (vehicle("quad10", mass={"payload_position_m": [x, 0.0, 0.06]}) for x in (0.0, 0.15))
    largest = front.max.demand.max()
    assert largest > 1.2 * middle.max.demand.max()
    # the first motor at full thrust: the lift is the full thrust times the weight over its hover thrust
    assert front.max.twr == pytest.approx(front.prop.thrust(1.0) / front.prop.thrust(largest)) and front.max.twr < 0.85 * middle.max.twr
    assert front.max.sat[0] == pytest.approx(2 * min(front.max.demand.min(), 1 - largest))
    ends = [physics.pack_ends(v, v.max) for v in (middle, front)]
    assert ends[1].twr_full < 0.87 * ends[0].twr_full and ends[1].lean_empty < ends[0].lean_empty and ends[1].hover_duty_full > ends[0].hover_duty_full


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


def test_a_cg_outside_the_motors_is_refused():
    """quad5 with its CG 119 mm forward and its motors at 80 mm: the rear motors must push down. The largest demand is only 64 %."""
    with pytest.raises(SpecError, match="mm forward.*move the battery or the payload"):
        vehicle("quad5", mass={"max_kg": 1.6, "payload_position_m": [0.2, 0.0, 0.0]})


def test_the_distance_is_from_the_middle_of_the_motors_with_the_lua_mixer():
    """The throttle factors of the Lua mixer follow the CG: from them the distance was 4 mm."""
    v = vehicle("deadcat7", battery={"position_m": [0.10, 0.0, 0.0]})
    middle = sum(r.position[0] for r in v.spec.rotors) / 4
    text = said(v, "Balance")
    assert len(text) == 1 and abs(int(text[0].split(" mm")[0].split()[-1]) - 1000 * max(v.min.cg[0] - middle, v.max.cg[0] - middle)) < 15, text


def test_a_cg_off_in_two_directions_names_the_two():
    v = vehicle("quad10", battery={"position_m": [0.16, 0.15, 0.0]})
    where = physics._balance(v, v.min)[2]
    assert "mm forward and " in where and "mm to the right" in where


def test_the_motor_with_the_wrong_resistance_is_named():
    d = tomllib.loads((EXAMPLES / "quad10.toml").read_text(encoding="utf-8"))
    del d["prop"]["thrust_max_n"]
    d["motors"] = [{"position_m": [x, y, 0.0], "spin": s} for x, y, s in ((0.18, 0.18, "ccw"), (-0.18, -0.18, "ccw"), (0.18, -0.18, "cw"), (-0.18, 0.18, "cw"))]
    d["motors"][3]["resistance_ohm"] = 0.0002
    d["frame"].pop("size_m", None)
    text = said(analyze(parse_spec(d)), "Motor data")
    assert len(text) == 1 and "motor 4" in text[0] and "0.2 milliohm" in text[0]


def test_a_tailsitter_without_surfaces_has_the_stall_warning():
    assert said(vehicle("tandem", aero={"airspeed_min_ms": 5.0}), "Stall in a turn")


def test_the_calibration_lowers_a_payload_that_a_motor_cannot_carry():
    from ardumorph import calibrate

    d = tomllib.loads((EXAMPLES / "quad10.toml").read_text(encoding="utf-8"))
    d["mass"]["payload_position_m"], d["prop"]["thrust_max_n"] = [0.25, 0.0, 0.0], 9.0
    with pytest.raises(SpecError):
        analyze(parse_spec(d))
    calibrate._fit_payload(d)
    assert d["mass"]["min_kg"] <= d["mass"]["max_kg"] < 2.0
    analyze(parse_spec(d))


@pytest.mark.parametrize(("name", "section", "key", "factor"), [
    ("quad10", "mass", "body_size_m", 1000), ("quad10", "mass", "body_size_m", 100), ("quad10", "battery", "position_m", 1000),
    ("quad10", "battery", "size_m", 1000), ("heli500", "mass", "body_size_m", 1000), ("plane", "mass", "body_size_m", 1000)])
def test_a_length_that_is_not_in_metres_is_refused(name, section, key, factor):
    d = tomllib.loads((EXAMPLES / f"{name}.toml").read_text(encoding="utf-8"))
    with pytest.raises(SpecError, match=f"{section}.{key}.*metres"):
        vehicle(name, **{section: {key: [factor * x for x in d[section].get(key, [0.3, 0.1, 0.1])]}})


@pytest.mark.parametrize(("section", "key", "factor", "start"), [("battery", "size_m", 10, "Battery size"), ("battery", "size_m", 0.1, "Battery size"), ("mass", "body_size_m", 0.1, "Body size")])
def test_a_size_that_does_not_fit_the_weight_has_a_warning(section, key, factor, start):
    d = tomllib.loads((EXAMPLES / "quad10.toml").read_text(encoding="utf-8"))
    assert said(vehicle("quad10", **{section: {key: [factor * x for x in d[section][key]]}}), start)


@pytest.mark.parametrize(("key", "factor"), [("span_m", 1000), ("span_m", 100), ("area_m2", 100), ("area_m2", 10000)])
def test_a_wing_with_an_impossible_shape_has_a_warning(key, factor):
    d = tomllib.loads((EXAMPLES / "plane.toml").read_text(encoding="utf-8"))
    d["wings"][0][key] *= factor
    try:
        text = said(analyze(parse_spec(d)), "Wing shape")
    except SpecError as error:
        text = [str(error)] if key in str(error) or "metres" in str(error) else []
    assert text


def test_a_very_large_drag_has_a_warning():
    assert said(vehicle("plane", aero={"cd0": 0.3}), "Drag")


@pytest.mark.parametrize("name", ALL)
def test_an_example_has_plausible_sizes(name):
    assert not [w for w in warnings(vehicle(name)) if w.startswith(("Battery size", "Body size", "Wing shape", "Drag"))]


@pytest.mark.parametrize(("arm", "body"), [(0.3, None), (0.3, [0.1, 0.1, 0.6])])
def test_a_long_single_copter_is_not_a_wrong_length(arm, body):
    vehicle("single", vanes={"arm_m": arm}, mass={"body_size_m": body})


def test_a_measured_torque_does_not_make_the_measured_thrust_wrong():
    """quad5 with 23 % less thrust, in the gust plant: the calibration gave 12 N (0.6 of the model) and a low torque, and
    the check of the thrust refused its own result with "0.49 times the model value"."""
    assert vehicle("quad5", prop={"thrust_max_n": 12.02, "torque_scale": 0.55}).prop.thrust(1.0) > 0
    assert vehicle("quad5", prop={"thrust_max_n": 9.31, "torque_scale": 1.3}).prop.thrust(1.0) > 0  # more torque: less speed and thrust
    for torque in (0.55, 1.0):
        with pytest.raises(SpecError, match="times the model value"):
            vehicle("quad5", prop={"thrust_max_n": 1.6, "torque_scale": torque})


@pytest.mark.parametrize("name", ["single", "coax"])
@pytest.mark.parametrize("arm", [1.8, 180.0])
def test_a_vane_arm_that_is_too_long_is_refused(name, arm):
    """The arm sets the authority and the estimated size of the body: with 1.8 m for 0.18 m, the roll P was 3 times too high."""
    with pytest.raises(SpecError, match="vanes.arm_m has a value of"):
        vehicle(name, vanes={"arm_m": arm})


def test_a_wrong_size_does_not_hide_the_propellers_that_touch():
    v = vehicle("quad10", mass={"body_size_m": [0.016, 0.01, 0.005]}, prop={"diameter_in": 20.0, "pitch_in": 10.0})
    assert said(v, "Body size") and said(v, "The propellers of motors")


def _same_spin(axis, d, swap=()):
    """The parts of quad10 with the same spin at each end (axis pitch) or on each side (axis roll), and the motors d (m) off a square."""
    xy = [(0.202 + d / 2, 0.202 - d / 2), (-0.202 + d / 2, -0.202 - d / 2), (0.202 - d / 2, -0.202 - d / 2), (-0.202 - d / 2, 0.202 - d / 2)]
    quad = tomllib.loads((EXAMPLES / "quad10.toml").read_text(encoding="utf-8"))
    del quad["frame"]
    quad["motors"] = [{"position_m": [x, y, 0.0] if axis == "pitch" else [y, x, 0.0], "spin": "cw" if (i % 2 == 0) != (i in swap) else "ccw"}
                      for i, (x, y) in enumerate(xy)]
    return analyze(parse_spec(quad))


@pytest.mark.parametrize("axis", ["pitch", "roll"])
def test_a_layout_that_can_hardly_tell_yaw_from_pitch_is_refused_or_has_a_warning(axis):
    """A square quad with the same spin at each end is singular. A few cm off square had a tune, no reason, and 21 deg of pitch error at takeoff."""
    names = r"Swap the spin direction of motors (1 and 4|2 and 3)"
    for d in (0.0, 0.02, 0.05):
        with pytest.raises(SpecError, match=f"cannot control the yaw: yaw and {axis} need almost the same motor pattern.*{names}"):
            _same_spin(axis, d)
    text = said(_same_spin(axis, 0.10), "Weak yaw control")
    assert len(text) == 1 and re.search(names, text[0])
    assert not said(_same_spin(axis, 0.10, swap=(0, 3)), "Weak yaw control")


def test_motors_that_all_turn_the_same_way_have_the_correct_reason():
    """The yaw then has the pattern of the thrust. The message named the pitch and "one end or one side"."""
    with pytest.raises(SpecError, match="yaw and thrust need almost the same motor pattern, because most of the motors turn the same way.*Swap the spin direction of motors (1 and 2|3 and 4)"):
        _same_spin("pitch", 0.0, swap=(1, 3))


def test_the_elevons_of_a_tailsitter_count_as_independent_yaw():
    """The motors on each side turn the same way and 10 % of their yaw is independent, but the elevons in the propeller wash make most of the yaw."""
    d = tomllib.loads((EXAMPLES / "tailsitter.toml").read_text(encoding="utf-8"))
    del d["frame"]
    for m in d["motors"]:
        x, y, z = m["position_m"]
        m["spin"] = "ccw" if y > 0 else "cw"
        m["position_m"] = [x + 0.03 * (y > 0) * math.copysign(1, x), y + 0.03 * math.copysign(1, x) * math.copysign(1, y), z]
    v = analyze(parse_spec(d))
    motors = physics._motor_yaw(v.spec, physics.effectiveness(v.spec, v.prop, v.min.cg, v.derate, v.props))
    assert motors < physics.YAW_REFUSED and physics._yaw_part(v) > physics.YAW_WEAK and not said(v, "Weak yaw control")
    del d["surfaces"]
    with pytest.raises(SpecError, match="cannot control the yaw: yaw and roll"):
        analyze(parse_spec(d))


def test_a_size_that_ardumorph_estimates_has_no_warning():
    v = vehicle("quad5", mass={"body_size_m": None}, battery={"size_m": None})
    small = physics.replace(v.spec, body_size=v.spec.body_size / 4, battery_size=v.spec.battery_size / 4)
    assert {"mass.body_size_m", "battery.size_m"} <= set(small.estimated)
    assert not said(analyze(small), "Body size") and not said(analyze(small), "Battery size")


def test_the_size_text_does_not_blame_a_measured_inertia():
    text = said(vehicle("quad10", mass={"body_size_m": [0.016, 0.01, 0.005], "inertia_kgm2": [0.012, 0.012, 0.02]}), "Body size")
    assert len(text) == 1 and "inertia comes" not in text[0]


def test_a_payload_that_is_too_far_is_the_reason_that_the_calibration_gives():
    from ardumorph import calibrate

    d = tomllib.loads((EXAMPLES / "quad10.toml").read_text(encoding="utf-8"))
    d["mass"]["payload_position_m"], d["prop"]["thrust_max_n"] = [0.25, 0.0, 0.0], 9.0
    text = calibrate._fit_payload(d)
    assert "mm forward" in text and "measured thrust is too low" not in text


def test_less_payload_is_the_advice_only_when_it_helps():
    with pytest.raises(SpecError, match="the CG is") as error:
        vehicle("quad10", mass={"min_kg": 1.5, "max_kg": None}, battery={"position_m": [0.4, 0.0, 0.0]}, prop={"thrust_max_n": 7.0})
    assert "lower mass.max_kg" not in str(error.value)


def test_the_stall_advice_is_possible_with_a_slow_cruise():
    text = said(vehicle("tandem", aero={"cruise_ms": 11.0, "airspeed_min_ms": 8.0}), "Stall in a turn")
    assert "aero.cruise_ms" in text[0]
