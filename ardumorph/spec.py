"""Airframe specification: TOML file to validated dataclasses.

Frame: body FRD (x forward, y right, z down), metres, origin at the frame centre.
"""

import json
import math
import re
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


class SpecError(ValueError):
    pass


class TuneError(RuntimeError):
    """No gain set meets the margin limits."""


# ArduPilot AP_MotorsMatrix tables: (FRAME_CLASS, FRAME_TYPE) -> [(angle deg clockwise from the front, yaw factor: 1 = CCW)] in motor order
STANDARD_FRAMES = {
    (1, 0): [(90, 1), (-90, 1), (0, -1), (180, -1)],  # quad plus
    (1, 1): [(45, 1), (-135, 1), (-45, -1), (135, -1)],  # quad X
    (1, 12): [(135, -1), (45, 1), (-135, 1), (-45, -1)],  # quad X, Betaflight motor order
    (2, 0): [(0, -1), (180, 1), (-120, -1), (60, 1), (-60, 1), (120, -1)],  # hexa plus
    (2, 1): [(90, -1), (-90, 1), (-30, -1), (150, 1), (30, 1), (-150, -1)],  # hexa X
    (3, 0): [(0, -1), (180, -1), (45, 1), (135, 1), (-45, 1), (-135, 1), (-90, -1), (90, -1)],  # octa plus
    (3, 1): [(22.5, -1), (-157.5, -1), (67.5, 1), (157.5, 1), (-22.5, 1), (-112.5, 1), (-67.5, -1), (112.5, -1)],  # octa X
    (4, 1): [(45, 1), (-45, -1), (-135, 1), (135, -1), (-45, 1), (45, -1), (135, 1), (-135, -1)],  # octa-quad X: motors 5 to 8 are below 1 to 4
}


@dataclass
class Rotor:
    position: np.ndarray  # m
    spin: int  # +1 = CCW seen from above, -1 = CW (ArduPilot yaw factor sign)
    axis: np.ndarray  # unit thrust direction, default up = [0, 0, -1]


@dataclass
class Wing:
    """A fixed wing without control surfaces. The motors control the attitude in all flight phases."""

    span: float  # m
    area: float  # m^2
    incidence: float  # rad, chord angle from the rotor plane: 90 deg = tailsitter, 45 deg = the vehicle cruises tilted 45 deg forward
    position: np.ndarray  # m, quarter-chord point at mid span
    mass: float  # kg


def wing_axes(wing: Wing):
    """Unit vectors: chord (to the leading edge) and normal (to the upper side)."""
    c, s = np.cos(wing.incidence), np.sin(wing.incidence)
    return np.array([c, 0.0, -s]), np.array([-s, 0.0, -c])


@dataclass
class Spec:
    name: str
    rotors: list[Rotor]
    # propeller
    prop_diameter: float  # m
    prop_pitch: float  # m
    prop_blades: int
    prop_mass: float  # kg
    thrust_max: float | None  # N, measured static thrust of one rotor at full battery
    # motor
    kv: float  # rpm/V
    resistance: float  # ohm
    no_load_current: float  # A
    motor_mass: float  # kg
    stator_diameter: float  # m
    tau_motor: float | None  # s, measured thrust time constant in hover at mass_min
    esc_telemetry: bool
    # battery
    cells: int
    cell_v_max: float
    cell_v_min: float
    battery_mass: float
    battery_position: np.ndarray
    battery_size: np.ndarray
    # masses
    mass_min: float  # kg, takeoff mass without payload
    mass_max: float  # kg, takeoff mass with full payload
    arm_mass: float  # kg, one arm
    body_size: np.ndarray  # m, box that holds the remaining mass
    payload_position: np.ndarray
    payload_size: np.ndarray
    # standard ArduPilot frame; None selects the scripting mixer
    frame_class: int | None = None
    frame_type: int | None = None
    inertia: np.ndarray | None = None  # kg m^2, measured Ixx, Iyy, Izz about the CG at mass_min
    wings: list[Wing] = field(default_factory=list)  # one or more wings select ArduPlane (QuadPlane tailsitter) as firmware
    cruise: float | None = None  # m/s, highest airspeed of the gain schedule; a vehicle with wings only
    cd0: float = 0.03  # profile drag coefficient of each wing
    body_drag_area: float = 0.02  # m^2, drag area (Cd * A) of all parts but the wings
    estimated: tuple = ()  # names of the fields that the specification does not have: complete() made an estimate

    @property
    def incidence(self) -> float:
        """Incidence of the reference wing, the first wing: it sets the fixed-wing frame of the firmware and the airspeed sensor axis."""
        return self.wings[0].incidence


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _num(table, key, where, default=None, integer=False):
    """A finite number field. default None makes the field required; integer rejects 3.9."""
    value = table.get(key, default) if default is not None else _get(table, key, where)
    if not _is_number(value) or (integer and value != int(value)):
        raise SpecError(f"{where}.{key} must be {'an integer' if integer else 'a number'}, got {value!r}")
    return int(value) if integer else float(value)


def _optional(table, key, where):
    return _positive(_num(table, key, where), f"{where}.{key}") if key in table else None


def _vec(table, key, where):
    value = _get(table, key, where)
    if not (isinstance(value, list) and len(value) == 3 and all(_is_number(x) for x in value)):
        raise SpecError(f"{where}.{key} must be a list of 3 numbers")
    return np.array(value, dtype=float)


def _get(table, key, where):
    if key not in table:
        raise SpecError(f"missing field {where}.{key}")
    return table[key]


def _positive(value, name):
    if not value > 0:
        raise SpecError(f"{name} must be > 0, got {value}")
    return float(value)


def load_spec(path) -> Spec:
    path = Path(path)
    with open(path, "rb") as f:
        return parse_spec(tomllib.load(f), path.stem)


# every key the spec can have; an unknown key is an error, so a typing mistake does not pass
KEYS = {
    "spec": {"name", "frame", "mass", "battery", "motor", "prop", "esc", "motors", "wing", "wings", "aero"},
    "wing": {"span_m", "area_m2", "incidence_deg", "position_m", "mass_kg", "cruise_ms", "cd0", "body_drag_area_m2"},  # one wing: wings + aero in one table
    "wings": {"span_m", "area_m2", "incidence_deg", "position_m", "mass_kg"},
    "aero": {"cruise_ms", "cd0", "body_drag_area_m2"},
    "frame": {"class", "type", "size_m"},
    "mass": {"min_kg", "max_kg", "arm_kg", "body_size_m", "payload_position_m", "payload_size_m", "inertia_kgm2"},
    "battery": {"cells", "cell_v_max", "cell_v_min", "mass_kg", "position_m", "size_m"},
    "motor": {"kv", "resistance_ohm", "no_load_current_a", "mass_kg", "stator_diameter_mm", "stator_height_mm", "tau_s"},
    "prop": {"diameter_in", "pitch_in", "blades", "mass_kg", "thrust_max_n"},
    "esc": {"telemetry"},
    "motors": {"position_m", "spin", "axis"},
}


def _check_keys(table, where):
    if not isinstance(table, dict):
        raise SpecError(f"{where} must be a table")
    unknown = set(table) - KEYS[where.split("[")[0]]
    if unknown:
        raise SpecError(f"unknown field in {where}: {', '.join(sorted(unknown))}")


def _frame_motors(frame: dict, prop_diameter: float) -> list:
    """The [[motors]] of a standard frame. frame.size_m: distance between opposite motors."""
    key = (frame.get("class"), frame.get("type"))
    if key not in STANDARD_FRAMES:
        raise SpecError(f"frame class/type {key} is not supported; remove [frame] to use the scripting mixer")
    radius = _positive(_num(frame, "size_m", "frame"), "frame.size_m") / 2
    motors = []
    for i, (angle, yaw) in enumerate(STANDARD_FRAMES[key]):
        a = math.radians(angle)
        z = 0.25 * prop_diameter + 0.03 if key[0] == 4 and i >= 4 else 0.0
        motors.append({"position_m": [radius * math.cos(a), radius * math.sin(a), z], "spin": "ccw" if yaw > 0 else "cw"})
    return motors


def complete(d: dict) -> tuple[dict, list]:
    """A copy of the specification with a value for each optional field, and the names of the fields that are an estimate.

    Motor resistance and no-load current: a fit to 86 motors of docs/results.md section 7 (standard deviation 22 % and 25 %).
    Motor mass: a fit to catalogue values (11 %). The other estimates are typical proportions of a multirotor.
    """
    d = {k: dict(v) if isinstance(v, dict) else v for k, v in d.items()}
    prop, motor, batt, mass = (_get(d, k, "spec") for k in ("prop", "motor", "battery", "mass"))
    estimated = []

    def estimate(section, key, value):
        if key not in d[section]:
            d[section][key] = value
            estimated.append(f"{section}.{key}")

    def box(kg, density, shape):
        scale = (kg / density / math.prod(shape)) ** (1 / 3)
        return [scale * x for x in shape]

    diameter = _positive(_num(prop, "diameter_in", "prop"), "prop.diameter_in")
    low = _positive(_num(mass, "min_kg", "mass"), "mass.min_kg")
    mass.setdefault("max_kg", low)
    prop.setdefault("blades", 2)
    if "size_m" in d.get("frame", {}):
        if "motors" in d:
            raise SpecError("give frame.size_m or [[motors]], not the two")
        d["motors"] = _frame_motors(d["frame"], diameter * 0.0254)
    motors = _get(d, "motors", "spec")
    if not isinstance(motors, list):
        raise SpecError("motors must be a list of [[motors]] tables")
    if len(motors) < 3:
        raise SpecError("a multirotor needs at least 3 motors")
    for i, m in enumerate(motors):
        _check_keys(m, f"motors[{i}]")
    arm = sum(math.hypot(*_vec(m, "position_m", f"motors[{i}]")[:2]) for i, m in enumerate(motors)) / len(motors)
    if not arm > 0:
        raise SpecError("motors cannot all be at the centre")

    estimate("prop", "mass_kg", 0.012 * (diameter / 10) ** 2.3 * _num(prop, "blades", "prop") / 2)
    if any(k not in motor for k in ("mass_kg", "resistance_ohm", "no_load_current_a")) or "stator_height_mm" in motor:
        # the stator size, not the number in the motor name: names do not agree (a MAD 1005 has a 100 x 5 mm stator)
        wide = _positive(_num(motor, "stator_diameter_mm", "motor"), "motor.stator_diameter_mm")
        high = _positive(_num(motor, "stator_height_mm", "motor"), "motor.stator_height_mm")
        kv = _positive(_num(motor, "kv", "motor"), "motor.kv")
        shape = lambda a, b: (wide / 25) ** a * (high / 10) ** b
        estimate("motor", "mass_kg", 0.058 * shape(1.49, 0.89))
        estimate("motor", "resistance_ohm", 1116 * shape(-3.85, -1.09) / (kv * 2 * math.pi / 60) ** 2)
        estimate("motor", "no_load_current_a", 0.65 * shape(2.85, 0.68) * (kv / 1000) ** 1.37)
    estimate("mass", "arm_kg", 0.1 * low / len(motors))
    wing_mass = _positive(_num(d["wing"], "mass_kg", "wing"), "wing.mass_kg") if "wing" in d and "mass_kg" in d["wing"] else 0.0
    wings = d.get("wings") if isinstance(d.get("wings"), list) else []
    wing_mass += sum(_positive(_num(w, "mass_kg", f"wings[{i}]"), f"wings[{i}].mass_kg") for i, w in enumerate(wings) if isinstance(w, dict) and "mass_kg" in w)
    parts = len(motors) * sum(_num(*x) for x in ((prop, "mass_kg", "prop"), (motor, "mass_kg", "motor"), (mass, "arm_kg", "mass"))) + wing_mass
    free = low - parts
    estimate("battery", "mass_kg", min(0.3 * low, 0.6 * free) if free > 0 else 0.01 * low)
    estimate("battery", "position_m", [0.0, 0.0, -0.16 * arm])
    estimate("battery", "size_m", box(_positive(_num(batt, "mass_kg", "battery"), "battery.mass_kg"), 2000, (3, 1.2, 1)))
    estimate("mass", "body_size_m", [0.65 * arm, 0.4 * arm, 0.2 * arm])
    payload = max(_num(mass, "max_kg", "mass") - low, 0.0)
    for key, value in (("payload_position_m", [0.0, 0.0, 0.3 * arm]), ("payload_size_m", box(payload, 500, (1, 1, 1)))):
        if payload > 0:
            estimate("mass", key, value)
        else:
            mass.setdefault(key, value)
    return d, estimated


def to_toml(d: dict) -> str:
    """The text of a specification file."""
    def value(x):
        if isinstance(x, bool):
            return str(x).lower()
        return "[" + ", ".join(value(y) for y in x) + "]" if isinstance(x, list) else json.dumps(x) if isinstance(x, str) else repr(x)

    array = lambda x: isinstance(x, list) and x and all(isinstance(t, dict) for t in x)  # [[motors]], [[wings]]
    lines = [f"{k} = {value(x)}" for k, x in d.items() if not isinstance(x, dict) and not array(x)]
    tables = [(f"[{k}]", x) for k, x in d.items() if isinstance(x, dict)] + [(f"[[{k}]]", t) for k, x in d.items() if array(x) for t in x]
    for head, table in tables:
        lines += ["", head] + [f"{k} = {value(x)}" for k, x in table.items()]
    return "\n".join(lines) + "\n"


def _wings(d):
    """The wings and the vehicle-wide aero fields: from one [wing] table, or from [[wings]] and [aero]."""
    if "wing" in d and ("wings" in d or "aero" in d):
        raise SpecError("give one wing as [wing], or the wings as [[wings]] with [aero]; not both")
    if "wing" in d:
        tables, where, a, a_where = [d["wing"]], ["wing"], d["wing"], "wing"
    elif "wings" in d:
        tables, a, a_where = d["wings"], _get(d, "aero", "spec"), "aero"
        if not (isinstance(tables, list) and tables):
            raise SpecError("wings must be a list of [[wings]] tables")
        where = [f"wings[{i}]" for i in range(len(tables))]
        for t, w in zip(tables, where):
            _check_keys(t, w)
    elif "aero" in d:
        raise SpecError("[aero] needs [[wings]]")
    else:
        return [], {}
    wings = []
    for t, w in zip(tables, where):
        wing = Wing(
            span=_positive(_num(t, "span_m", w), f"{w}.span_m"),
            area=_positive(_num(t, "area_m2", w), f"{w}.area_m2"),
            incidence=math.radians(_num(t, "incidence_deg", w)),
            position=_vec(t, "position_m", w),
            mass=_positive(_num(t, "mass_kg", w), f"{w}.mass_kg"),
        )
        if not math.radians(20) <= wing.incidence <= math.radians(90):
            raise SpecError(f"{w}.incidence_deg must be from 20 to 90")
        wings.append(wing)
    aero = {"cruise": _positive(_num(a, "cruise_ms", a_where), f"{a_where}.cruise_ms"),
            "cd0": _num(a, "cd0", a_where, default=0.03), "body_drag_area": _num(a, "body_drag_area_m2", a_where, default=0.02)}
    if aero["cd0"] < 0 or aero["body_drag_area"] < 0:
        raise SpecError(f"{a_where}.cd0 and {a_where}.body_drag_area_m2 must be >= 0")
    return wings, aero


def parse_spec(d: dict, default_name: str = "vehicle") -> Spec:
    _check_keys(d, "spec")
    for section in ("frame", "mass", "battery", "motor", "prop", "esc", "wing", "aero"):
        _check_keys(d.get(section, {}), section)
    d, estimated = complete(d)
    prop, motor, batt, mass, motors = (d[k] for k in ("prop", "motor", "battery", "mass", "motors"))
    telemetry = d.get("esc", {}).get("telemetry", False)
    if not isinstance(telemetry, bool):
        raise SpecError("esc.telemetry must be true or false")

    rotors = []
    for i, m in enumerate(motors):
        where = f"motors[{i}]"
        spin = _get(m, "spin", where)
        if spin not in ("cw", "ccw"):
            raise SpecError(f'{where}.spin must be "cw" or "ccw"')
        axis = _vec(m, "axis", where) if "axis" in m else np.array([0.0, 0.0, -1.0])
        if not np.linalg.norm(axis) > 0:
            raise SpecError(f"{where}.axis must not be zero")
        rotors.append(Rotor(_vec(m, "position_m", where), 1 if spin == "ccw" else -1, axis / np.linalg.norm(axis)))

    wings, aero = _wings(d)

    inch = 0.0254
    frame = d.get("frame", {})
    spec = Spec(
        name=d.get("name", default_name),
        rotors=rotors,
        prop_diameter=_positive(_num(prop, "diameter_in", "prop"), "prop.diameter_in") * inch,
        prop_pitch=_positive(_num(prop, "pitch_in", "prop"), "prop.pitch_in") * inch,
        prop_blades=_num(prop, "blades", "prop", integer=True),
        prop_mass=_positive(_num(prop, "mass_kg", "prop"), "prop.mass_kg"),
        thrust_max=_optional(prop, "thrust_max_n", "prop"),
        kv=_positive(_num(motor, "kv", "motor"), "motor.kv"),
        resistance=_positive(_num(motor, "resistance_ohm", "motor"), "motor.resistance_ohm"),
        no_load_current=_num(motor, "no_load_current_a", "motor"),
        motor_mass=_positive(_num(motor, "mass_kg", "motor"), "motor.mass_kg"),
        stator_diameter=_positive(_num(motor, "stator_diameter_mm", "motor"), "motor.stator_diameter_mm") * 1e-3,
        tau_motor=_optional(motor, "tau_s", "motor"),
        esc_telemetry=telemetry,
        cells=_num(batt, "cells", "battery", integer=True),
        cell_v_max=_num(batt, "cell_v_max", "battery", default=4.2),
        cell_v_min=_num(batt, "cell_v_min", "battery", default=3.3),
        battery_mass=_positive(_num(batt, "mass_kg", "battery"), "battery.mass_kg"),
        battery_position=_vec(batt, "position_m", "battery"),
        battery_size=_vec(batt, "size_m", "battery"),
        mass_min=_positive(_num(mass, "min_kg", "mass"), "mass.min_kg"),
        mass_max=_positive(_num(mass, "max_kg", "mass"), "mass.max_kg"),
        arm_mass=_num(mass, "arm_kg", "mass"),
        body_size=_vec(mass, "body_size_m", "mass"),
        payload_position=_vec(mass, "payload_position_m", "mass"),
        payload_size=_vec(mass, "payload_size_m", "mass"),
        frame_class=frame.get("class"),
        frame_type=frame.get("type"),
        inertia=_vec(mass, "inertia_kgm2", "mass") if "inertia_kgm2" in mass else None,
        wings=wings,
        **aero,
        estimated=tuple(estimated),
    )

    for name, value in (("motor.no_load_current_a", spec.no_load_current), ("mass.arm_kg", spec.arm_mass)):
        if value < 0:
            raise SpecError(f"{name} must be >= 0, got {value}")
    if not 1 <= spec.cells <= 14:
        raise SpecError("battery.cells must be from 1 to 14")
    if not 0 < spec.cell_v_min < spec.cell_v_max:
        raise SpecError("battery.cell_v_min must be > 0 and < battery.cell_v_max")
    if not (isinstance(spec.name, str) and re.fullmatch(r"[\w.-]+", spec.name)):
        raise SpecError("name can have only letters, digits, '_', '.' and '-'")
    for key in ("class", "type"):
        if key in frame and not (_is_number(frame[key]) and frame[key] == int(frame[key])):
            raise SpecError(f"frame.{key} must be an integer")
    if spec.mass_max < spec.mass_min:
        raise SpecError("mass.max_kg must be >= mass.min_kg")
    if not 2 <= spec.prop_blades <= 16:
        raise SpecError("prop.blades must be from 2 to 16")
    for name, vec in (("battery.size_m", spec.battery_size), ("mass.body_size_m", spec.body_size)):
        if np.any(vec <= 0):
            raise SpecError(f"{name} must have values > 0")
    if np.any(spec.payload_size < 0):
        raise SpecError("mass.payload_size_m must have values >= 0")
    if spec.inertia is not None and np.any(spec.inertia <= 0):
        raise SpecError("mass.inertia_kgm2 must have values > 0")
    ratio = spec.prop_pitch / spec.prop_diameter
    if not 0.25 <= ratio <= 1.0:
        raise SpecError(f"prop pitch/diameter = {ratio:.2f} is outside the model range 0.25 to 1.0")
    if (spec.frame_class is None) != (spec.frame_type is None):
        raise SpecError("frame.class and frame.type must be given together")
    return spec
