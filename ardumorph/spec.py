"""Airframe specification: TOML file to validated dataclasses.

Frame: body FRD (x forward, y right, z down), metres, origin at the frame centre.
"""

import math
import re
import tomllib
from dataclasses import dataclass
from pathlib import Path

import numpy as np


class SpecError(ValueError):
    pass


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
    cruise: float  # m/s, highest airspeed of the gain schedule
    cd0: float  # profile drag coefficient
    body_drag_area: float  # m^2, drag area (Cd * A) of all parts but the wing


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
    tau_motor: float | None  # s, measured thrust time constant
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
    wing: Wing | None = None  # a wing selects ArduPlane (QuadPlane tailsitter) as firmware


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
    "spec": {"name", "frame", "mass", "battery", "motor", "prop", "esc", "motors", "wing"},
    "wing": {"span_m", "area_m2", "incidence_deg", "position_m", "mass_kg", "cruise_ms", "cd0", "body_drag_area_m2"},
    "frame": {"class", "type"},
    "mass": {"min_kg", "max_kg", "arm_kg", "body_size_m", "payload_position_m", "payload_size_m", "inertia_kgm2"},
    "battery": {"cells", "cell_v_max", "cell_v_min", "mass_kg", "position_m", "size_m"},
    "motor": {"kv", "resistance_ohm", "no_load_current_a", "mass_kg", "stator_diameter_mm", "tau_s"},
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


def parse_spec(d: dict, default_name: str = "vehicle") -> Spec:
    _check_keys(d, "spec")
    for section in ("frame", "mass", "battery", "motor", "prop", "esc", "wing"):
        _check_keys(d.get(section, {}), section)
    prop, motor, batt, mass = (_get(d, k, "spec") for k in ("prop", "motor", "battery", "mass"))
    motors = _get(d, "motors", "spec")
    if not isinstance(motors, list):
        raise SpecError("motors must be a list of [[motors]] tables")
    telemetry = d.get("esc", {}).get("telemetry", False)
    if not isinstance(telemetry, bool):
        raise SpecError("esc.telemetry must be true or false")
    if len(motors) < 3:
        raise SpecError("a multirotor needs at least 3 motors")

    rotors = []
    for i, m in enumerate(motors):
        where = f"motors[{i}]"
        _check_keys(m, where)
        spin = _get(m, "spin", where)
        if spin not in ("cw", "ccw"):
            raise SpecError(f'{where}.spin must be "cw" or "ccw"')
        axis = _vec(m, "axis", where) if "axis" in m else np.array([0.0, 0.0, -1.0])
        if not np.linalg.norm(axis) > 0:
            raise SpecError(f"{where}.axis must not be zero")
        rotors.append(Rotor(_vec(m, "position_m", where), 1 if spin == "ccw" else -1, axis / np.linalg.norm(axis)))

    wing = None
    if "wing" in d:
        w = d["wing"]
        wing = Wing(
            span=_positive(_num(w, "span_m", "wing"), "wing.span_m"),
            area=_positive(_num(w, "area_m2", "wing"), "wing.area_m2"),
            incidence=math.radians(_num(w, "incidence_deg", "wing")),
            position=_vec(w, "position_m", "wing"),
            mass=_positive(_num(w, "mass_kg", "wing"), "wing.mass_kg"),
            cruise=_positive(_num(w, "cruise_ms", "wing"), "wing.cruise_ms"),
            cd0=_num(w, "cd0", "wing", default=0.03),
            body_drag_area=_num(w, "body_drag_area_m2", "wing", default=0.02),
        )
        if not math.radians(20) <= wing.incidence <= math.radians(90):
            raise SpecError("wing.incidence_deg must be from 20 to 90")
        if wing.cd0 < 0 or wing.body_drag_area < 0:
            raise SpecError("wing.cd0 and wing.body_drag_area_m2 must be >= 0")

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
        wing=wing,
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
    if spec.prop_blades < 2:
        raise SpecError("prop.blades must be >= 2")
    ratio = spec.prop_pitch / spec.prop_diameter
    if not 0.25 <= ratio <= 1.0:
        raise SpecError(f"prop pitch/diameter = {ratio:.2f} is outside the model range 0.25 to 1.0")
    if (spec.frame_class is None) != (spec.frame_type is None):
        raise SpecError("frame.class and frame.type must be given together")
    return spec
