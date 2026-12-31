"""Read, check and fill airframe specification files."""

import json
import math
import re
import tomllib
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np


class SpecError(ValueError):
    pass


class TuneError(RuntimeError):
    """No gain set meets the margin limits."""


from .frames import NON_MATRIX_FRAMES, STANDARD_FRAMES, frame_motors, motor_channels  # noqa: E402, F401


@dataclass
class Rotor:
    position: np.ndarray  # m
    spin: int  # +1 = CCW seen from above, -1 = CW (ArduPilot yaw factor sign)
    axis: np.ndarray  # unit thrust direction, default up = [0, 0, -1]
    kv: float | None = None
    resistance: float | None = None
    no_load_current: float | None = None
    motor_mass: float | None = None
    stator_diameter: float | None = None
    prop_diameter: float | None = None
    prop_pitch: float | None = None
    prop_blades: int | None = None
    prop_mass: float | None = None
    thrust_max: float | None = None
    tau_motor: float | None = None


@dataclass
class Wing:
    """A lifting surface (main wing, horizontal tail, vertical fin, or V-tail panel)."""

    span: float  # m
    area: float  # m^2
    incidence: float  # rad, chord angle from the rotor plane (90 deg = tailsitter, 0..5 deg = plane)
    position: np.ndarray  # m, quarter-chord point at mid span
    mass: float  # kg
    dihedral: float = 0.0  # rad, roll angle of the wing panel about chord (90 deg = vertical fin)
    sweep: float = 0.0  # rad, quarter-chord sweepback angle (positive sweeps tips aft)
    cm0: float = 0.0  # zero-lift pitching moment coefficient about the quarter chord (positive nose up: reflex)
    zero_lift: float = 0.0  # rad, angle of attack without lift (negative: a cambered airfoil)
    airfoil: str | None = None  # NACA name: the shape in the app and in Gazebo
    stall: float = math.radians(15.0)  # rad, angle of attack where the lift stalls (aero.STALL, or aero.stall_angle of the airfoil)


@dataclass
class Surface:
    """A hinged control surface on a Wing."""

    kind: str  # aileron, elevator, rudder, elevon, ruddervator
    wing: int = 0
    span_fraction: tuple[float, float] = (0.5, 0.95)
    chord_fraction: float = 0.25
    max_deflection: float = math.radians(25.0)
    tau_servo: float = 0.04


@dataclass
class HeliSpec:
    rotor_diameter: float
    blades: int
    blade_chord: float
    blade_mass: float
    head_rpm: float
    cyclic_max: float  # rad
    collective_max: float  # rad
    servo_tau: float
    rotor_height: float
    tail_arm: float | None = None
    tail_thrust_max: float | None = None
    hub_stiffness: float | None = None
    dual_separation: float | None = None
    head_type: str = "fbl"  # "fbl" (flybarless semi-rigid) or "teetering"
    dcp_scaler: float = 0.25  # H_DCP_SCALER of the flight controller (tandem): the share of the servo travel that the pitch output gives to each collective
    collective_travel: float | None = None  # rad, blade pitch change of a full collective servo travel (1000 us). None: the ratio of the cyclic
    cyc_max: float = 2500.0  # H_CYC_MAX of the flight controller: the full cyclic (cyclic_max) comes at a roll or pitch output of cyc_max / 4500


@dataclass
class VanesSpec:
    area: float
    arm: float
    max_deflection: float
    tau_servo: float
    aspect: float = 1.5
    count: int = 4


@dataclass
class YawServoSpec:
    max_deflection: float
    tau_servo: float
    motor_index: int = 2


@dataclass
class TiltSpec:
    max_deflection: float
    tau_servo: float
    mask: int = 3
    cg_below_rotors_m: float | None = None


@dataclass
class VtolSpec:
    kind: str  # quadplane, tiltrotor, tailsitter
    tilt_mask: int = 0
    tilt_type: int = 0
    tilt_max_deg: float = 45.0
    tilt_rate_dps: float = 40.0
    tilt_tau: float = 0.04
    assist_speed: float | None = None
    cruise_motor_thrust: float | None = None
    tilt_yaw_angle_deg: float | None = None


@dataclass
class ControllerSpec:
    loop_hz: float = 400.0
    fast_rate: bool = False
    gyro_rate_hz: float = 4000.0


def wing_axes(wing: Wing):
    """Unit vectors: chord (to the leading edge) and normal (to the upper side)."""
    c, s = np.cos(wing.incidence), np.sin(wing.incidence)
    chord = np.array([c, 0.0, -s])
    normal_0 = np.array([-s, 0.0, -c])
    if wing.dihedral == 0.0:
        return chord, normal_0
    cd, sd = math.cos(wing.dihedral), math.sin(wing.dihedral)
    return chord, -sd * np.array([0.0, 1.0, 0.0]) + cd * normal_0


@dataclass
class Spec:
    name: str
    rotors: list[Rotor]
    prop_diameter: float  # m
    prop_pitch: float  # m
    prop_blades: int
    prop_mass: float  # kg
    thrust_max: float | None
    kv: float  # rpm/V
    resistance: float  # ohm
    no_load_current: float  # A
    motor_mass: float  # kg
    stator_diameter: float  # m
    tau_motor: float | None
    esc_telemetry: bool
    cells: int
    cell_v_max: float
    cell_v_min: float
    battery_mass: float
    battery_position: np.ndarray
    battery_size: np.ndarray
    mass_min: float  # kg
    mass_max: float  # kg
    arm_mass: float  # kg
    body_size: np.ndarray
    payload_position: np.ndarray
    payload_size: np.ndarray
    frame_class: int | None = None
    frame_type: int | None = None
    inertia: np.ndarray | None = None
    torque_scale: float = 1.0
    bending_hz: float | None = None  # measured first bending mode of the arms; None: an estimate from the arm length (tune.axis_plants)
    wings: list[Wing] = field(default_factory=list)
    cruise: float | None = None
    cd0: float = 0.03
    body_drag_area: float = 0.02
    body_drag_area_given: bool = False
    fin_area: float = 0.0  # m^2, tail fins of a multirotor with a long body, seen from one side
    fin_position: np.ndarray | None = None
    propulsion_given: bool = True  # False: a plane without [motor], [prop] and [battery] (placeholder values, no thrust data)
    battery_resistance: float | None = None  # ohm, whole pack; None: an estimate from the cell mass (physics.battery_resistance)
    battery_capacity: float | None = None  # Ah; None: an estimate from the cell mass (physics.battery_capacity)
    battery_chemistry: str = "lipo"  # a key of CHEMISTRIES: the defaults of the cell voltages and the estimates
    battery_c_rating: float | None = None  # continuous discharge rate (C); None: no current check
    avionics_power: float = 0.0  # W from the battery for the electronics and the payload
    avionics_energy: float | None = None  # Wh of a separate battery for the avionics; None: they run from the flight battery
    esc_current: float | None = None  # A, continuous rating of one ESC; None: no current check
    airspeed_min: float | None = None
    airspeed_max: float | None = None
    surfaces: list[Surface] = field(default_factory=list)
    vtol: VtolSpec | None = None
    heli: HeliSpec | None = None
    vanes: VanesSpec | None = None
    yaw_servo: YawServoSpec | None = None
    tilt: TiltSpec | None = None
    controller: ControllerSpec = field(default_factory=ControllerSpec)
    estimated: tuple = ()
    site: str = ""  # [site] in words, for the report
    site_density: float = 1.0  # air density at [site] over that at sea level (15 deg C)
    site_correction: float = 1.0  # the ratio that the firmware corrects for: it does not measure the air density (_parse_site)
    air: float = 1.0  # the same ratio in the propulsion model: 1 for the tuner, physics.at_site sets it

    @property
    def incidence(self) -> float:
        """Incidence of the reference wing, which sets the fixed-wing frame and airspeed sensor axis."""
        return self.wings[0].incidence


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _num(table, key, where, default=None, integer=False):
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


def _between(value, name, lo, hi):
    if not lo <= value <= hi:
        raise SpecError(f"{name} must be from {lo} to {hi}, got {value:g}")
    return float(value)


def load_spec(path) -> Spec:
    path = Path(path)
    with open(path, "rb") as f:
        return parse_spec(tomllib.load(f), path.stem)


KEYS = {
    "spec": {"name", "calibrated", "frame", "mass", "battery", "motor", "prop", "esc", "motors", "wing", "wings", "aero",
             "surfaces", "vtol", "heli", "vanes", "yaw_servo", "tilt", "controller", "site"},
    "site": {"altitude_m", "temperature_c"},
    "wing": {"span_m", "area_m2", "incidence_deg", "dihedral_deg", "sweep_deg", "cm0", "airfoil", "zero_lift_deg", "cl_max", "position_m", "mass_kg", "cruise_ms", "cd0", "body_drag_area_m2"},
    "wings": {"span_m", "area_m2", "incidence_deg", "dihedral_deg", "sweep_deg", "cm0", "airfoil", "zero_lift_deg", "cl_max", "position_m", "mass_kg"},
    "aero": {"cruise_ms", "cd0", "body_drag_area_m2", "fin_area_m2", "fin_position_m", "airspeed_min_ms", "airspeed_max_ms"},
    "frame": {"class", "type", "size_m"},
    "mass": {"min_kg", "max_kg", "arm_kg", "body_size_m", "payload_position_m", "payload_size_m", "inertia_kgm2", "bending_hz"},
    "battery": {"cells", "cell_v_max", "cell_v_min", "mass_kg", "position_m", "size_m", "resistance_mohm", "capacity_mah",
                "chemistry", "c_rating", "avionics_w", "avionics_wh"},
    "motor": {"kv", "resistance_ohm", "no_load_current_a", "mass_kg", "stator_diameter_mm", "stator_height_mm", "tau_s"},
    "prop": {"diameter_in", "pitch_in", "blades", "mass_kg", "thrust_max_n", "torque_scale"},
    "esc": {"telemetry", "current_a"},
    "motors": {"index", "position_m", "spin", "axis", "kv", "resistance_ohm", "no_load_current_a",
               "mass_kg", "motor_mass_kg", "prop_mass_kg", "stator_diameter_mm", "stator_height_mm",
               "diameter_in", "pitch_in", "blades", "thrust_max_n", "tau_s"},
    "surfaces": {"type", "wing", "span_fraction", "chord_fraction", "max_deg", "tau_s"},
    "vtol": {"type", "tilt_mask", "tilt_type", "tilt_max_deg", "tilt_rate_dps", "tilt_tau_s", "assist_speed_ms", "cruise_motor_thrust_n", "tilt_yaw_angle_deg"},
    "heli": {"rotor_diameter_m", "blades", "blade_chord_m", "blade_mass_kg", "head_rpm", "cyclic_max_deg", "collective_max_deg",
             "servo_tau_s", "rotor_height_m", "tail_arm_m", "tail_thrust_max_n", "hub_stiffness_nm_rad", "dual_separation_m", "head_type", "h_cyc_max",
             "h_dcp_scaler", "collective_travel_deg"},
    "vanes": {"area_m2", "arm_m", "max_deg", "tau_s", "aspect", "count"},
    "yaw_servo": {"max_deg", "tau_s", "motor_index"},
    "tilt": {"max_deg", "tau_s", "mask", "cg_below_rotors_m"},
    "controller": {"loop_hz", "fast_rate", "gyro_rate_hz"},
}


def _check_keys(table, where):
    if not isinstance(table, dict):
        raise SpecError(f"{where} must be a table")
    unknown = set(table) - KEYS[where.split("[")[0]]
    if unknown:
        raise SpecError(f"unknown field in {where}: {', '.join(sorted(unknown))}")


def _frame_motors(frame: dict, prop_diameter: float) -> list:
    return frame_motors(frame, prop_diameter, _num, _positive)


def _box(kg: float, density: float, shape: tuple) -> list[float]:
    scale = (kg / density / math.prod(shape)) ** (1 / 3)
    return [scale * x for x in shape]


# Battery chemistry: (cell_v_max at rest, cell_v_min under the hover load at landing, ohm kg = internal resistance of one
# cell times its mass, Ah per kg of cell). Pack-level values from maker data sheets (local/research, 2026-12-21): LiPo
# 4-6 mohm at 5 Ah; Li-ion 21700 (Molicel P45B/P50B) 13-15 mohm DC at 70 g; LiFePO4 (A123 26650) about 14 mohm DC at 76 g.
# The LiFePO4 cell rests at 3.4 V when full: 3.6 V is the charge cutoff.
# The semi-solid resistance is not published: ~2.5x LiPo, from its 3 C continuous rating.
CHEMISTRIES = {
    "lipo": (4.20, 3.30, 2.7e-4, 33.0),
    "lihv": (4.35, 3.30, 2.7e-4, 35.0),
    "liion": (4.20, 2.80, 1.0e-3, 55.0),
    "semisolid": (4.20, 3.00, 7.0e-4, 70.0),
    "lifepo4": (3.40, 2.80, 1.1e-3, 30.0),
}

KV_RANGE = (5, 50000)  # the lowest KV in the catalog is 8.5, the motors of the smallest whoops have about 36,000
PROPULSION_KEYS = {"motor": "kv", "prop": "diameter_in", "battery": "cells"}  # the field that makes a table propulsion data


def _default_non_multirotor(d: dict, low: float, has_heli: bool, is_plane: bool):
    if not (has_heli or is_plane):
        return
    diam_in = round(_positive(_num(d["heli"], "rotor_diameter_m", "heli"), "heli.rotor_diameter_m") / 0.0254, 2) if has_heli else 10.0
    blades = _positive(_num(d["heli"], "blades", "heli", default=2), "heli.blades") if has_heli else 2
    defaults = {"prop": {"diameter_in": diam_in, "pitch_in": 6.0, "blades": blades, "mass_kg": 0.02},
                "motor": {"kv": 900, "resistance_ohm": 0.1, "no_load_current_a": 0.5, "mass_kg": 0.08, "stator_diameter_mm": 28},
                "battery": {"cells": 6 if has_heli else 4, "mass_kg": 0.2 * low}}
    for key, value in defaults.items():
        given = d.get(key)
        if (is_plane or has_heli) and isinstance(given, dict) and PROPULSION_KEYS[key] not in given:
            d[key] = {**value, **given}  # masses only: the rest of the table is a placeholder
        else:  # a real table (KV, diameter or cells): the estimates of complete() fill it
            d[key] = given if given is not None else value
    d.setdefault("motors", [])


def _reference_arm(d: dict, motors: list, diameter_in: float, has_heli: bool, is_plane: bool, frame_class) -> float:
    if has_heli:
        return 0.4 * _positive(_num(d["heli"], "rotor_diameter_m", "heli"), "heli.rotor_diameter_m")
    if is_plane:
        w0, where = (d["wing"], "wing") if "wing" in d else (d["wings"][0] if isinstance(d.get("wings"), list) and d["wings"] else {}, "wings[0]")
        return 0.3 * _positive(_num(w0, "span_m", where), f"{where}.span_m")
    arm = sum(math.hypot(*_vec(m, "position_m", f"motors[{i}]")[:2]) for i, m in enumerate(motors)) / max(len(motors), 1)
    if frame_class in (8, 9):
        return max(arm, d.get("vanes", {}).get("arm_m", 0.5 * diameter_in * 0.0254), 0.1)
    if not arm > 0:
        raise SpecError("motors cannot all be at the centre")
    return arm


def _merge_frame_motors(frame: dict, overrides: list, diameter_m: float) -> list:
    """Merge per-motor [[motors]] overrides (by 1-based index or positionally) onto a standard frame."""
    if not isinstance(overrides, list):
        raise SpecError("motors must be a list of [[motors]] tables")
    for i, m in enumerate(overrides):
        _check_keys(m, f"motors[{i}]")
        if "position_m" in m:
            raise SpecError("give frame.size_m or motors[].position_m, not both")
    base = _frame_motors(frame, diameter_m)
    if any("index" in m for m in overrides):
        seen = set()
        for i, m in enumerate(overrides):
            idx = _num(m, "index", f"motors[{i}]", integer=True)
            if not 1 <= idx <= len(base):
                raise SpecError(f"motors[{i}].index must be from 1 to {len(base)}, got {idx}")
            if idx in seen:
                raise SpecError(f"motors[{i}].index = {idx} is in more than one [[motors]] table")
            seen.add(idx)
            base[idx - 1] = {**base[idx - 1], **{k: v for k, v in m.items() if k != "index"}}
        return base
    if len(overrides) != len(base):
        raise SpecError(f"with frame.size_m, give index = 1..{len(base)} on each [[motors]] override or provide all {len(base)} motors")
    return [{**b, **o} for b, o in zip(base, overrides)]


def prop_mass(diameter_in: float, blades: float) -> float:
    """Estimated propeller mass (kg) from its diameter and blade count."""
    return 0.012 * (diameter_in / 10) ** 2.3 * blades / 2


def motor_estimates(stator_diameter_mm: float, stator_height_mm: float, kv: float) -> tuple[float, float, float]:
    """Estimated motor mass (kg), winding resistance (ohm) and no-load current (A) from the stator size and kv."""
    shape = lambda a, b: (stator_diameter_mm / 25) ** a * (stator_height_mm / 10) ** b
    return (0.058 * shape(1.49, 0.89), 1116 * shape(-3.85, -1.09) / (kv * 2 * math.pi / 60) ** 2,
            0.65 * shape(2.85, 0.68) * (kv / 1000) ** 1.37)


def _estimate_motor_and_prop(prop: dict, motor: dict, diameter: float, estimate):
    estimate("prop", "mass_kg", prop_mass(diameter, _positive(_num(prop, "blades", "prop"), "prop.blades")))
    if any(k not in motor for k in ("mass_kg", "resistance_ohm", "no_load_current_a")) or "stator_height_mm" in motor:
        wide = _positive(_num(motor, "stator_diameter_mm", "motor"), "motor.stator_diameter_mm")
        high = _positive(_num(motor, "stator_height_mm", "motor"), "motor.stator_height_mm")
        kv = _positive(_num(motor, "kv", "motor"), "motor.kv")
        m_kg, ohm, amp = motor_estimates(wide, high, kv)
        estimate("motor", "mass_kg", m_kg)
        estimate("motor", "resistance_ohm", ohm)
        estimate("motor", "no_load_current_a", amp)


def complete(d: dict) -> tuple[dict, list]:
    """Return a copy of the specification with defaults filled and a list of estimated field names."""
    d = {k: dict(v) if isinstance(v, dict) else v for k, v in d.items()}
    has_heli, has_wing, has_surfaces = "heli" in d, ("wing" in d or "wings" in d), bool(d.get("surfaces"))
    is_plane = has_wing and has_surfaces and not d.get("motors") and "frame" not in d and "vtol" not in d
    mass = _get(d, "mass", "spec")
    low = _positive(_num(mass, "min_kg", "mass"), "mass.min_kg")
    mass.setdefault("max_kg", low)
    estimated = []

    def estimate(section, key, value):
        if key not in d[section]:
            d[section][key] = value
            estimated.append(f"{section}.{key}")

    given = isinstance(d.get("battery"), dict) and "mass_kg" in d["battery"]
    _default_non_multirotor(d, low, has_heli, is_plane)
    if not given and isinstance(d.get("battery"), dict) and "mass_kg" in d["battery"]:
        estimated.append("battery.mass_kg")  # a default mass: it is in the CG and the inertia
    prop, motor, batt = (_get(d, k, "spec") for k in ("prop", "motor", "battery"))
    diameter = _positive(_num(prop, "diameter_in", "prop"), "prop.diameter_in")
    prop.setdefault("blades", 2)
    frame = d.get("frame", {})
    frame_class = frame.get("class")
    if "size_m" in frame:
        d["motors"] = _merge_frame_motors(frame, d["motors"], diameter * 0.0254) if "motors" in d else _frame_motors(frame, diameter * 0.0254)
    motors = d.get("motors", []) if (has_heli or is_plane) else _get(d, "motors", "spec")
    if not isinstance(motors, list):
        raise SpecError("motors must be a list of [[motors]] tables")
    expected_count = {7: 3, 8: 1, 9: 2, 10: 2}.get(frame_class)
    if expected_count is not None and len(motors) != expected_count:
        raise SpecError(f"frame class {frame_class} needs {expected_count} motors, got {len(motors)}")
    if expected_count is None and not (has_heli or is_plane) and len(motors) < 3:
        raise SpecError("a multirotor needs at least 3 motors")
    for i, m in enumerate(motors):
        _check_keys(m, f"motors[{i}]")

    arm = _reference_arm(d, motors, diameter, has_heli, is_plane, frame_class)
    _estimate_motor_and_prop(prop, motor, diameter, estimate)
    if motors:
        estimate("mass", "arm_kg", 0.1 * low / len(motors))
    else:
        mass.setdefault("arm_kg", 0.0)
    wing_mass = _positive(_num(d["wing"], "mass_kg", "wing"), "wing.mass_kg") if "wing" in d and "mass_kg" in d["wing"] else 0.0
    wings = d.get("wings") if isinstance(d.get("wings"), list) else []
    wing_mass += sum(_positive(_num(w, "mass_kg", f"wings[{i}]"), f"wings[{i}].mass_kg") for i, w in enumerate(wings) if isinstance(w, dict) and "mass_kg" in w)
    base_prop_m = _num(prop, "mass_kg", "prop")
    base_motor_m = _num(motor, "mass_kg", "motor")
    base_arm_m = _num(mass, "arm_kg", "mass")
    base_blades = _num(prop, "blades", "prop", integer=True)
    parts = wing_mass
    for i, m in enumerate(motors):
        where = f"motors[{i}]"
        if "prop_mass_kg" in m:
            pm = _positive(_num(m, "prop_mass_kg", where), f"{where}.prop_mass_kg")
        elif "diameter_in" in m or "blades" in m:
            d_i = _positive(_num(m, "diameter_in", where, default=diameter), f"{where}.diameter_in")
            bl_i = _num(m, "blades", where, default=base_blades, integer=True)
            pm = prop_mass(d_i, bl_i)
        else:
            pm = base_prop_m
        if "motor_mass_kg" in m or "mass_kg" in m:
            mk = "motor_mass_kg" if "motor_mass_kg" in m else "mass_kg"
            mm = _positive(_num(m, mk, where), f"{where}.{mk}")
        elif "stator_diameter_mm" in m and "stator_height_mm" in m:
            w_i = _positive(_num(m, "stator_diameter_mm", where), f"{where}.stator_diameter_mm")
            h_i = _positive(_num(m, "stator_height_mm", where), f"{where}.stator_height_mm")
            mm = motor_estimates(w_i, h_i, 1.0)[0]
        else:
            mm = base_motor_m
        parts += pm + mm + base_arm_m
    free = low - parts
    estimate("battery", "mass_kg", min(0.3 * low, 0.6 * free) if free > 0 else 0.01 * low)
    estimate("battery", "position_m", [0.0, 0.0, -0.16 * arm])
    estimate("battery", "size_m", _box(_positive(_num(batt, "mass_kg", "battery"), "battery.mass_kg"), 2000, (3, 1.2, 1)))
    default_body = ([max(0.65 * arm, 1.1 * diameter * 0.0254), max(0.4 * arm, 1.1 * diameter * 0.0254), max(0.2 * arm, 1.8 * arm)]
                    if frame_class in (8, 9) else [0.65 * arm, 0.4 * arm, 0.2 * arm])
    estimate("mass", "body_size_m", default_body)
    payload = max(_num(mass, "max_kg", "mass") - low, 0.0)
    for key, value in (("payload_position_m", [0.0, 0.0, 0.3 * arm]), ("payload_size_m", _box(payload, 500, (1, 1, 1)))):
        if payload > 0:
            estimate("mass", key, value)
        else:
            mass.setdefault(key, value)
    return d, estimated


def to_toml(d: dict) -> str:
    """Serialize a specification dictionary into TOML text."""
    def value(x):
        if isinstance(x, bool):
            return str(x).lower()
        return "[" + ", ".join(value(y) for y in x) + "]" if isinstance(x, list) else json.dumps(x) if isinstance(x, str) else repr(x)

    array = lambda x: isinstance(x, list) and x and all(isinstance(t, dict) for t in x)
    lines = [f"{k} = {value(x)}" for k, x in d.items() if not isinstance(x, dict) and not array(x)]
    tables = [(f"[{k}]", x) for k, x in d.items() if isinstance(x, dict)] + [(f"[[{k}]]", t) for k, x in d.items() if array(x) for t in x]
    for head, table in tables:
        lines += ["", head] + [f"{k} = {value(x)}" for k, x in table.items()]
    return "\n".join(lines) + "\n"


def _wings(d, allow_low_incidence=False):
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
        a = d["aero"]
        fins = {"fin_area_m2", "fin_position_m"} & set(a)
        other = sorted(set(a) - {"body_drag_area_m2"} - fins)
        if other:
            raise SpecError(f"[aero] {', '.join(other)} needs [[wings]] (without wings, [aero] accepts body_drag_area_m2, fin_area_m2 and fin_position_m only)")
        if not a:
            raise SpecError("[aero] needs [[wings]], body_drag_area_m2 or fin_area_m2")
        out = {}
        if "body_drag_area_m2" in a:
            out |= {"body_drag_area": _positive(_num(a, "body_drag_area_m2", "aero"), "aero.body_drag_area_m2"), "body_drag_area_given": True}
        if fins:
            out |= {"fin_area": _positive(_num(a, "fin_area_m2", "aero"), "aero.fin_area_m2"), "fin_position": _vec(a, "fin_position_m", "aero")}
        return [], out
    else:
        return [], {}
    from . import aero as aero_model
    from . import airfoil

    if fins := sorted({"fin_area_m2", "fin_position_m"} & set(a)):
        raise SpecError(f"[aero] {', '.join(fins)} is for a multirotor without wings. Give a fin of this vehicle as a [[wings]] table")
    wings = []
    inc_lo = -10.0 if allow_low_incidence else 20.0
    for t, w in zip(tables, where):
        dihedral_deg = _num(t, "dihedral_deg", w, default=0.0)
        if not -90.0 <= dihedral_deg <= 90.0:
            raise SpecError(f"{w}.dihedral_deg must be from -90 to 90")
        sweep_deg = _num(t, "sweep_deg", w, default=0.0)
        if not -60.0 <= sweep_deg <= 60.0:
            raise SpecError(f"{w}.sweep_deg must be from -60 to 60")
        cm0 = _num(t, "cm0", w, default=0.0)
        zero_lift_deg, cl_max = _num(t, "zero_lift_deg", w, default=0.0), _optional(t, "cl_max", w)
        span, area = _positive(_num(t, "span_m", w), f"{w}.span_m"), _positive(_num(t, "area_m2", w), f"{w}.area_m2")
        aspect, foil = span**2 / area, None
        if "airfoil" in t:
            foil = airfoil.find(t["airfoil"])
            if foil is None:
                raise SpecError(f"{w}.airfoil: {t['airfoil']!r} is not a NACA airfoil that ArduMorph can calculate. Use 4 or 5 digits, for example "
                                f"NACA 2412 or NACA 23012, with {airfoil.RANGE}. For another airfoil, remove it and give zero_lift_deg, cl_max "
                                "and cm0 from its polar")
            speed = _between(_num(a, "cruise_ms", a_where), f"{a_where}.cruise_ms", 1, 150)
            data = airfoil.at(foil, speed * area / span / airfoil.VISCOSITY)  # a value of the user wins
            zero_lift_deg = zero_lift_deg if "zero_lift_deg" in t else data[0]
            cl_max = data[1] if cl_max is None else cl_max
            cm0 = cm0 if "cm0" in t else data[2] * aspect / (aspect + 2)  # a wing of finite span
        if not -12.0 <= zero_lift_deg <= 12.0:
            raise SpecError(f"{w}.zero_lift_deg must be from -12 to 12 (negative for a cambered airfoil)")
        if cl_max is not None and not 0.5 <= cl_max <= 3.0:
            raise SpecError(f"{w}.cl_max must be from 0.5 to 3: the largest lift coefficient of the airfoil")
        zero_lift = math.radians(zero_lift_deg)
        if not -0.2 <= cm0 <= 0.2:
            raise SpecError(f"{w}.cm0 must be from -0.2 to 0.2")
        wing = Wing(
            span=span,
            area=area,
            incidence=math.radians(_num(t, "incidence_deg", w)),
            position=_vec(t, "position_m", w),
            mass=_positive(_num(t, "mass_kg", w), f"{w}.mass_kg"),
            dihedral=math.radians(dihedral_deg),
            sweep=math.radians(sweep_deg),
            cm0=cm0,
            zero_lift=zero_lift,
            airfoil=None if foil is None else foil.name,
            **({} if cl_max is None else {"stall": aero_model.stall_angle(aspect, zero_lift, cl_max)}),
        )
        if not math.radians(inc_lo) <= wing.incidence <= math.radians(90):
            raise SpecError(f"{w}.incidence_deg must be from {int(inc_lo)} to 90")
        wings.append(wing)
    aero = {
        "cruise": _between(_num(a, "cruise_ms", a_where), f"{a_where}.cruise_ms", 1, 150),  # AIRSPEED_CRUISE range
        "cd0": _num(a, "cd0", a_where, default=0.03),
        "body_drag_area": _num(a, "body_drag_area_m2", a_where, default=0.02),
        "body_drag_area_given": "body_drag_area_m2" in a,
        "airspeed_min": _optional(a, "airspeed_min_ms", a_where),
        "airspeed_max": _optional(a, "airspeed_max_ms", a_where),
    }
    if aero["cd0"] < 0 or aero["body_drag_area"] < 0:
        raise SpecError(f"{a_where}.cd0 and {a_where}.body_drag_area_m2 must be >= 0")
    if aero["airspeed_min"] is not None and aero["airspeed_min"] >= aero["cruise"]:
        raise SpecError(f"{a_where}.airspeed_min_ms must be < {a_where}.cruise_ms")
    if aero["airspeed_max"] is not None and aero["airspeed_max"] <= aero["cruise"]:
        raise SpecError(f"{a_where}.airspeed_max_ms must be > {a_where}.cruise_ms")
    for key, limit in (("airspeed_min", 100), ("airspeed_max", 200)):  # AIRSPEED_MIN and AIRSPEED_MAX ranges
        if aero[key] is not None and aero[key] > limit:
            raise SpecError(f"{a_where}.{key}_ms must be at most {limit} m/s (the firmware range of AIRSPEED_{key[-3:].upper()})")
    return wings, aero


def _surfaces(d, n_wings: int) -> list[Surface]:
    tables = d.get("surfaces")
    if tables is None:
        return []
    if not isinstance(tables, list) or not tables:
        raise SpecError("surfaces must be a list of [[surfaces]] tables")
    if n_wings == 0:
        raise SpecError("[[surfaces]] requires [wing] or [[wings]]")
    out = []
    valid_types = ("aileron", "elevator", "rudder", "elevon", "ruddervator")
    for i, t in enumerate(tables):
        w = f"surfaces[{i}]"
        _check_keys(t, w)
        kind = _get(t, "type", w)
        if kind not in valid_types:
            raise SpecError(f"{w}.type must be one of {valid_types}")
        wing_idx = _num(t, "wing", w, default=0, integer=True)
        if not 0 <= wing_idx < n_wings:
            raise SpecError(f"{w}.wing = {wing_idx} is out of range (0 to {n_wings - 1})")
        default_span = [0.5, 0.95] if kind in ("aileron", "elevon") else [0.0, 1.0]
        sf = t.get("span_fraction", default_span)
        if _is_number(sf):
            sf = [0.0, float(sf)]
        if not (isinstance(sf, list) and len(sf) == 2 and all(_is_number(x) for x in sf) and 0.0 <= sf[0] < sf[1] <= 1.0):
            raise SpecError(f"{w}.span_fraction must be [start, end] within [0, 1]")
        cf = _num(t, "chord_fraction", w, default=0.25)
        if not 0.05 <= cf <= 0.6:
            raise SpecError(f"{w}.chord_fraction must be from 0.05 to 0.6")
        max_deg = _num(t, "max_deg", w, default=25.0)
        if not 5.0 <= max_deg <= 60.0:
            raise SpecError(f"{w}.max_deg must be from 5 to 60")
        tau = _num(t, "tau_s", w, default=0.04)
        if not 0.005 <= tau <= 0.25:
            raise SpecError(f"{w}.tau_s must be from 0.005 to 0.25")
        out.append(Surface(kind, wing_idx, (float(sf[0]), float(sf[1])), cf, math.radians(max_deg), tau))
    return out


def _parse_rotors(motors: list, prop: dict, motor: dict) -> list[Rotor]:
    inch = 0.0254
    default_prop_in = _positive(_num(prop, "diameter_in", "prop"), "prop.diameter_in")
    default_pitch_ratio = _positive(_num(prop, "pitch_in", "prop"), "prop.pitch_in") / default_prop_in
    default_blades = _num(prop, "blades", "prop", integer=True)
    default_stator_d_mm = _positive(_num(motor, "stator_diameter_mm", "motor"), "motor.stator_diameter_mm")
    default_stator_h_mm = _optional(motor, "stator_height_mm", "motor")
    default_kv = _positive(_num(motor, "kv", "motor"), "motor.kv")
    rotors = []
    for i, m in enumerate(motors):
        where = f"motors[{i}]"
        spin = _get(m, "spin", where)
        if spin not in ("cw", "ccw"):
            raise SpecError(f'{where}.spin must be "cw" or "ccw"')
        axis = _vec(m, "axis", where) if "axis" in m else np.array([0.0, 0.0, -1.0])
        if not np.linalg.norm(axis) > 0:
            raise SpecError(f"{where}.axis must not be zero")
        d_in = _optional(m, "diameter_in", where)
        p_in = _optional(m, "pitch_in", where)
        blades = _num(m, "blades", where, integer=True) if "blades" in m else None
        if blades is not None and not 2 <= blades <= 16:
            raise SpecError(f"{where}.blades must be from 2 to 16")
        stator_d_mm = _optional(m, "stator_diameter_mm", where)
        stator_h_mm = _optional(m, "stator_height_mm", where)
        kv_val = _between(_num(m, "kv", where), f"{where}.kv", *KV_RANGE) if "kv" in m else None
        m_mass = _optional(m, "motor_mass_kg", where) if "motor_mass_kg" in m else _optional(m, "mass_kg", where)
        p_mass = _optional(m, "prop_mass_kg", where)
        res = _optional(m, "resistance_ohm", where)
        i0 = _num(m, "no_load_current_a", where) if "no_load_current_a" in m else None
        if i0 is not None and i0 < 0:
            raise SpecError(f"{where}.no_load_current_a must not be negative")
        if p_mass is None and (d_in is not None or blades is not None):
            d_eff = d_in if d_in is not None else default_prop_in
            b_eff = blades if blades is not None else default_blades
            p_mass = prop_mass(d_eff, b_eff)
        if p_in is None and d_in is not None:
            p_in = d_in * default_pitch_ratio
        if stator_d_mm is not None or stator_h_mm is not None or kv_val is not None:
            w_mm = stator_d_mm if stator_d_mm is not None else default_stator_d_mm
            h_mm = stator_h_mm if stator_h_mm is not None else default_stator_h_mm
            kv_eff = kv_val if kv_val is not None else default_kv
            if h_mm is not None:
                est = motor_estimates(w_mm, h_mm, kv_eff)
                m_mass = m_mass if m_mass is not None else est[0]
                res = res if res is not None else est[1]
                i0 = i0 if i0 is not None else est[2]
        rotors.append(Rotor(
            position=_vec(m, "position_m", where),
            spin=1 if spin == "ccw" else -1,
            axis=axis / np.linalg.norm(axis),
            kv=kv_val,
            resistance=res,
            no_load_current=i0,
            motor_mass=m_mass,
            stator_diameter=stator_d_mm * 1e-3 if stator_d_mm is not None else None,
            prop_diameter=d_in * inch if d_in is not None else None,
            prop_pitch=p_in * inch if p_in is not None else None,
            prop_blades=blades,
            prop_mass=p_mass,
            thrust_max=_optional(m, "thrust_max_n", where),
            tau_motor=_optional(m, "tau_s", where),
        ))
    return rotors


def _parse_vtol(d: dict, n_rotors: int, has_wings: bool, frame_class: int | None = None) -> VtolSpec | None:
    if "vtol" not in d:
        return None
    vt = d["vtol"]
    vkind = _get(vt, "type", "vtol")
    if vkind not in ("quadplane", "tiltrotor", "tailsitter"):
        raise SpecError("vtol.type must be 'quadplane', 'tiltrotor', or 'tailsitter'")
    if not has_wings:
        raise SpecError("[vtol] requires [wing] or [[wings]]")
    channels = motor_channels(frame_class, n_rotors)
    default_mask = sum(1 << ch for ch in channels) if vkind == "tiltrotor" else 0
    tilt_type = _num(vt, "tilt_type", "vtol", default=3 if vkind == "tiltrotor" and frame_class == 10 else 0, integer=True)
    if tilt_type not in (0, 1, 2, 3):
        raise SpecError(f"vtol.tilt_type must be 0, 1, 2 or 3, got {tilt_type}")
    if tilt_type and vkind != "tiltrotor":
        raise SpecError(f"vtol.tilt_type applies to a tiltrotor only, not a {vkind}")
    if vkind == "tiltrotor" and (tilt_type == 3) != (frame_class == 10):
        raise SpecError("vtol.tilt_type = 3 (bicopter) is for frame.class 10 only, and a frame.class 10 tiltrotor needs tilt_type = 3")
    if tilt_type == 3:
        for key in ("tilt_yaw_angle_deg", "tilt_tau_s"):
            if key in vt:
                raise SpecError(f"vtol.{key} does not apply to tilt_type = 3: one servo per motor tilts it, set [tilt] max_deg and tau_s")
    tilt_max_deg = _num(vt, "tilt_max_deg", "vtol", default=45, integer=True)  # Q_TILT_MAX is an AP_Int8
    if not 10.0 <= tilt_max_deg <= 80.0:
        raise SpecError(f"vtol.tilt_max_deg must be from 10 to 80, got {tilt_max_deg:g}")
    tilt_yaw_angle_deg = _num(vt, "tilt_yaw_angle_deg", "vtol") if "tilt_yaw_angle_deg" in vt else None
    if tilt_yaw_angle_deg is not None and not 0.0 <= tilt_yaw_angle_deg <= 30.0:
        raise SpecError(f"vtol.tilt_yaw_angle_deg must be from 0 to 30, got {tilt_yaw_angle_deg:g}")
    return VtolSpec(
        kind=vkind,
        tilt_mask=_num(vt, "tilt_mask", "vtol", default=default_mask, integer=True),
        tilt_type=tilt_type,
        tilt_max_deg=tilt_max_deg,
        tilt_rate_dps=_between(_num(vt, "tilt_rate_dps", "vtol", default=40.0), "vtol.tilt_rate_dps", 10.0, 1000.0),
        tilt_tau=_between(_num(vt, "tilt_tau_s", "vtol", default=0.04), "vtol.tilt_tau_s", *SERVO_TAU),
        assist_speed=_optional(vt, "assist_speed_ms", "vtol"),
        cruise_motor_thrust=_optional(vt, "cruise_motor_thrust_n", "vtol"),
        tilt_yaw_angle_deg=tilt_yaw_angle_deg,
    )


SERVO_TAU = (0.01, 0.25)  # s, first-order lag of a servo: a value outside is in the wrong unit (ms), or it is the time of 60 deg


def _parse_heli(d: dict) -> HeliSpec | None:
    if "heli" not in d:
        return None
    h = d["heli"]
    head_type = h.get("head_type", "fbl")
    if head_type not in ("fbl", "teetering"):
        raise SpecError(f"heli.head_type must be 'fbl' or 'teetering', got {head_type!r}")
    blades = _num(h, "blades", "heli", default=2, integer=True)
    if not 2 <= blades <= 16:
        raise SpecError("heli.blades must be from 2 to 16")
    dual = "dual_separation_m" in h
    for key in ("h_dcp_scaler", "collective_travel_deg"):
        if key in h and not dual:
            raise SpecError(f"heli.{key} is for a tandem helicopter: it also needs heli.dual_separation_m")
    out = HeliSpec(
        rotor_diameter=_positive(_num(h, "rotor_diameter_m", "heli"), "heli.rotor_diameter_m"),
        blades=blades,
        blade_chord=_positive(_num(h, "blade_chord_m", "heli"), "heli.blade_chord_m"),
        blade_mass=_positive(_num(h, "blade_mass_kg", "heli"), "heli.blade_mass_kg"),
        head_rpm=_positive(_num(h, "head_rpm", "heli"), "heli.head_rpm"),
        cyclic_max=math.radians(_positive(_num(h, "cyclic_max_deg", "heli", default=8.0), "heli.cyclic_max_deg")),
        collective_max=math.radians(_positive(_num(h, "collective_max_deg", "heli", default=12.0), "heli.collective_max_deg")),
        servo_tau=_between(_num(h, "servo_tau_s", "heli", default=0.04), "heli.servo_tau_s", *SERVO_TAU),
        rotor_height=_positive(_num(h, "rotor_height_m", "heli", default=0.2), "heli.rotor_height_m"),
        tail_arm=_optional(h, "tail_arm_m", "heli"),
        tail_thrust_max=_optional(h, "tail_thrust_max_n", "heli"),
        hub_stiffness=_optional(h, "hub_stiffness_nm_rad", "heli"),
        dual_separation=_optional(h, "dual_separation_m", "heli"),
        head_type=head_type,
        cyc_max=_between(_num(h, "h_cyc_max", "heli", default=2500.0), "heli.h_cyc_max", 1000, 4500),
        dcp_scaler=_between(_num(h, "h_dcp_scaler", "heli", default=0.25), "heli.h_dcp_scaler", 0.05, 1.0),
        collective_travel=math.radians(_positive(_num(h, "collective_travel_deg", "heli"), "heli.collective_travel_deg")) if "collective_travel_deg" in h else None,
    )
    if out.collective_travel is not None and out.collective_travel > math.pi:
        raise SpecError("heli.collective_travel_deg must be 180 or less: it is the blade pitch change for a servo movement of 1000 us")
    if out.collective_travel is not None and out.collective_travel < out.collective_max:
        raise SpecError(f"heli.collective_travel_deg ({math.degrees(out.collective_travel):g}) is less than heli.collective_max_deg: it is the blade pitch "
                        "change of the full servo travel, 1000 to 2000 us")
    return out


def _parse_aux_actuators(d: dict):
    vanes = None
    if "vanes" in d:
        vn = d["vanes"]
        vanes = VanesSpec(
            area=_positive(_num(vn, "area_m2", "vanes"), "vanes.area_m2"),
            arm=_positive(_num(vn, "arm_m", "vanes"), "vanes.arm_m"),
            max_deflection=math.radians(_between(_num(vn, "max_deg", "vanes", default=30.0), "vanes.max_deg", 5.0, 45.0)),
            tau_servo=_between(_num(vn, "tau_s", "vanes", default=0.04), "vanes.tau_s", *SERVO_TAU),
            aspect=_positive(_num(vn, "aspect", "vanes", default=1.5), "vanes.aspect"),
            count=int(_between(_num(vn, "count", "vanes", default=4, integer=True), "vanes.count", 4, 4)),  # the model and the mixer have 4
        )
    yaw_servo = None
    if "yaw_servo" in d:
        ys = d["yaw_servo"]
        yaw_servo = YawServoSpec(
            max_deflection=math.radians(_between(_num(ys, "max_deg", "yaw_servo", default=30.0), "yaw_servo.max_deg", 10, 80)),
            tau_servo=_between(_num(ys, "tau_s", "yaw_servo", default=0.04), "yaw_servo.tau_s", *SERVO_TAU),
            motor_index=_num(ys, "motor_index", "yaw_servo", default=2, integer=True),
        )
    tilt = None
    if "tilt" in d:
        tl = d["tilt"]
        tilt = TiltSpec(
            max_deflection=math.radians(_between(_num(tl, "max_deg", "tilt", default=35.0), "tilt.max_deg", 5.0, 60.0)),
            tau_servo=_between(_num(tl, "tau_s", "tilt", default=0.04), "tilt.tau_s", *SERVO_TAU),
            mask=_num(tl, "mask", "tilt", default=3, integer=True),
            cg_below_rotors_m=_optional(tl, "cg_below_rotors_m", "tilt"),
        )
    return vanes, yaw_servo, tilt


def _parse_controller(d: dict, has_wings: bool = False, is_pure_plane: bool = False, has_heli: bool = False) -> ControllerSpec:
    ctrl_tbl = d.get("controller", {})
    fast_rate = ctrl_tbl.get("fast_rate", False)
    if not isinstance(fast_rate, bool):
        raise SpecError("controller.fast_rate must be true or false")
    if fast_rate and (has_wings or has_heli):
        raise SpecError("controller.fast_rate is supported on ArduCopter only, not ArduPlane, VTOL or ArduCopter-Heli")
    default_hz = 50.0 if is_pure_plane else 400.0
    ctrl = ControllerSpec(
        loop_hz=_positive(_num(ctrl_tbl, "loop_hz", "controller", default=default_hz), "controller.loop_hz"),
        fast_rate=fast_rate,
        gyro_rate_hz=_positive(_num(ctrl_tbl, "gyro_rate_hz", "controller", default=4000.0), "controller.gyro_rate_hz"),
    )
    max_hz = 4000.0 if fast_rate else 400.0
    if not 50.0 <= ctrl.loop_hz <= max_hz:
        raise SpecError(f"controller.loop_hz must be from 50 to {int(max_hz)}" + (" when controller.fast_rate is false" if not fast_rate else ""))
    if fast_rate:
        if ctrl.loop_hz > ctrl.gyro_rate_hz:
            raise SpecError(f"controller.loop_hz ({ctrl.loop_hz:g} Hz) cannot exceed controller.gyro_rate_hz ({ctrl.gyro_rate_hz:g} Hz)")
        div = round(ctrl.gyro_rate_hz / ctrl.loop_hz)
        if not 1 <= div <= 10:
            raise SpecError(f"controller.gyro_rate_hz / controller.loop_hz = {ctrl.gyro_rate_hz / ctrl.loop_hz:.2f} is outside FSTRATE_DIV range 1 to 10")
        actual_hz = ctrl.gyro_rate_hz / div
        if abs(actual_hz - ctrl.loop_hz) / ctrl.loop_hz > 0.05:
            raise SpecError(
                f"controller.loop_hz ({ctrl.loop_hz:g} Hz) cannot be achieved from controller.gyro_rate_hz ({ctrl.gyro_rate_hz:g} Hz) "
                f"with integer FSTRATE_DIV = {div} ({actual_hz:.1f} Hz); set loop_hz = {actual_hz:.0f}"
            )
    return ctrl


ARM_DEPTH = 0.05  # frontal depth of an arm for the drag estimate, as a fraction of the propeller diameter (6 mm for 5 in, 19 mm for 15 in)


def _estimate_body_drag_area(body_size: np.ndarray, battery_size: np.ndarray, rotors: list[Rotor], stator_diameter: float, prop_diameter: float) -> float:
    """Estimated frontal drag area Cd*A (m^2) for a multirotor (Cd = 1): body box, battery box, motors and arms."""
    body = float(body_size[1] * body_size[2])
    batt = float(battery_size[1] * battery_size[2])
    motors = sum(0.5 * (r.stator_diameter or stator_diameter) ** 2 for r in rotors)
    arms = {(round(float(r.position[0]), 2), round(float(r.position[1]), 2)) for r in rotors}
    arm_area = sum(abs(y) * ARM_DEPTH * prop_diameter for _, y in arms)  # an arm seen from the front: its lateral length times its depth
    return body + batt + motors + arm_area


def _validate_spec(spec: Spec, frame: dict):
    prop = max((r.prop_diameter or spec.prop_diameter for r in spec.rotors), default=0.0)
    for i, r in enumerate(spec.rotors if spec.heli is None else ()):  # a length in millimetres or inches. The largest real arms are about 3 propeller diameters
        arm = float(np.hypot(*r.position[:2]))
        if arm > 10 * prop:
            name = "frame.size_m" if "size_m" in frame else f"motors[{i}].position_m"
            raise SpecError(f"{name}: motor {i + 1} is {arm:g} m from the centre, {arm / prop:.0f} times the propeller diameter. Is the value in metres, and prop.diameter_in in inches?")
    for name, value in (("motor.no_load_current_a", spec.no_load_current), ("mass.arm_kg", spec.arm_mass)):
        if value < 0:
            raise SpecError(f"{name} must be >= 0, got {value}")
    if not 1 <= spec.cells <= 14:
        raise SpecError("battery.cells must be from 1 to 14")
    _between(spec.kv, "motor.kv", *KV_RANGE)
    if not 0 < spec.cell_v_min < spec.cell_v_max:
        raise SpecError("battery.cell_v_min must be > 0 and < battery.cell_v_max")
    if spec.cells * spec.cell_v_min < 2.0 or spec.cells * spec.cell_v_max > 63.0:  # MOT_BAT_VOLT_MIN and MOT_BAT_VOLT_MAX ranges
        raise SpecError(f"battery.cells * battery.cell_v_min ({spec.cells * spec.cell_v_min:g} V) must be at least 2 V and "
                        f"battery.cells * battery.cell_v_max ({spec.cells * spec.cell_v_max:g} V) at most 63 V (the firmware ranges of MOT_BAT_VOLT_MIN and MOT_BAT_VOLT_MAX)")
    if len(spec.rotors) > 12:
        raise SpecError(f"{len(spec.rotors)} motors are too many: ArduPilot controls 12 at most (AP_MOTORS_MAX_NUM_MOTORS)")
    if not (isinstance(spec.name, str) and re.fullmatch(r"[\w.-]+", spec.name)
            and spec.name not in (".", "..") and ".." not in spec.name):
        raise SpecError("name can have only letters, digits, '_', '.' and '-', and cannot contain '..'")
    taus = [("motor.tau_s", spec.tau_motor)] + [(f"motors[{i}].tau_s", r.tau_motor) for i, r in enumerate(spec.rotors) if r.tau_motor is not None]
    for name, tau in taus:
        if tau is not None and not 0.001 <= tau <= 1.0:
            raise SpecError(f"{name} must be a time constant from 0.001 to 1.0 s, got {tau:g}")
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
    if spec.heli is None and spec.rotors:
        ratio = spec.prop_pitch / spec.prop_diameter
        if not 0.25 <= ratio <= 1.0:
            raise SpecError(f"prop.pitch_in / prop.diameter_in = {ratio:.2f} is outside the model range 0.25 to 1.0")
    if (spec.frame_class is None) != (spec.frame_type is None):
        raise SpecError("frame.class and frame.type must be given together")
    if spec.heli is not None:
        want = 11 if spec.heli.dual_separation else 6
        if (spec.frame_class, spec.frame_type) != (want, 0):
            raise SpecError(f"[heli]{' with dual_separation_m' if want == 11 else ''} needs frame.class = {want} and frame.type = 0, "
                            f"got class {spec.frame_class}: leave [frame] out to set it")
    elif spec.frame_class in (6, 11, 13):
        raise SpecError(f"frame.class {spec.frame_class} is a helicopter: add [heli], or use a multirotor frame class")
    if spec.wings and spec.rotors and spec.surfaces and spec.vtol is None:
        raise SpecError("rotors with wings and [[surfaces]] need [vtol] type = \"quadplane\", \"tiltrotor\" or \"tailsitter\"; "
                        "a motor-only tailsitter has no [[surfaces]]")
    if spec.fin_area and (spec.heli is not None or not spec.rotors):
        raise SpecError("aero.fin_area_m2 is for a multirotor without wings")
    if spec.heli is not None and spec.wings:
        raise SpecError("[heli] cannot be combined with [wing] or [[wings]]: ArduMorph tunes helicopters on ArduCopter-Heli only")
    if spec.wings and spec.rotors and spec.vtol is None and not spec.surfaces and spec.frame_class in NON_MATRIX_FRAMES:
        raise SpecError(f"a motor-only tailsitter needs a matrix frame (frame.class {spec.frame_class} uses servos or vanes): "
                        "use a matrix frame, frame.class 17 with [[motors]], or add [[surfaces]] and [vtol] type = \"tailsitter\"")
    if spec.vtol is not None and spec.rotors:
        if spec.frame_class in (8, 9):
            raise SpecError(f"ArduPlane QuadPlane does not support frame.class {spec.frame_class} (SingleCopter/CoaxCopter): "
                            "use a matrix frame or a tailsitter")
        if spec.frame_class == 10 and spec.vtol.kind == "quadplane":
            raise SpecError("frame.class 10 (bicopter) needs [vtol] type = \"tailsitter\" or \"tiltrotor\" (Q_TILT_TYPE = 3)")
        if spec.frame_class == 10 and spec.vtol.kind == "tiltrotor":
            if spec.vtol.tilt_mask != 3:
                raise SpecError(f"a bicopter tiltrotor tilts both motors: vtol.tilt_mask must be 3, got {spec.vtol.tilt_mask}")
            # ArduPlane (tiltrotor.cpp, bicopter_output) scales the forward hover tilt by Q_TILT_YAW_ANGLE / 90; the servo
            # must tilt back by the same angle. Q_TILT_YAW_ANGLE is 0 to 30 deg.
            max_deg = math.degrees(spec.tilt.max_deflection)  # parse_spec gives a tilt type 3 a [tilt]
            if not 5.0 <= max_deg <= 30.0:
                raise SpecError(f"a bicopter tiltrotor exports tilt.max_deg as Q_TILT_YAW_ANGLE (5 to 30 deg), got {max_deg:g}")
    if spec.vtol and spec.vtol.assist_speed is not None and spec.airspeed_min is not None and spec.vtol.assist_speed >= spec.airspeed_min:
        raise SpecError(f"vtol.assist_speed_ms ({spec.vtol.assist_speed:g}) must be < aero.airspeed_min_ms ({spec.airspeed_min:g})")
    if spec.vtol and spec.vtol.kind == "tiltrotor":
        n_rot = len(spec.rotors)
        channels = motor_channels(spec.frame_class, n_rot)
        valid_bits = sum(1 << ch for ch in channels)
        mask = spec.vtol.tilt_mask
        if mask < 1 or (mask & ~valid_bits) != 0:
            ch_str = ", ".join(f"MOT_{ch + 1}" for ch in channels)
            raise SpecError(f"vtol.tilt_mask = {mask} uses invalid motor bits for {ch_str} (valid bitmask subset of {valid_bits})")
        tilted = [spec.rotors[i] for i, ch in enumerate(channels) if mask & (1 << ch)]
        ref_arm = max((math.hypot(float(r.position[0]), float(r.position[1])) for r in spec.rotors), default=0.1)
        tol = 0.15 * max(ref_arm, 0.1)
        for r in tilted:
            if abs(float(r.position[1])) <= tol:
                continue
            has_mirror = any(
                abs(float(o.position[0] - r.position[0])) <= tol and abs(float(o.position[1] + r.position[1])) <= tol
                for o in tilted
            )
            if not has_mirror:
                raise SpecError(
                    f"vtol.tilt_mask = {mask} selects an asymmetric rotor set (for Quad X dual-front use tilt_mask = 5, not 3)"
                )
    if spec.wings and spec.rotors:
        from .export import servo_functions  # here, not at the top: export imports this module
        servo_functions(spec)  # refuses a frame that needs more than ArduPilot's 16 servo channels


def _parse_site(d: dict, hover_rotors: bool) -> dict:
    """The air density at [site], from the standard atmosphere and the temperature of the site, and the ratio that the firmware uses.

    AP_Baro::_get_EAS2TAS: boards with double precision (most H7) take the standard density of the altitude. The others take the
    pressure and the ground temperature less 6.5 deg C for each 1000 m above sea level. The smaller ratio gives the larger loop gain.
    Thrust_Linearization::get_compensation_gain limits it to 0.5 to 1.25."""
    site = d.get("site")
    if not site:
        return {}
    if not hover_rotors:
        raise SpecError("[site] is for vehicles with hover rotors")
    altitude = _between(_num(site, "altitude_m", "site", default=0.0), "site.altitude_m", -400, 6000)  # the firmware corrects to a ratio of 0.5
    standard = 288.15 - 0.0065 * altitude  # K
    kelvin = _between(_num(site, "temperature_c", "site", default=standard - 273.15), "site.temperature_c", -50, 60) + 273.15
    pressure = (standard / 288.15) ** 5.25588
    seen = min(pressure * 288.15 / standard, pressure * 288.15 / (kelvin - 0.0065 * altitude))
    return {"site_density": pressure * 288.15 / kelvin, "site_correction": min(max(seen, 0.5), 1.25), "site": f"{altitude:.0f} m and {kelvin - 273.15:.0f} °C"}


def parse_spec(d: dict, default_name: str = "vehicle") -> Spec:
    _check_keys(d, "spec")
    for section in ("frame", "mass", "battery", "motor", "prop", "esc", "wing", "aero",
                    "vtol", "heli", "vanes", "yaw_servo", "tilt", "controller", "site"):
        _check_keys(d.get(section, {}), section)
    is_plane = ("wing" in d or "wings" in d) and bool(d.get("surfaces")) and not {"motors", "frame", "vtol"} & d.keys()
    # complete() fills placeholders for a plane; masses alone are not propulsion data
    propulsion_given = not is_plane or all(isinstance(d.get(k), dict) and f in d[k] for k, f in PROPULSION_KEYS.items())
    d, estimated = complete(d)
    prop, motor, batt, mass, motors = (d[k] for k in ("prop", "motor", "battery", "mass", "motors"))
    telemetry = d.get("esc", {}).get("telemetry", False)
    if not isinstance(telemetry, bool):
        raise SpecError("esc.telemetry must be true or false")
    if not isinstance(d.get("calibrated", False), bool):
        raise SpecError("calibrated must be true or false")

    inch = 0.0254
    rotors = _parse_rotors(motors, prop, motor)
    tailsitter = isinstance(d.get("vtol"), dict) and d["vtol"].get("type") == "tailsitter"
    wings, aero = _wings(d, allow_low_incidence=("surfaces" in d or "vtol" in d) and not tailsitter)
    surfaces = _surfaces(d, len(wings))
    heli = _parse_heli(d)
    frame = d.get("frame", {})
    frame_class, frame_type = frame.get("class"), frame.get("type")
    if frame_class is None and heli is not None:
        frame_class, frame_type = (11 if heli.dual_separation else 6), 0
    if frame_class is not None and frame_type is None and int(frame_class) in NON_MATRIX_FRAMES:
        frame_type = 0
    vtol = _parse_vtol(d, len(rotors), bool(wings), frame_class=frame_class)
    vanes, yaw_servo, tilt = _parse_aux_actuators(d)
    if vtol is not None and vtol.tilt_type == 3 and "max_deg" not in d.get("tilt", {}):
        # a bicopter tiltrotor exports tilt.max_deg as Q_TILT_YAW_ANGLE (at most 30 deg): 30 deg, not the Copter 35 deg
        tilt = replace(tilt, max_deflection=math.radians(30.0)) if tilt else TiltSpec(max_deflection=math.radians(30.0), tau_servo=0.04)
    if yaw_servo is not None and not 0 <= yaw_servo.motor_index < len(rotors):
        raise SpecError(f"yaw_servo.motor_index must be from 0 to {len(rotors) - 1} (0 is the first motor), got {yaw_servo.motor_index}")
    if yaw_servo is not None and frame_class == 7 and yaw_servo.motor_index != 2:
        raise SpecError("yaw_servo.motor_index must be 2: ArduPilot tilts the third motor of a tricopter (MOT_4)")
    controller = _parse_controller(d, has_wings=bool(wings), is_pure_plane=bool(wings) and not rotors,
                                   has_heli=heli is not None)

    body_size = _vec(mass, "body_size_m", "mass")
    battery_size = _vec(batt, "size_m", "battery")
    chemistry = batt.get("chemistry", "lipo")
    if not isinstance(chemistry, str) or chemistry not in CHEMISTRIES:
        raise SpecError(f"battery.chemistry must be one of {', '.join(CHEMISTRIES)}, got {chemistry!r}")
    stator_diameter = _positive(_num(motor, "stator_diameter_mm", "motor"), "motor.stator_diameter_mm") * 1e-3
    if not wings and rotors and heli is None and "body_drag_area" not in aero:
        aero["body_drag_area"] = _estimate_body_drag_area(body_size, battery_size, rotors, stator_diameter, _positive(_num(prop, "diameter_in", "prop"), "prop.diameter_in") * inch)

    spec = Spec(
        name=d.get("name", default_name), rotors=rotors,
        prop_diameter=_positive(_num(prop, "diameter_in", "prop"), "prop.diameter_in") * inch,
        prop_pitch=_positive(_num(prop, "pitch_in", "prop"), "prop.pitch_in") * inch,
        prop_blades=_num(prop, "blades", "prop", integer=True),
        prop_mass=_positive(_num(prop, "mass_kg", "prop"), "prop.mass_kg"),
        thrust_max=_optional(prop, "thrust_max_n", "prop"),
        torque_scale=_between(_num(prop, "torque_scale", "prop", default=1.0), "prop.torque_scale", 0.5, 2.0),
        kv=_positive(_num(motor, "kv", "motor"), "motor.kv"),
        resistance=_positive(_num(motor, "resistance_ohm", "motor"), "motor.resistance_ohm"),
        no_load_current=_num(motor, "no_load_current_a", "motor"),
        motor_mass=_positive(_num(motor, "mass_kg", "motor"), "motor.mass_kg"),
        stator_diameter=stator_diameter,
        tau_motor=_optional(motor, "tau_s", "motor"),
        esc_telemetry=telemetry,
        cells=_num(batt, "cells", "battery", integer=True),
        cell_v_max=_num(batt, "cell_v_max", "battery", default=CHEMISTRIES[chemistry][0]),
        cell_v_min=_num(batt, "cell_v_min", "battery", default=CHEMISTRIES[chemistry][1]),
        battery_chemistry=chemistry,
        battery_c_rating=None if "c_rating" not in batt else _positive(_num(batt, "c_rating", "battery"), "battery.c_rating"),
        avionics_power=_between(_num(batt, "avionics_w", "battery", default=0.0), "battery.avionics_w", 0.0, 5000.0),
        avionics_energy=_optional(batt, "avionics_wh", "battery"),
        esc_current=_optional(d.get("esc", {}), "current_a", "esc"),
        battery_mass=_positive(_num(batt, "mass_kg", "battery"), "battery.mass_kg"),
        battery_resistance=None if "resistance_mohm" not in batt else _positive(_num(batt, "resistance_mohm", "battery"), "battery.resistance_mohm") * 1e-3,
        battery_capacity=None if "capacity_mah" not in batt else _positive(_num(batt, "capacity_mah", "battery"), "battery.capacity_mah") * 1e-3,
        battery_position=_vec(batt, "position_m", "battery"),
        battery_size=battery_size,
        mass_min=_positive(_num(mass, "min_kg", "mass"), "mass.min_kg"),
        mass_max=_positive(_num(mass, "max_kg", "mass"), "mass.max_kg"),
        arm_mass=_num(mass, "arm_kg", "mass"),
        body_size=body_size,
        payload_position=_vec(mass, "payload_position_m", "mass"),
        payload_size=_vec(mass, "payload_size_m", "mass"),
        frame_class=frame_class, frame_type=frame_type,
        inertia=_vec(mass, "inertia_kgm2", "mass") if "inertia_kgm2" in mass else None,
        bending_hz=None if "bending_hz" not in mass else _between(_num(mass, "bending_hz", "mass"), "mass.bending_hz", 5.0, 400.0),
        wings=wings, **aero, surfaces=surfaces, vtol=vtol, heli=heli,
        vanes=vanes, yaw_servo=yaw_servo, tilt=tilt, controller=controller, estimated=tuple(estimated),
        propulsion_given=propulsion_given, **_parse_site(d, bool(rotors) and heli is None),
    )
    _validate_spec(spec, frame)
    given_height = any(abs(float(r.position[2])) > 1e-9 for r in spec.rotors)  # motors[].position_m with a height
    fixed_motors = spec.vtol is not None and spec.vtol.kind == "tailsitter" and spec.tilt is None  # physics.bicopter_tilts
    if spec.frame_class == 10 and not fixed_motors and (not given_height or (spec.tilt is not None and spec.tilt.cg_below_rotors_m is not None)):
        spec = _place_bicopter_rotors(spec)
    return spec


BICOPTER_CG_BELOW = 0.08  # m, the CG depth below the rotors of a Bicopter without tilt.cg_below_rotors_m (physics.warnings says so)


def _place_bicopter_rotors(spec: Spec) -> Spec:
    """Put the rotors of a Bicopter tilt.cg_below_rotors_m above the CG at minimum mass. The tilt makes a pitch moment only
    through this height: the model and the SITL plant both use the rotor positions."""
    from dataclasses import replace

    from .physics import mass_properties

    depth = spec.tilt.cg_below_rotors_m if spec.tilt is not None and spec.tilt.cg_below_rotors_m is not None else BICOPTER_CG_BELOW
    for _ in range(4):  # the motors move with the rotors, so the CG moves a little
        cg = mass_properties(replace(spec, inertia=None), 0.0)[1]  # the CG only: a measured inertia is checked against the final geometry
        rotors = [replace(r, position=np.array([r.position[0], r.position[1], cg[2] - depth])) for r in spec.rotors]
        spec = replace(spec, rotors=rotors)
    return spec
