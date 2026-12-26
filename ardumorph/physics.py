"""Layer 1: first-principles model of the airframe.

Inertia, mixer factors, propulsion operating points, filter seeds and the
dimensionless morphology invariants. Formulas are in docs/method.md.
"""

import itertools
import math
import re
from dataclasses import dataclass, replace

import numpy as np

from .spec import CHEMISTRIES, NON_MATRIX_FRAMES, STANDARD_FRAMES, Spec, SpecError, motor_channels, wing_axes

G = 9.80665
RHO = 1.225
LOOP_HZ = 400.0
SPIN_MIN, SPIN_MAX = 0.15, 0.95  # MOT_SPIN_MIN, MOT_SPIN_MAX (ArduPilot defaults, exported)
HOVER_MIN, HOVER_MAX = 0.125, 0.6875  # firmware limits of MOT_THST_HOVER


def vertical_gains(hover: float) -> tuple:
    """MOT_THST_HOVER, PSC_D_ACC_P and PSC_D_ACC_I for a hover throttle: the firmware default ratio of the two gains to the hover throttle."""
    hover = min(max(hover, HOVER_MIN), HOVER_MAX)  # the firmware limits MOT_THST_HOVER the same way; the report says so
    return hover, 0.1 * hover, 0.2 * hover
COAX_LOWER_THRUST = 0.70  # thrust of a rotor in the wake of the rotor above it
# The three propulsion constants are a fit to 182 published static tests of 86 motors, 3.6 to 34 inch propellers.
# Median thrust error 10 %; propellers of 6 inch and less read about 25 % high. prop.thrust_max_n removes the error.
FIGURE_OF_MERIT = 0.75
CT_COEF = 0.22  # static C_T = CT_COEF * pitch/diameter * (blades/2)^0.8
DRIVE_RESISTANCE = 3.0  # hot winding + ESC + wiring, as a multiple of the motor resistance (bench value, no battery sag)
GYRO_FILTER_MIN, GYRO_FILTER_MAX = 20.0, 256.0  # Hz, firmware range of INS_GYRO_FILTER
FLEX_HZ_M = 15.0  # first arm bending mode of a soft frame = value / arm length; a stiff frame has twice this
FLTT_MAX = (100.0, 100.0, 50.0)  # upper range of ATC_RAT_x_FLTT for roll, pitch, yaw


@dataclass
class Propulsion:
    """One motor and propeller at full battery voltage."""

    k_t: float  # N per (rad/s)^2
    k_q: float  # N m per (rad/s)^2
    volts: float
    kv: float  # rad/s per V
    resistance: float
    no_load_current: float
    rotor_inertia: float  # kg m^2
    expo: float = 0.0
    pitch: float = 0.0  # m, propeller pitch (for heterogeneous rotors)

    def omega(self, duty):
        """Steady rotor speed (rad/s) for an ESC duty of 0 to 1."""
        a = self.resistance * self.kv * self.k_q
        c = np.maximum(np.asarray(duty, dtype=float) * self.volts - self.resistance * self.no_load_current, 0.0)
        return (-1 / self.kv + np.sqrt(1 / self.kv**2 + 4 * a * c)) / (2 * a)

    def duty(self, thrust_fraction):
        """ArduPilot thrust linearization: thrust demand 0 to 1 -> actuator 0 to 1."""
        x = np.clip(thrust_fraction, 0.0, 1.0)
        e = self.expo
        f = x if e == 0 else ((e - 1) + np.sqrt((1 - e) ** 2 + 4 * e * x)) / (2 * e)
        return SPIN_MIN + (SPIN_MAX - SPIN_MIN) * f

    def thrust(self, thrust_fraction):
        return self.k_t * self.omega(self.duty(thrust_fraction)) ** 2

    def tau(self, omega):
        """Time constant (s) of rotor speed, and so of thrust, about a steady speed."""
        return self.rotor_inertia / (1 / (self.kv**2 * self.resistance) + 2 * self.k_q * omega)


@dataclass
class MassCase:
    mass: float
    cg: np.ndarray
    inertia: np.ndarray  # Ixx, Iyy, Izz about the CG
    hover: float  # thrust demand (0 to 1) in hover = throttle
    hover_hz: float  # rotor rotation frequency in hover
    tau_m: float  # thrust time constant in hover
    tau_z: float  # yaw torque lead from rotor inertia
    ka: np.ndarray  # rad/s^2 per unit of roll, pitch, yaw command
    sat: np.ndarray  # command available in hover before a motor saturates
    twr: float
    invariants: np.ndarray  # 7 dimensionless values, paper Eq. 1 to 3
    tau_axes: np.ndarray | None = None  # per-axis actuator lag (s) when axes differ (e.g. tricopter yaw servo, heli)
    damping: np.ndarray | None = None  # per-axis natural rate damping (1/s)
    ff: np.ndarray | None = None  # per-axis rate feedforward gain
    tau_flap: np.ndarray | None = None  # per-axis blade flapping lag (s) of a helicopter, inside tau_axes (sim.Plant)
    demand: np.ndarray | None = None  # thrust demand of each motor (0 to 1) in a level hover, with the trim for the CG (_level_hover). None: no motors
    correction: float = 1.0  # the air density ratio by which the firmware divides the throttle; 1 in the sea-level model of the tuner

    @property
    def learned_hover(self) -> float:
        """MOT_THST_HOVER in flight: the hover throttle before the density correction."""
        return self.hover * self.correction


@dataclass
class Vehicle:
    spec: Spec
    prop: Propulsion
    factors: np.ndarray  # N x 4: roll, pitch, yaw, throttle (ArduPilot normalization)
    derate: np.ndarray  # N
    arm_length: float
    gyro_filter_hz: float
    min: MassCase
    max: MassCase
    props: list[Propulsion] | None = None
    dt: float = 1 / LOOP_HZ

    def at_payload(self, fraction: float) -> MassCase:
        """The mass case with a fraction (0 to 1) of the full payload."""
        payload = fraction * (self.spec.mass_max - self.spec.mass_min)
        if self.spec.heli is not None:
            return _heli_mass_case(self.spec, payload, self.gyro_filter_hz, self.dt)
        if self.spec.wings and not self.spec.rotors:
            return _fixed_wing_mass_case(self.spec, payload, self.gyro_filter_hz, self.dt)
        if self.spec.frame_class in (7, 8, 9, 10):
            return _non_matrix_mass_case(self.spec, self.prop, self.factors, self.derate, payload, self.gyro_filter_hz, self.props, self.dt)
        return _mass_case(self.spec, self.prop, self.factors, self.derate, payload, self.gyro_filter_hz, self.props, self.dt)

    def demand(self, command, throttle):
        """Thrust demand of each motor for the mixer command (roll, pitch, yaw) and throttle."""
        return throttle * self.factors[:, 3] + self.factors[:, :3] @ command

    def target_filter_hz(self):
        """ATC_RAT_x_FLTT for roll, pitch, yaw: half of the gyro filter, inside the parameter range."""
        cap = (50.0, 50.0, 50.0) if self.spec.heli is not None else FLTT_MAX
        return [max(5.0, min(self.gyro_filter_hz / 2, hi)) for hi in cap]


def propulsion(spec: Spec) -> Propulsion:
    d = spec.prop_diameter
    volts = spec.cells * spec.cell_v_max
    kv = spec.kv * 2 * np.pi / 60
    # blades as rods about the hub, mass biased to the root; bell as a thin ring
    rotor_inertia = 0.6 * spec.prop_mass * d**2 / 12 + 0.4 * spec.motor_mass * (spec.stator_diameter / 2 + 0.003) ** 2

    c_t = CT_COEF * (spec.prop_pitch / d) * (spec.prop_blades / 2) ** 0.8
    c_p = c_t**1.5 / (FIGURE_OF_MERIT * np.sqrt(np.pi / 2))
    k_t = c_t * RHO * d**4 / (2 * np.pi) ** 2
    k_q = c_p * RHO * d**5 / (2 * np.pi) ** 3 * spec.torque_scale
    prop = Propulsion(k_t, k_q, volts, kv, DRIVE_RESISTANCE * spec.resistance, spec.no_load_current, rotor_inertia, pitch=spec.prop_pitch)
    if float(prop.omega(1.0)) <= 0:
        raise SpecError("the battery voltage cannot overcome motor.resistance_ohm and motor.no_load_current_a. Check these two values and the number of cells")
    if spec.thrust_max is not None:
        # calibrate thrust to the measured full-throttle value; the shaft load stays as modelled
        scale = spec.thrust_max / (prop.k_t * prop.omega(1.0) ** 2)
        plain = replace(prop, k_q=k_q / spec.torque_scale)  # a measured torque changes the speed of the model: it is no sign of a wrong unit
        ratio = spec.thrust_max / float(plain.k_t * plain.omega(1.0) ** 2)
        if max(scale, ratio) < 0.5 or scale > 2.0:
            raise SpecError(f"prop.thrust_max_n = {spec.thrust_max} N is {ratio if scale < 0.5 else scale:.2f} times the model value; check the motor, propeller and battery data")
        prop.k_t *= scale

    # MOT_THST_EXPO: the value that makes thrust most linear in thrust demand
    x = np.linspace(0, 1, 101)

    def nonlinearity(e):
        prop.expo = e
        t = prop.thrust(x)
        return np.abs(t - (t[0] + (t[-1] - t[0]) * x)).max()

    prop.expo = min(np.arange(0.0, 0.96, 0.01), key=nonlinearity)
    prop.k_t *= spec.air
    prop.k_q *= spec.air
    return prop


def _rotor_props(spec: Spec, base_prop: Propulsion) -> list[Propulsion] | None:
    """Per-rotor Propulsion list when any [[motors]] table overrides motor/prop fields, else None."""
    fields = ("kv", "resistance", "no_load_current", "motor_mass", "stator_diameter",
              "prop_diameter", "prop_pitch", "prop_blades", "prop_mass", "thrust_max")
    if not any(getattr(r, f) is not None for r in spec.rotors for f in fields):
        return None
    out = []
    for i, r in enumerate(spec.rotors):
        if all(getattr(r, f) is None for f in fields):
            out.append(base_prop)
            continue
        sub = replace(spec, **{f: getattr(r, f) if getattr(r, f) is not None else getattr(spec, f) for f in fields})
        if r.thrust_max is None and any(getattr(r, f) is not None for f in fields if f != "thrust_max"):
            sub = replace(sub, thrust_max=None)  # prop.thrust_max_n is measured for the base motor and propeller, not this one
        ratio = sub.prop_pitch / sub.prop_diameter
        if not 0.25 <= ratio <= 1.0:
            raise SpecError(f"motors[{i}].pitch_in / motors[{i}].diameter_in = {ratio:.2f} is outside the model range 0.25 to 1.0")
        try:
            p = propulsion(sub)
        except SpecError as e:  # the fields of this motor, not of the main one
            raise SpecError(re.sub(r"\b(motor|prop)\.", f"motors[{i}].", str(e))) from None
        p.expo = base_prop.expo
        out.append(p)
    return out


def _box_inertia(mass, size):
    a, b, c = size
    return mass / 12 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])


def _shift(mass, r):
    return mass * (r @ r * np.eye(3) - np.outer(r, r))


def _combine(parts):
    mass = sum(p[0] for p in parts)
    cg = sum(p[0] * p[1] for p in parts) / mass
    return mass, cg, sum(p[2] + _shift(p[0], p[1] - cg) for p in parts)


# Roll, pitch, yaw radius of gyration over the rotor diameter: X-Cell .60, 8.2 kg, 1.55 m, 0.18 / 0.34 / 0.28 kg m^2 (arXiv 0804.3895)
HELI_GYRATION = np.array([0.0956, 0.1314, 0.1192])


def mass_properties(spec: Spec, payload: float):
    """Mass, CG and inertia tensor about the CG, with a payload mass (kg)."""
    from . import aero

    n = len(spec.rotors)
    rotor_mass = sum((r.motor_mass or spec.motor_mass) + (r.prop_mass or spec.prop_mass) for r in spec.rotors)
    if spec.heli is not None:
        rotor_mass = spec.heli.blades * spec.heli.blade_mass * (2 if spec.heli.dual_separation else 1)
    body = spec.mass_min - rotor_mass - n * spec.arm_mass - spec.battery_mass - sum(w.mass for w in spec.wings)
    if body <= 0:
        source = {"motor.mass_kg": "motor.stator_diameter_mm and motor.stator_height_mm", "prop.mass_kg": "prop.diameter_in"}
        rotors = [("motor.mass_kg", spec.motor_mass), ("prop.mass_kg", spec.prop_mass)] if n else []  # else the masses are not from the user
        for name, mass in (*rotors, ("mass.arm_kg", spec.arm_mass), ("battery.mass_kg", spec.battery_mass),
                           *((f"wings[{i}].mass_kg", w.mass) for i, w in enumerate(spec.wings))):
            if mass >= spec.mass_min:
                name = f"the estimate from {source[name]}" if name in spec.estimated and name in source else name
                raise SpecError(f"{name} ({mass:.4g} kg) must be less than mass.min_kg ({spec.mass_min:.4g} kg). Give the takeoff weight with all the parts and no payload")
        raise SpecError(f"mass.min_kg is less than motors + props + arms + battery + wings by {-body:.3f} kg. Give the takeoff weight with all the parts and no payload, or correct the part weights")
    # (mass, centre, inertia about own centre)
    parts = [(body, np.zeros(3), _box_inertia(body, spec.body_size)),
             (spec.battery_mass, spec.battery_position, _box_inertia(spec.battery_mass, spec.battery_size))]
    for wing in spec.wings:  # a thin plate: chord, span, normal
        chord = wing.area / wing.span
        along, normal = wing_axes(wing)
        cd, sd = math.cos(wing.dihedral), math.sin(wing.dihedral)
        c, s = math.cos(wing.incidence), math.sin(wing.incidence)
        normal_0 = np.array([-s, 0.0, -c])
        mirrored = aero._centered(float(wing.position[1]), float(wing.dihedral))
        span_dir = cd * np.array([0.0, 1.0, 0.0]) + sd * normal_0 if wing.dihedral else np.array([0.0, 1.0, 0.0])
        if mirrored and (wing.dihedral or wing.sweep):
            # two halves from the root, as in aero.py: a centered wing with dihedral has both tips up, and the sweep moves
            # each point aft by |y| tan(sweep). A half is a parallelogram: its spread along e (span and sweep) and the chord.
            for side in (1.0, -1.0):
                e = cd * np.array([0.0, side, 0.0]) + sd * normal_0 - math.tan(wing.sweep) * along
                spread = (0.5 * wing.span) ** 2 / 12 * np.outer(e, e) + chord**2 / 12 * np.outer(along, along)
                parts.append((0.5 * wing.mass, wing.position + 0.25 * wing.span * e, 0.5 * wing.mass * (np.trace(spread) * np.eye(3) - spread)))
            continue
        if wing.sweep:  # a vertical fin or an offset panel: one parallelogram, swept aft from its root to its tip
            e = span_dir - aero._tip_sign(float(wing.position[1]), float(wing.dihedral)) * math.tan(wing.sweep) * along
            spread = wing.span**2 / 12 * np.outer(e, e) + chord**2 / 12 * np.outer(along, along)
            parts.append((wing.mass, wing.position, wing.mass * (np.trace(spread) * np.eye(3) - spread)))
            continue
        axes = np.column_stack([along, span_dir, normal])
        plate = wing.mass / 12 * np.diag([wing.span**2, chord**2, wing.span**2 + chord**2])
        parts.append((wing.mass, wing.position, axes @ plate @ axes.T))
    for r in spec.rotors:
        rm = (r.motor_mass or spec.motor_mass) + (r.prop_mass or spec.prop_mass)
        parts.append((rm, r.position, np.zeros((3, 3))))
        arm = r.position
        parts.append((spec.arm_mass, arm / 2, spec.arm_mass / 12 * (arm @ arm * np.eye(3) - np.outer(arm, arm))))
    if spec.heli is not None:
        h = spec.heli
        rr = h.rotor_diameter / 2
        if h.dual_separation:
            for sx in (h.dual_separation / 2, -h.dual_separation / 2):
                parts.append((h.blades * h.blade_mass, np.array([sx, 0.0, -h.rotor_height]),
                              np.diag([0.25 * h.blades * h.blade_mass * rr**2, 0.25 * h.blades * h.blade_mass * rr**2, 0.5 * h.blades * h.blade_mass * rr**2])))
        else:
            parts.append((h.blades * h.blade_mass, np.array([0.0, 0.0, -h.rotor_height]),
                          np.diag([0.25 * h.blades * h.blade_mass * rr**2, 0.25 * h.blades * h.blade_mass * rr**2, 0.5 * h.blades * h.blade_mass * rr**2])))
        if not h.dual_separation:  # a box has no tail boom: 0.6 of the pitch inertia of a real helicopter
            mass, cg, _ = _combine(parts)
            parts = [(mass, cg, mass * np.diag((HELI_GYRATION * h.rotor_diameter) ** 2))]
    if spec.inertia is not None:  # measured: scale the tensor of the vehicle without payload
        mass, cg, inertia = _combine(parts)
        ratio = spec.inertia / np.diag(inertia)
        if ratio.min() < 0.5 or ratio.max() > 2:  # a wrong unit gives dangerous gains
            raise SpecError("mass.inertia_kgm2 is " + ", ".join(f"{x:.2g}" for x in ratio) + " times the model value; it must be 0.5 to 2. Check the order (roll, pitch, yaw) and the unit, or remove the value: the model then estimates it")
        scale = np.sqrt(ratio)
        parts = [(mass, cg, inertia * np.outer(scale, scale))]
    if payload > 0:
        parts.append((payload, spec.payload_position, _box_inertia(payload, spec.payload_size)))
    return _combine(parts)


def effectiveness(spec: Spec, prop: Propulsion, cg, derate, props=None):
    """B (4 x N): roll, pitch, yaw moment (N m) and vertical force (N) per newton of rotor thrust."""
    cols = []
    for i, (r, d) in enumerate(zip(spec.rotors, derate)):
        pr = prop if props is None else props[i]
        kappa = pr.k_q / pr.k_t  # reaction torque per newton of thrust
        # the derate is on thrust only: a rotor in a wake takes the same shaft torque
        moment = d * np.cross(r.position - cg, r.axis) - r.spin * kappa * r.axis
        cols.append(np.append(moment, -d * r.axis[2]))
    return np.array(cols).T


_LAYOUT = "Check the motor positions, the spin directions and the thrust directions"  # the next step in an error message
_STRONGER = "Use less weight, a larger propeller, more cells or a stronger motor"


YAW_REFUSED, YAW_WEAK = 0.15, 0.5  # independent_yaw. A quad10 with 0.12 (SITL): 21 deg of pitch error at takeoff, with 0.21: 11 deg, with 1: 4 deg


def independent_yaw(b: np.ndarray) -> tuple[float, str]:
    """(the part of the yaw row of B that roll, pitch and thrust cannot make: 0 to 1, the row that is most like yaw)."""
    rows = b[[0, 1, 3]] / np.maximum(np.linalg.norm(b[[0, 1, 3]], axis=1), 1e-12)[:, None]
    yaw = b[2] / max(np.linalg.norm(b[2]), 1e-12)
    share = np.linalg.lstsq(rows.T, yaw, rcond=None)[0]
    return float(np.linalg.norm(yaw - share @ rows)), ("roll", "pitch", "thrust")[int(np.argmax(np.abs(share)))]


def _spin_swap(b: np.ndarray, other: np.ndarray) -> str:
    """The fewest motors that must turn the other way for an independent yaw, or "". other: B with each motor in the other direction."""
    best, n = (0.0, ()), b.shape[1]
    for count in range(1, n // 2 + 1):
        for swap in itertools.combinations(range(n), count):
            part = independent_yaw(np.where(np.isin(np.arange(n), swap), other, b))[0]
            if part > 1.1 * best[0]:  # one more motor must be worth it
                best = (part, swap)
    names = [str(i + 1) for i in best[1]]
    return "" if best[0] < YAW_WEAK else f"Swap the spin direction of motor{'s' if len(names) > 1 else ''} {', '.join(names[:-1])}{' and ' if len(names) > 1 else ''}{names[-1]}"


def _motor_yaw(spec: Spec, b: np.ndarray) -> float:
    """independent_yaw of the motors, or 1 when servos or vanes make the yaw."""
    vectored = spec.vtol is not None and spec.vtol.kind == "tiltrotor" and spec.vtol.tilt_type == 2
    if len(spec.rotors) < 4 or spec.frame_class in NON_MATRIX_FRAMES or vectored:
        return 1.0
    if np.linalg.matrix_rank(b[[0, 1, 3]], tol=1e-3 * np.linalg.norm(b[3])) < 3:  # no roll or no pitch: mixer_factors refuses the layout
        return 1.0
    return independent_yaw(b)[0]


def _weak_yaw(spec: Spec, prop: Propulsion, cg, derate, props=None) -> str:
    """What is wrong with a motor layout that has a weak independent yaw, and what to do."""
    b = effectiveness(spec, prop, cg, derate, props)
    part, axis = independent_yaw(b)
    why = "most of the motors turn the same way" if axis == "thrust" else "the motors at one end or on one side turn the same way"
    swap = _spin_swap(b, effectiveness(replace(spec, rotors=[replace(r, spin=-r.spin) for r in spec.rotors]), prop, cg, derate, props))
    return (f"yaw and {axis} need almost the same motor pattern, because {why}. Only {100 * part:.0f} % of the yaw torque of the "
            f"motors is independent of roll, pitch and thrust (a normal X has 100 %). {swap or _LAYOUT}")


def _washed(spec: Spec) -> bool:
    """True for a tailsitter with control surfaces: in the propeller wash they also make yaw in a hover (_with_wash)."""
    return bool(spec.surfaces) and spec.vtol is not None and spec.vtol.kind == "tailsitter"


def _yaw_part(vehicle: Vehicle) -> float:
    """The part of the hover yaw that is independent of roll, pitch and thrust: that of the motors (_motor_yaw), and all of the elevons."""
    spec, case = vehicle.spec, vehicle.min
    part = _motor_yaw(spec, effectiveness(spec, vehicle.prop, case.cg, vehicle.derate, vehicle.props))
    if part >= YAW_WEAK or not _washed(spec):
        return part
    from . import fixedwing

    add, _ = fixedwing.hover_wash(spec, _thrust_vec(vehicle.prop, vehicle.props, case.demand) * vehicle.derate, case.cg, case.inertia)
    elevons = float(np.clip(add[2] / case.ka[2], 0.0, 1.0))
    return elevons + (1.0 - elevons) * part


def _coax_derate(spec: Spec):
    """A rotor directly below another rotor makes less thrust."""
    derate = np.ones(len(spec.rotors))
    for i, a in enumerate(spec.rotors):
        di = a.prop_diameter or spec.prop_diameter
        for b in spec.rotors:
            below = a.position[2] > b.position[2] + 1e-6
            if below and np.linalg.norm(a.position[:2] - b.position[:2]) < 0.25 * di:
                derate[i] = COAX_LOWER_THRUST
    return derate


def mixer_factors(spec: Spec, b: np.ndarray):
    """Motor factors in ArduPilot normalization: max |roll, pitch, yaw| = 0.5, max throttle = 1."""
    if spec.frame_class is None:
        if np.linalg.matrix_rank(b) < 4:
            raise SpecError(f"the motor layout cannot control roll, pitch, yaw and thrust independently. {_LAYOUT}")
        f = np.linalg.pinv(b)  # column j = thrust pattern for unit demand on axis j
        f[:, :3] *= 0.5 / np.abs(f[:, :3]).max(axis=0)
        f[:, 3] /= f[:, 3].max()
        if f[:, 3].min() <= 0:
            raise SpecError(f"the motor layout needs negative thrust on a motor to hover. {_LAYOUT}")
        return f

    if spec.frame_class == 7:  # Tricopter (AP_MotorsTri): fixed symmetric roll/pitch factors and equal throttle 1.0
        if len(spec.rotors) != 3:
            raise SpecError("frame class 7 (tricopter) needs 3 motors")
        p_sign = -1.0 if spec.frame_type == 6 else 1.0  # PLUSREV sets _pitch_reversed = true in AP_MotorsTri
        f = np.array([
            [-0.5, 0.5 * p_sign, 0.0, 1.0],
            [0.5, 0.5 * p_sign, 0.0, 1.0],
            [0.0, -0.5 * p_sign, 0.0, 1.0],
        ], dtype=float)
        for i, (row, fw) in enumerate(zip(b[:2].T, f[:, :2])):
            for axis, name in enumerate(("roll", "pitch")):
                if abs(fw[axis]) > 0.1 and row[axis] * fw[axis] <= 0:
                    raise SpecError(f"motors[{i}] does not match frame class 7 (tricopter): wrong {name} direction")
        return f

    if spec.frame_class in (8, 9):  # SingleCopter: thrust only; CoaxCopter: thrust + differential motor-torque yaw
        n = len(spec.rotors)
        f = np.zeros((n, 4))
        if spec.frame_class == 9:
            f[:, 2] = np.sign(b[2]) * 0.5
            if np.any(f[:, 2] == 0) or f[0, 2] * f[1, 2] >= 0:
                raise SpecError("coaxcopter motors must spin in opposite directions")
        f[:, 3] = 1.0
        return f

    if spec.frame_class == 10:  # Bicopter: roll from differential thrust, thrust collective
        if len(spec.rotors) != 2:
            raise SpecError("frame class 10 (bicopter) needs 2 motors")
        f = np.zeros((2, 4))
        f[:, 0] = np.sign(b[0]) * 0.5
        f[:, 3] = 1.0
        if np.any(f[:, 0] == 0) or f[0, 0] * f[1, 0] >= 0:
            raise SpecError("bicopter motors must be on opposite sides of the roll axis")
        return f

    key = (spec.frame_class, spec.frame_type)
    if key not in STANDARD_FRAMES:
        raise SpecError(f"frame class/type {key} is not supported; remove [frame] to use the scripting mixer")
    table = STANDARD_FRAMES[key]
    if len(table) != len(spec.rotors):
        raise SpecError(f"frame class/type {key} has {len(table)} motors, the spec has {len(spec.rotors)}. Correct the frame, or give one motor for each motor of the frame")
    f = np.array([[rf, pf, yf, sc] for rf, pf, yf, _, _, _, sc in table], dtype=float)
    f[:, :3] *= 0.5 / np.abs(f[:, :3]).max(axis=0)
    f[:, 3] /= f[:, 3].max()
    # the motors in the spec must be in the firmware order of this frame
    for i, (row, fw) in enumerate(zip(b[:3].T, f[:, :3])):
        for axis, name in enumerate(("roll", "pitch", "yaw")):
            if abs(fw[axis]) > 0.1 and row[axis] * fw[axis] <= 0:
                raise SpecError(f"motors[{i}] does not match frame class/type {key}: wrong {name} direction")
    return f


def headroom(factors, demand):
    """Roll, pitch and yaw command available before a motor saturates, from the thrust demand of each motor."""
    return (np.minimum(demand, 1 - demand)[:, None] / np.maximum(np.abs(factors[:, :3]), 1e-9)).min(axis=0)


def _thrust_vec(prop, props, x):
    if props is None:
        return prop.thrust(x)
    return np.array([pr.thrust(xi) for pr, xi in zip(props, x)])


def _level_hover(spec: Spec, prop: Propulsion, props, b: np.ndarray, factors: np.ndarray, mass: float) -> tuple[np.ndarray, np.ndarray]:
    """(command, demand) of a level hover with the CG where it is: the lift carries the weight without a moment. command: roll, pitch, yaw,
    throttle. demand: of each motor. Outside 0 to 1, the motor cannot give it and there is no hover: the thrust curve goes on as a line."""
    # the axes that differential thrust holds: a servo or vanes hold the others
    axes = {7: [0, 1], 8: [], 9: [], 10: [0]}.get(spec.frame_class, [0, 1, 2])
    if spec.vtol is not None and spec.vtol.kind == "tiltrotor" and spec.vtol.tilt_type == 2:
        axes = [a for a in axes if a != 2]
    axes = [a for a in axes if np.abs(factors[:, a]).max() > 1e-6] + [3]
    f, target, command, h = factors[:, axes], np.append(np.zeros(len(axes) - 1), mass * G), np.zeros(4), 1e-3
    x = np.full(len(factors), 0.5)
    for _ in range(12):  # Newton: the thrust is almost linear in the demand
        x0 = np.clip(x, h, 1 - h)
        thrust = _thrust_vec(prop, props, x0) * np.ones(len(x0))
        slope = (_thrust_vec(prop, props, x0 + h) - _thrust_vec(prop, props, x0 - h)) / (2 * h) * np.ones(len(x0))
        command[axes] = np.linalg.lstsq(b[axes] @ (slope[:, None] * f), target - b[axes] @ (thrust - slope * x0), rcond=None)[0]
        x, last = factors @ command, x
        if np.abs(x - last).max() < 1e-12:
            break
    return command, x


def _thrust_ratio(prop: Propulsion, props, x: np.ndarray) -> float:
    """Thrust to weight in a level attitude: all thrusts of the hover demand x go up together until the first motor is at its full thrust."""
    full, hover = (_thrust_vec(prop, props, d) * np.ones(len(x)) for d in (np.ones(len(x)), np.clip(x, 0.0, 1.0)))
    return float((full / hover).min())


def _balance(vehicle: Vehicle, case: MassCase) -> tuple[float, float, str]:
    """The largest motor demand in hover, that demand / the mean, and where the CG is. The demand is infinite when the CG is outside the motors."""
    demand = case.demand
    lift = effectiveness(vehicle.spec, vehicle.prop, case.cg, vehicle.derate, vehicle.props)[3] * _thrust_vec(
        vehicle.prop, vehicle.props, np.ones(len(demand)))  # equal output of all motors: the throttle factors of the Lua mixer follow the CG
    x, y = case.cg[:2] - lift @ np.array([r.position[:2] for r in vehicle.spec.rotors]) / lift.sum()
    offsets = [(abs(x), "forward" if x > 0 else "aft"), (abs(y), "to the right" if y > 0 else "to the left")]
    named = [o for o in offsets if o[0] > 0.005] or [max(offsets)]
    # a motor that must push down: no level hover, as with a motor above its full thrust
    return (math.inf if demand.min() <= 0 else float(demand.max()), float(demand.max() / demand.mean()),
            f"{' and '.join(f'{1000 * m:.0f} mm {side}' for m, side in named)} of the centre of the motors at {case.mass:.2f} kg")


def motor_constant(kv: float, resistance: float, mass: float) -> float:
    """Torque squared per watt of winding heat, over the motor mass squared: almost the same for small and large motors. kv: rad/s per V."""
    return 1 / (kv**2 * resistance * mass**2)


def rotor_omegas(vehicle: Vehicle, demand) -> np.ndarray:
    """Steady rotor speed (rad/s) for each motor given thrust demand [..., N]."""
    d = np.asarray(demand, dtype=float)
    if vehicle.props is None:
        return np.asarray(vehicle.prop.omega(vehicle.prop.duty(d)), dtype=float)
    return np.stack([pr.omega(pr.duty(d[..., i])) for i, pr in enumerate(vehicle.props)], axis=-1)


def rotor_taus(vehicle: Vehicle, omegas) -> np.ndarray:
    """Rotor speed time constant (s) for each motor at omegas [..., N]."""
    w = np.asarray(omegas, dtype=float)
    if vehicle.props is None:
        return np.asarray(vehicle.prop.tau(w), dtype=float)
    return np.stack([pr.tau(w[..., i]) for i, pr in enumerate(vehicle.props)], axis=-1)


def rotor_tau_zs(vehicle: Vehicle, omegas) -> np.ndarray:
    """Rotor-inertia yaw torque lead (s) for each motor at omegas [..., N]."""
    w = np.maximum(np.asarray(omegas, dtype=float), 1e-6)
    if vehicle.props is None:
        return vehicle.prop.rotor_inertia / (2 * vehicle.prop.k_q * w)
    return np.stack([pr.rotor_inertia / (2 * pr.k_q * w[..., i]) for i, pr in enumerate(vehicle.props)], axis=-1)


def hover_frequencies(vehicle: Vehicle) -> np.ndarray:
    """Per-motor hover rotation frequency (Hz) at minimum mass."""
    return rotor_omegas(vehicle, vehicle.min.demand) / (2 * math.pi)


def _rotor_dynamics(spec: Spec, prop: Propulsion, props, x: np.ndarray, b: np.ndarray, slope: np.ndarray, factors: np.ndarray):
    """Mean hover omega, scalar tau_m/tau_z, and authority-weighted per-axis tau_axes."""
    if props is None and not any(r.tau_motor is not None for r in spec.rotors):
        omega = float(np.mean(prop.omega(prop.duty(x))))
        tau_m = float(prop.tau(omega))
        tau_z = prop.rotor_inertia / (2 * prop.k_q * omega)
        return omega, tau_m, tau_z, None
    plist = [prop] * len(spec.rotors) if props is None else props
    omegas = np.array([float(pr.omega(pr.duty(xi))) for pr, xi in zip(plist, x)])
    taus = np.array([float(pr.tau(w)) for pr, w in zip(plist, omegas)])  # a rotor with its own tau_s: analyze sets its inertia
    tau_zs = np.array([pr.rotor_inertia / (2 * pr.k_q * w) for pr, w in zip(plist, omegas)])
    tau_m = float(np.mean(taus))
    tau_axes = np.full(3, tau_m)
    for a in range(3):
        w = np.abs(b[a] * slope * factors[:, a])
        if w.sum() > 0:
            tau_axes[a] = float((w @ taus) / w.sum())
    distinct = float(tau_axes.max() - tau_axes.min()) > 1e-4 or any(r.tau_motor is not None for r in spec.rotors)
    return float(np.mean(omegas)), tau_m, float(np.mean(tau_zs)), (tau_axes if distinct else None)


def _vectored_yaw(spec: Spec, t_hover: np.ndarray, cg: np.ndarray, j: np.ndarray) -> tuple[float, float]:
    """Vectored-yaw acceleration ka_y (rad/s^2) and tilt-servo lag (s) for tilt_type == 2."""
    vt = spec.vtol
    max_rad = math.radians(vt.tilt_yaw_angle_deg if vt.tilt_yaw_angle_deg is not None else 30.0)
    channels = motor_channels(spec.frame_class, len(spec.rotors))
    tilt_idx = [i for i, ch in enumerate(channels) if vt.tilt_mask & (1 << ch)]
    ka_y = sum(float(t_hover[i]) * max_rad * abs(float(spec.rotors[i].position[1] - cg[1])) for i in tilt_idx) / j[2]
    return ka_y, vt.tilt_tau


def _with_wash(spec, t_hover, cg, j, ka, tau_axes, tau_m, tau_z):
    """Authority and lag with the control surfaces that are in the propeller wash of a tailsitter (fixedwing.hover_wash)."""
    if not (spec.surfaces and spec.vtol is not None and spec.vtol.kind == "tailsitter"):
        return ka, tau_axes, tau_z
    from . import fixedwing

    add, lag = fixedwing.hover_wash(spec, t_hover, cg, j)
    if not add.any():
        return ka, tau_axes, tau_z
    motors = np.full(3, tau_m) if tau_axes is None else tau_axes
    axes = (ka * motors + add * lag) / np.maximum(ka + add, 1e-12)
    # The rotor inertia gives the same torque step as without the surfaces: share of the motors * tau_z / tau stays. With a servo slower than
    # the motors this lead is too large at the crossover: the factor is 1 at most
    return ka + add, axes, tau_z * float(ka[2] / max(ka[2] + add[2], 1e-12) * min(axes[2] / motors[2], 1.0))


def _mass_case(spec, prop, factors, derate, payload, gyro_filter_hz, props=None, dt=1 / LOOP_HZ) -> MassCase:
    mass, cg, inertia = mass_properties(spec, payload)
    b = effectiveness(spec, prop, cg, derate, props)
    _solve_hover_throttle(spec, mass, b[3], factors, prop, props)  # its errors: not sufficient thrust
    command, x = _level_hover(spec, prop, props, b, factors, mass)
    hover, twr = float(command[3]), _thrust_ratio(prop, props, x)
    h = 1e-3
    xc = np.clip(x, h, 1 - h)
    slope = (_thrust_vec(prop, props, xc + h) - _thrust_vec(prop, props, xc - h)) / (2 * h)
    omega, tau_m, tau_z, tau_axes = _rotor_dynamics(spec, prop, props, x, b, slope, factors)
    j = np.diag(inertia)
    ka = np.array([b[a] @ (slope * factors[:, a]) for a in range(3)]) / j
    sat = np.clip(headroom(factors, x), 0.0, 1.0)
    if spec.vtol is not None and spec.vtol.kind == "tiltrotor" and spec.vtol.tilt_type == 2:
        t_hover = _thrust_vec(prop, props, x) * derate
        ka_y, tau_y = _vectored_yaw(spec, t_hover, cg, j)
        ka[2] = ka_y
        tau_axes = np.full(3, tau_m) if tau_axes is None else tau_axes.copy()
        tau_axes[2] = tau_y
        tau_z = 0.0
        sat[2] = 1.0
    ka, tau_axes, tau_z = _with_wash(spec, _thrust_vec(prop, props, x) * derate, cg, j, ka, tau_axes, tau_m, tau_z)
    if np.any(ka <= 0):
        raise SpecError(f"a mixer axis has no control authority. {_LAYOUT}")
    invariants = _invariants(ka, tau_axes if tau_axes is not None else np.full(3, tau_m), j, twr, tau_m, gyro_filter_hz, dt)
    return MassCase(mass, cg, j, hover, omega / (2 * np.pi), tau_m, tau_z, ka, sat, twr, invariants, tau_axes=tau_axes, demand=x, correction=_correction(spec))


def _correction(spec: Spec) -> float:
    return spec.site_correction if spec.air != 1.0 else 1.0


def _solve_hover_throttle(spec: Spec, mass: float, up: np.ndarray, factors: np.ndarray, prop: Propulsion, props) -> tuple[float, float]:
    """Solve hover throttle in [0, 1] and thrust-to-weight ratio for mass. The limit is for the value that the firmware learns (learned_hover)."""
    lift = lambda x: float(up @ _thrust_vec(prop, props, x * factors[:, 3]))
    max_lift, correction = lift(1.0), _correction(spec)
    weight = f"{mass:.2f} kg (mass.{'max' if mass > spec.mass_min + 1e-6 else 'min'}_kg)"
    if max_lift <= mass * G:
        raise SpecError(f"the vehicle cannot lift {weight}: maximum thrust is {max_lift / G:.2f} kg. "
                        + ("Is the weight in kilograms? Check it" if mass * G > 30 * max_lift else _STRONGER))
    lo, hi = 0.0, 1.0
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if lift(mid) < mass * G else (lo, mid)
    hover = 0.5 * (lo + hi)
    if hover * correction > HOVER_MAX:
        raise SpecError(f"hover throttle at {weight} is {hover * correction:.2f}; the firmware limit is {HOVER_MAX}. {_STRONGER}")
    return hover, max_lift / (mass * G)


LEAN_THROTTLE = 0.8  # ArduCopter AC_ATTITUDE_CONTROL_ANGLE_LIMIT_THROTTLE_MAX


def battery_resistance(spec: Spec) -> float:
    """Ohm, internal resistance of the whole pack: battery.resistance_mohm, or an estimate from the cell mass."""
    if spec.battery_resistance is not None:
        return spec.battery_resistance
    return spec.cells * CHEMISTRIES[spec.battery_chemistry][2] / max(spec.battery_mass / spec.cells, 1e-3)


MOTOR_CONSTANT = (0.03, 2.5)  # motor_constant: 271 motors of the catalog, 3 g to 3 kg, have 0.07 to 1.09
UNBALANCED = 1.5  # largest motor demand / mean demand in hover: at most 1.4 on the examples and on 100 random vehicles
USABLE = 0.8  # share of the capacity that a flight uses


def battery_capacity(spec: Spec) -> float:
    """Ah of the pack: battery.capacity_mah, or an estimate from the cell mass."""
    if spec.battery_capacity is not None:
        return spec.battery_capacity
    return CHEMISTRIES[spec.battery_chemistry][3] * spec.battery_mass / spec.cells


@dataclass
class PackEnd:
    """Thrust at the two ends of the battery, with the sag of the internal resistance."""

    twr_full: float  # thrust to weight at full throttle, full pack
    twr_empty: float  # thrust to weight at full throttle, empty pack: the hover voltage under load is battery.cell_v_min
    hover_duty_full: float  # ESC duty in hover, full pack
    hover_duty_empty: float  # ESC duty in hover, empty pack
    lean_full: float  # deg, the largest lean that holds altitude on the full pack (0.8 of the full thrust with sag)
    lean_empty: float  # deg, the same at the end of the pack
    hover_current_full: float  # A from the battery in hover, full pack
    hover_current_empty: float  # A from the battery in hover, empty pack
    full_current: float  # A from the battery at full throttle, full pack
    motor_current_max: float  # A in the largest motor phase current at full throttle, full pack: the ESC must carry it
    hover_loss: float  # W of heat in the hottest motor in hover, full pack (winding, ESC and wiring, and the no-load loss)


def pack_ends(vehicle: Vehicle, case: MassCase) -> PackEnd:
    """Hover and full-throttle thrust of a multirotor at the full and the empty battery, with the internal resistance."""
    spec = vehicle.spec
    plist = [vehicle.prop] * len(spec.rotors) if vehicle.props is None else vehicle.props
    up = effectiveness(spec, vehicle.prop, case.cg, vehicle.derate, vehicle.props)[3]
    level = np.clip(case.demand, 0.0, None) / case.demand.max()  # an unbalanced vehicle: the first motor at its limit sets the full thrust
    resistance, nominal = battery_resistance(spec), spec.cells * spec.cell_v_max
    weight = case.mass * G

    def at(volts, demand):
        """Lift (N) and battery current (A) at a bus voltage and a thrust demand of the motor with the most thrust."""
        props = [replace(pr, volts=pr.volts * volts / nominal) for pr in plist]
        duty = np.array([pr.duty(x) for pr, x in zip(props, demand * level)])
        omega = np.array([float(pr.omega(d)) for pr, d in zip(props, duty)])
        motor = np.array([max((d * pr.volts - w / pr.kv) / pr.resistance, 0.0) for pr, d, w in zip(props, duty, omega)])
        lift = float(up @ np.array([pr.k_t * w * w for pr, w in zip(props, omega)]))
        return lift, float(duty @ motor) + (0.0 if spec.avionics_energy else spec.avionics_power / volts), duty, motor

    def loaded(v_open, demand):
        """Bus voltage under the load of a thrust demand: v = v_open - R * I(v)."""
        floor = 0.3 * v_open  # the sag of the pack stops here
        residual = lambda v: v - max(v_open - resistance * at(v, demand)[1], floor)  # increasing in v: bracket and bisect
        lo, hi = floor, v_open
        f_lo, f_hi = residual(lo), residual(hi)
        if f_hi <= 0.0:
            return hi
        if f_lo >= 0.0:
            return lo
        side = 0
        for _ in range(60):  # regula falsi (Illinois): a few evaluations where a fixed point iteration would take 30
            v = (lo * f_hi - hi * f_lo) / (f_hi - f_lo)
            f = residual(v)
            if abs(f) < 1e-10 * v_open or hi - lo < 1e-12 * v_open:
                break
            if f < 0.0:
                lo, f_lo = v, f
                f_hi, side = (f_hi * 0.5 if side == -1 else f_hi), -1
            else:
                hi, f_hi = v, f
                f_lo, side = (f_lo * 0.5 if side == 1 else f_lo), 1
        return v

    def hover(volts_fn):
        lo, hi = 0.0, 1.0
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if at(volts_fn(mid), mid)[0] < weight else (lo, mid)
        return 0.5 * (lo + hi)

    v_full = nominal
    x_full = hover(lambda x: loaded(v_full, x))
    lift_full = at(loaded(v_full, 1.0), 1.0)[0]
    v_hover_empty = spec.cells * spec.cell_v_min  # the loaded voltage in hover at the end of the flight
    x_empty = hover(lambda x: v_hover_empty)
    v_open_empty = v_hover_empty + resistance * at(v_hover_empty, x_empty)[1]
    lift_empty = at(loaded(v_open_empty, 1.0), 1.0)[0]
    twr_empty = lift_empty / weight
    lean_full, lean_empty = (math.degrees(math.acos(min(weight / (LEAN_THROTTLE * lift), 1.0))) for lift in (lift_full, lift_empty))
    hover_full, hover_empty = at(loaded(v_full, x_full), x_full), at(v_hover_empty, x_empty)
    full = at(loaded(v_full, 1.0), 1.0)
    v_hover = loaded(v_full, x_full)  # the no-load loss is I0 times the back-EMF: the terminal voltage less I R
    loss = max(i * i * pr.resistance + pr.no_load_current * (d * pr.volts * v_hover / nominal - i * pr.resistance)
               for pr, i, d in zip(plist, hover_full[3], hover_full[2]))
    return PackEnd(lift_full / weight, twr_empty, float(hover_full[2].max()), float(hover_empty[2].max()), lean_full, lean_empty,
                   hover_full[1], hover_empty[1], full[1], float(full[3].max()), float(loss))


def hover_minutes(vehicle: Vehicle, case: MassCase, ends: PackEnd | None = None) -> float:
    """Hover time (min) on the usable share of the pack, at the mean of the full and the empty pack current."""
    e = ends or pack_ends(vehicle, case)
    return 60 * USABLE * battery_capacity(vehicle.spec) / (0.5 * (e.hover_current_full + e.hover_current_empty))


def _invariants(ka, tau_axes, j, twr, tau_m, gyro_filter_hz, dt):
    tau_filt = np.sqrt(2) / (2 * np.pi * gyro_filter_hz)
    tau_loop = 1.5 * dt
    return np.array([*(ka * tau_axes**2), j[0] / j[1], j[2] / np.sqrt(j[0] * j[1]), twr, (tau_m + tau_loop + tau_filt) / tau_m])


def _tricopter_case(spec, b, slope, factors, t_hover, x, pitch_trim, cg, j, tau_m, tau_axes=None):
    if float(b[1] @ (slope * factors[:, 1])) <= 0:
        raise SpecError(f"tricopter pitch axis has no control authority. {_LAYOUT}")
    if abs(pitch_trim) > 0.35:
        raise SpecError(
            f"FRAME_CLASS = 7 (AP_MotorsTri) sends equal throttle to all 3 motors and needs {abs(pitch_trim):.2f} "
            "hover pitch trim (> 0.35); shift CG proportionally or remove [frame] to use the FRAME_CLASS = 17 Lua mixer"
        )
    ka_rp = np.array([b[a] @ (slope * factors[:, a]) for a in range(2)]) / j[:2]
    vectored_yaw = spec.vtol is not None and spec.vtol.kind == "tiltrotor" and spec.vtol.tilt_type == 2
    if vectored_yaw:
        ka_y, tau_s = _vectored_yaw(spec, t_hover, cg, j)
    else:
        ys = spec.yaw_servo
        max_rad, tau_s, idx = (ys.max_deflection, ys.tau_servo, ys.motor_index) if ys else (math.radians(30.0), 0.04, 2)
        tail_arm = abs(float(spec.rotors[idx].position[0] - cg[0]))
        ka_y = float(t_hover[idx]) * math.sin(max_rad) * max(tail_arm, 0.05) / j[2]
    sat = np.append(np.clip(headroom(factors, x)[:2], 0.0, 1.0), 1.0)
    tr = tau_axes[0] if tau_axes is not None else tau_m
    tp = tau_axes[1] if tau_axes is not None else tau_m
    return np.array([ka_rp[0], ka_rp[1], ka_y]), np.array([tr, tp, tau_s]), sat, tau_m, 0.0


def _yaw_share(share: float, what: str, keys: str) -> float:
    """The part of the yaw control that holds the torque of the rotor in hover. Above 0.8, not enough is left to control the yaw."""
    if share > 0.8:
        raise SpecError(f"{what} cannot control the yaw: the torque of the rotor needs {100 * share:.0f} % of its travel in hover (the limit is 80 %). Check {keys}")
    return share


def _vane_copter_case(spec, b, slope, factors, t_hover, x, j, tau_m, tau_z_rot):
    vn, d_prop = spec.vanes, spec.prop_diameter
    area = vn.area if vn else 0.35 * d_prop**2
    arm_v = vn.arm if vn else 0.6 * d_prop
    max_deg = vn.max_deflection if vn else math.radians(30.0)
    tau_s = vn.tau_servo if vn else 0.04
    aspect = vn.aspect if vn else 1.5
    # Near-wake slipstream velocity immediately below rotor disk (half of far-wake dynamic pressure)
    v_slip = math.sqrt(max(float(t_hover.sum()), 1e-3) / (RHO * math.pi * (d_prop / 2) ** 2))
    a_v = 2 * math.pi * aspect / (2 + math.sqrt(4 + aspect**2))
    # AP_MotorsSingle and AP_MotorsCoax divide the vane commands by thrust_out_actuator = constrain(throttle, 0.5, 1):
    # in hover one unit of command deflects the vanes max_deg / that throttle
    act = min(max(float(np.max(x)), 0.5), 1.0)
    f_vane = 0.5 * RHO * v_slip**2 * area * a_v * max_deg / act  # the vanes reach max_deg at a command of act
    if spec.frame_class == 9:
        # CoaxCopter (AP_MotorsCoax): vanes control roll/pitch, differential motor torque controls yaw
        ka_y = float(b[2] @ (slope * factors[:, 2])) / j[2]
        room_y = float((np.minimum(x, 1 - x) / np.maximum(np.abs(factors[:, 2]), 1e-9)).min())
        ka = np.array([2 * f_vane * arm_v / j[0], 2 * f_vane * arm_v / j[1], ka_y])
        return ka, np.array([tau_s, tau_s, tau_m]), np.array([act, act, min(room_y, 1.0)]), tau_s, tau_z_rot
    ka = np.array([2 * f_vane * arm_v / j[0], 2 * f_vane * arm_v / j[1], 4 * f_vane * (0.5 * arm_v) / j[2]])
    # the vanes also hold the torque of the one propeller: its reaction moment over the moment of a full command
    share = _yaw_share(abs(float(b[2] @ t_hover)) / (4 * f_vane * act * (0.5 * arm_v)), "The vanes", "vanes.area_m2, vanes.arm_m and vanes.max_deg")
    return ka, np.array([tau_s, tau_s, tau_s]), np.array([act, act, act * (1 - share)]), tau_s, 0.0


def bicopter_tilts(spec) -> bool:
    """True if the two motors have tilt servos. A tailsitter without a [tilt] table has fixed motors: its elevons control the hover."""
    return spec.frame_class == 10 and (spec.tilt is not None or spec.vtol is None or spec.vtol.kind != "tailsitter")


def _bicopter_case(spec, b, slope, factors, t_hover, x, cg, j, tau_m, tau_axes=None):
    tl = spec.tilt
    max_deg, tau_s = (tl.max_deflection, tl.tau_servo) if tl else (math.radians(35.0) if bicopter_tilts(spec) else 0.0, 0.04)
    ka_r = float(b[0] @ (slope * factors[:, 0])) / j[0]
    arm_z = float(cg[2] - np.mean([r.position[2] for r in spec.rotors]))  # spec._place_bicopter_rotors: tilt.cg_below_rotors_m at minimum mass
    arm_y = max(float(np.mean([abs(r.position[1] - cg[1]) for r in spec.rotors])), 0.08)
    ka = np.array([ka_r, float(t_hover.sum()) * max_deg * arm_z / j[1], float(t_hover.sum()) * max_deg * arm_y / j[2]])
    room_r = float((np.minimum(x, 1 - x) / np.maximum(np.abs(factors[:, 0]), 1e-9)).min())
    tr = tau_axes[0] if tau_axes is not None else tau_m
    return ka, np.array([tr, tau_s, tau_s]), np.array([min(room_r, 1.0), 1.0, 1.0]), tau_m, 0.0


def _non_matrix_mass_case(spec, prop, factors, derate, payload, gyro_filter_hz, props=None, dt=1 / LOOP_HZ) -> MassCase:
    """MassCase for Tricopter (7), SingleCopter (8), CoaxCopter (9), Bicopter (10)."""
    mass, cg, inertia = mass_properties(spec, payload)
    b = effectiveness(spec, prop, cg, derate, props)
    _solve_hover_throttle(spec, mass, b[3], factors, prop, props)  # its errors: not sufficient thrust
    command, x = _level_hover(spec, prop, props, b, factors, mass)
    hover, twr = float(command[3]), _thrust_ratio(prop, props, x)
    xc = np.clip(x, 1e-3, 1 - 1e-3)
    slope = (_thrust_vec(prop, props, xc + 1e-3) - _thrust_vec(prop, props, xc - 1e-3)) / 2e-3
    t_hover = _thrust_vec(prop, props, x) * derate
    omega, tau_m, tau_z_rot, dyn_tau_axes = _rotor_dynamics(spec, prop, props, x, b, slope, factors)
    j = np.diag(inertia)
    if spec.frame_class == 7:
        ka, tau_axes, sat, tau_ref, tau_z = _tricopter_case(spec, b, slope, factors, t_hover, x, float(command[1]), cg, j, tau_m, dyn_tau_axes)
    elif spec.frame_class in (8, 9):
        ka, tau_axes, sat, tau_ref, tau_z = _vane_copter_case(spec, b, slope, factors, t_hover, x, j, tau_m, tau_z_rot)
    else:
        ka, tau_axes, sat, tau_ref, tau_z = _bicopter_case(spec, b, slope, factors, t_hover, x, cg, j, tau_m, dyn_tau_axes)
    ka, tau_axes, tau_z = _with_wash(spec, t_hover, cg, j, ka, tau_axes, tau_ref, tau_z)
    if np.any(ka <= 0):
        raise SpecError(f"a control axis has no control authority. {_LAYOUT}")
    invariants = _invariants(ka, tau_axes, j, twr, tau_ref, gyro_filter_hz, dt)
    return MassCase(mass, cg, j, hover, omega / (2 * np.pi), tau_ref, tau_z, ka, sat, twr, invariants, tau_axes=tau_axes, demand=x, correction=_correction(spec))


def collective_travel(h) -> float:
    """rad, the blade pitch change of a full collective servo travel (1000 us). Without a value: the ratio of the cyclic, where a roll output
    of 1 moves the servo by 0.45 of its travel (AP_MotorsHeli_Swash::add_servo_raw)."""
    return h.collective_travel or h.cyclic_max * 4500.0 / h.cyc_max / 0.45


def dcp_angle(h) -> float:
    """rad, the collective change of each rotor of a tandem helicopter at a pitch output of 1 (AP_MotorsHeli_Dual::mix_tandem)."""
    return 0.45 * h.dcp_scaler * collective_travel(h)


BLADE_STALL = 0.15  # C_T / solidity where the blades of a rotor stall


def rotor_thrust_max(h) -> float:
    """N, the hover thrust of one main rotor at heli.collective_max_deg: blade element and momentum theory, untwisted blades.
    C_T = sigma a / 2 (theta / 3 - lambda / 2) with C_T = 2 lambda^2."""
    r_tip, omega = h.rotor_diameter / 2, h.head_rpm * 2 * math.pi / 60
    k = 5.73 * h.blades * h.blade_chord / (math.pi * r_tip)
    inflow = (math.sqrt(k * k / 16 + 4 * k * h.collective_max / 3) - k / 4) / 4
    return RHO * math.pi * r_tip**2 * (omega * r_tip) ** 2 * 2 * inflow**2


def rotor_damping(h, thrust: float, blade: float) -> tuple[float, float]:
    """Hover derivatives of one main rotor at a thrust (N) and blade pitch (rad), Padfield: thrust lost for each m/s of climb (N s/m),
    and tilt of the disk against each m/s of sideways speed (rad s/m)."""
    r_tip, omega = h.rotor_diameter / 2, h.head_rpm * 2 * math.pi / 60
    area, tip = math.pi * r_tip**2, omega * r_tip
    sigma = h.blades * h.blade_chord / (math.pi * r_tip)
    inflow = math.sqrt(thrust / (2 * RHO * area)) / tip
    return 2 * 5.73 * sigma * RHO * tip * area * inflow / (16 * inflow + 5.73 * sigma), max(8 / 3 * blade - 2 * inflow, 0.0) / tip


def _heli_mass_case(spec: Spec, payload: float, gyro_filter_hz: float, dt: float = 1 / LOOP_HZ) -> MassCase:
    """First-principles blade-element & flapping dynamics for traditional helicopters."""
    h = spec.heli
    mass, cg, inertia = mass_properties(spec, payload)
    j = np.diag(inertia)
    r_tip = h.rotor_diameter / 2
    omega = h.head_rpm * 2 * math.pi / 60
    i_blade = h.blade_mass * r_tip**2 / 3
    gamma = RHO * h.blade_chord * 5.73 * r_tip**4 / max(i_blade, 1e-9)
    tau_flap = 16.0 / max(gamma * omega, 1e-3)
    tau_cyclic = h.servo_tau + tau_flap
    thrust = mass * G
    area_disk = math.pi * r_tip**2
    t_max = rotor_thrust_max(h) * (2 if h.dual_separation else 1)
    loading = thrust / (2 if h.dual_separation else 1) / (RHO * area_disk * (omega * r_tip) ** 2) / (h.blades * h.blade_chord / (math.pi * r_tip))
    if loading > BLADE_STALL:
        raise SpecError(f"the rotor blades stall in hover at {mass:.2f} kg: the blade loading C_T/sigma is {loading:.2f} and the limit is {BLADE_STALL:g}. Check heli.blade_chord_m, heli.blades, heli.head_rpm and the weight")
    if t_max <= thrust:
        raise SpecError(f"helicopter rotor cannot lift {mass:.2f} kg (mass.{'max' if mass > spec.mass_min + 1e-6 else 'min'}_kg): maximum thrust is {t_max / G:.2f} kg. Use a larger rotor, a higher head speed or less weight")
    hover = min(max(thrust / t_max, 0.15), 0.65)
    twr = t_max / thrust
    n_heads = 2 if h.dual_separation else 1
    if h.hub_stiffness is not None:
        hub_k = n_heads * h.hub_stiffness
    elif h.head_type == "teetering":
        hub_k = 0.05 * thrust * r_tip
    else:
        # Semi-rigid FBL head stiffness: K_beta = (N_b / 2) * (nu_beta^2 - 1) * I_b * Omega^2 (~15-50 N*m/rad per head on 500-class)
        hub_k = n_heads * 0.05 * h.blades * i_blade * omega**2
    moment_per_rad = thrust * h.rotor_height + hub_k
    # ArduPilot gives the full cyclic at a roll or pitch output of H_CYC_MAX / 4500 (AP_MotorsHeli_Single and _Dual)
    per_output = h.cyclic_max * 4500.0 / h.cyc_max
    if h.dual_separation:
        half = h.dual_separation / 2
        ka_r = moment_per_rad * per_output / j[0]
        # The pitch output moves the two collectives apart (AP_MotorsHeli_Dual::mix_tandem). Each thrust changes by its slope with the blade angle.
        per_pitch = dcp_angle(h)
        ka_p = t_max / h.collective_max * per_pitch * half / j[1]
        blade = h.collective_max * thrust / t_max
        sat_p = min(1.0, min(blade, h.collective_max - blade) / per_pitch)  # one rotor without thrust, or at its collective limit
        ka_y = thrust * half * per_output / j[2]  # differential cyclic tilts the two thrust vectors
        damp_r = moment_per_rad * tau_flap / j[0]
        heave, flap_back = rotor_damping(h, 0.5 * thrust, blade)
        damp_p = (moment_per_rad * tau_flap + 2 * heave * half**2) / j[1]
        damp_y = thrust * flap_back * half**2 / j[2]  # a yaw rate moves each rotor sideways, and its disk tilts against that
    else:
        ka_r = moment_per_rad * per_output / j[0]
        ka_p = moment_per_rad * per_output / j[1]
        tail_arm = h.tail_arm or 1.2 * r_tip
        v_induced = math.sqrt(thrust / (2 * RHO * area_disk))
        q_main = thrust * v_induced / (omega * FIGURE_OF_MERIT)
        t_tail_hover = q_main / tail_arm
        # one tail rotor for both masses: 3 times the tail thrust of the hover at maximum mass (as sitl._HeliRotor)
        w_max = spec.mass_max * G
        t_tail = h.tail_thrust_max or 3.0 * w_max * math.sqrt(w_max / (2 * RHO * area_disk)) / (omega * FIGURE_OF_MERIT) / tail_arm
        tail_share = _yaw_share(t_tail_hover / t_tail, "The tail rotor", "heli.tail_thrust_max_n, heli.tail_arm_m and heli.head_rpm")
        ka_y = t_tail * tail_arm / j[2]
        damp_r = moment_per_rad * tau_flap / j[0]
        damp_p = moment_per_rad * tau_flap / j[1]
        area_tail = math.pi * (0.2 * r_tip) ** 2
        v_i_tail = math.sqrt(max(t_tail_hover, 0.1) / (2 * RHO * area_tail))
        damp_y = (t_tail_hover / max(v_i_tail, 1.0)) * tail_arm**2 / j[2]
    ka = np.array([ka_r, ka_p, ka_y])
    damping = np.array([damp_r, damp_p, damp_y])
    if h.dual_separation:  # roll and yaw tilt the disks through the flapping lag, pitch changes the collectives
        tau_axes, flap = np.array([tau_cyclic, h.servo_tau, tau_cyclic]), np.array([tau_flap, 0.0, tau_flap])
        ff = np.clip(damping / np.maximum(ka, 1e-6), 0.0, 0.5)
    else:  # the cyclic tilts the tip-path plane through the flapping lag (sitl._HeliRotor)
        tau_axes, flap = np.array([tau_cyclic, tau_cyclic, h.servo_tau]), np.array([tau_flap, tau_flap, 0.0])
        ff = np.clip(damping / np.maximum(ka, 1e-6), 0.05, 0.5)
        ff[2] = 0.0  # ArduPilot TradHeli tail rotor uses zero yaw FF by default
    tau_filt = np.sqrt(2) / (2 * np.pi * gyro_filter_hz)
    tau_loop = 1.5 * dt
    invariants = np.array([
        *(ka * tau_axes**2),
        j[0] / j[1],
        j[2] / np.sqrt(j[0] * j[1]),
        twr,
        (tau_cyclic + tau_loop + tau_filt) / tau_cyclic,
    ])
    sat = np.array([1.0, sat_p if h.dual_separation else 1.0, 1.0 if h.dual_separation else 1.0 - tail_share])
    return MassCase(mass, cg, j, hover, h.head_rpm / 60.0, tau_cyclic, 0.0, ka, sat, twr, invariants,
                    tau_axes=tau_axes, damping=damping, ff=ff, tau_flap=flap)


def _fixed_wing_mass_case(spec: Spec, payload: float, gyro_filter_hz: float, dt: float = 1 / LOOP_HZ) -> MassCase:
    """Placeholder hover-free MassCase for pure fixed-wing planes (fixedwing.py runs the aero tune)."""
    mass, cg, inertia = mass_properties(spec, payload)
    j = np.diag(inertia)
    ka = np.ones(3) * 10.0
    invariants = np.array([0.1, 0.1, 0.1, j[0] / j[1], j[2] / np.sqrt(j[0] * j[1]), 2.0, 1.2])
    return MassCase(mass, cg, j, 0.35, 100.0, 0.04, 0.0, ka, np.ones(3), 2.0, invariants)


def free_rotor_tau(spec: Spec, prop: Propulsion, props, x) -> float | None:
    """Mean model time constant at the thrust demands x of the rotors that do not set their own tau_s (motor.tau_s applies
    to these only). None if every rotor sets one."""
    plist = [prop] * len(spec.rotors) if props is None else props
    taus = [float(pr.tau(float(pr.omega(pr.duty(xi))))) for r, pr, xi in zip(spec.rotors, plist, x) if r.tau_motor is None]
    return float(np.mean(taus)) if taus else None


LAG_REFUSED, LAG_WARNED = (0.15, 6.0), (1 / 3, 3.0)  # motor.tau_s / the value of the model


def _lag_ratios(spec: Spec, props, x) -> list[tuple[str, float, float]]:
    """(key, given time constant, model time constant at the demands x) of the motors with a tau_s in the specification."""
    if spec.heli is not None or not spec.rotors:
        return []
    model = [float(p.tau(float(p.omega(p.duty(xi))))) for p, xi in zip(props, x)]
    out = [(f"motors[{i}].tau_s", r.tau_motor, model[i]) for i, r in enumerate(spec.rotors) if r.tau_motor is not None]
    free = [t for r, t in zip(spec.rotors, model) if r.tau_motor is None]
    if spec.tau_motor is not None and free:
        out.insert(0, ("motor.tau_s", spec.tau_motor, float(np.mean(free))))
    return out


def _check_lags(spec: Spec, props, x):
    """A motor lag far from the model gives a tune with no phase margin on the real vehicle."""
    for name, given, model in _lag_ratios(spec, props, x):
        if not LAG_REFUSED[0] <= given / model <= LAG_REFUSED[1]:
            raise SpecError(f"{name} = {given:g} s does not fit this motor and propeller: the model gives {model:.3f} s. The value is the time constant (63 % of a step) "
                            "in seconds. Remove it, or measure it with a hover log (ardumorph calibrate)")


def _check_lengths(spec: Spec):
    """A size or a position much larger than the vehicle is in mm or cm. The inertia, so each gain, comes from these lengths."""
    reach = [float(np.linalg.norm(r.position)) + 0.5 * (r.prop_diameter or spec.prop_diameter) for r in spec.rotors]
    reach += [float(np.linalg.norm(w.position)) + 0.5 * w.span for w in spec.wings]
    if spec.heli is not None:
        reach.append(0.5 * spec.heli.rotor_diameter + (spec.heli.dual_separation or 0.0))
    if spec.vanes is not None:
        if reach and spec.vanes.arm > max(6 * max(reach), 0.6):  # before it counts as reach: a wrong arm permits each other length
            raise SpecError(f"vanes.arm_m has a value of {spec.vanes.arm:g} m on a vehicle with rotors that reach {max(reach):.2f} m from its centre. Give it in metres")
        reach.append(spec.vanes.arm)
    if not reach:
        return
    for key, value, limit in (("mass.body_size_m", spec.body_size, 4), ("mass.payload_size_m", spec.payload_size, 4), ("battery.size_m", spec.battery_size, 4),
                              ("mass.payload_position_m", spec.payload_position, 3), ("battery.position_m", spec.battery_position, 3)):
        if key not in spec.estimated and np.abs(value).max() > limit * max(reach):
            raise SpecError(f"{key} has a value of {np.abs(value).max():g} m on a vehicle that reaches {max(reach):.2f} m from its centre. Give it in metres")


def analyze(spec: Spec) -> Vehicle:
    _check_lengths(spec)
    dt = 1.0 / spec.controller.loop_hz
    if spec.heli is not None:
        prop = propulsion(spec)
        rotor_hz = spec.heli.head_rpm / 60.0
        gyro_hz = float(min(max(GYRO_FILTER_MIN, round(2.0 * rotor_hz)), GYRO_FILTER_MAX))
        lo = _heli_mass_case(spec, 0.0, gyro_hz, dt)
        hi = _heli_mass_case(spec, spec.mass_max - spec.mass_min, gyro_hz, dt)
        return Vehicle(spec, prop, np.zeros((0, 4)), np.zeros(0), 0.4 * spec.heli.rotor_diameter, gyro_hz, lo, hi, dt=dt)

    if spec.wings and not spec.rotors:
        prop = propulsion(spec)
        gyro_hz = GYRO_FILTER_MIN
        lo = _fixed_wing_mass_case(spec, 0.0, gyro_hz, dt)
        hi = _fixed_wing_mass_case(spec, spec.mass_max - spec.mass_min, gyro_hz, dt)
        return Vehicle(spec, prop, np.zeros((0, 4)), np.zeros(0), 0.3 * spec.wings[0].span, gyro_hz, lo, hi, dt=dt)

    prop = propulsion(spec)
    props = _rotor_props(spec, prop)
    props_model = [replace(p) for p in (props or [prop] * len(spec.rotors))]  # before motor.tau_s changes the rotor inertia
    derate = _coax_derate(spec)
    mass, cg, _ = mass_properties(spec, 0.0)
    b = effectiveness(spec, prop, cg, derate, props)
    if spec.frame_class is not None:
        mixer_factors(spec, b)  # its errors come first: a wrong number of motors or a wrong spin for the frame
    yaw_part = _motor_yaw(spec, b)
    # the elevons of a tailsitter count below (_yaw_part), but they do not help a layout that has no inverse
    if yaw_part < (1e-6 if _washed(spec) else YAW_REFUSED):
        raise SpecError(f"the motor layout cannot control the yaw: {_weak_yaw(spec, prop, cg, derate, props)}")
    factors = mixer_factors(spec, b)
    if spec.frame_class is None and props is not None:
        # Mixed props: one unit of motor output gives a different thrust on each motor. The Lua mixer sends the factors
        # to the outputs, so invert the effectiveness per unit output, not per newton: the thrust slope at hover for the
        # roll, pitch and yaw columns, and thrust over output at hover for the throttle column (no moment in hover).
        for _ in range(3):
            hover, _ = _solve_hover_throttle(spec, mass, b[3], factors, prop, props)
            x = np.clip(hover * factors[:, 3], 1e-3, 1 - 1e-3)
            slope = (_thrust_vec(prop, props, x + 1e-3) - _thrust_vec(prop, props, x - 1e-3)) / 2e-3
            factors = mixer_factors(spec, b * slope[None, :])
            factors[:, 3] = mixer_factors(spec, b * (_thrust_vec(prop, props, x) / x)[None, :])[:, 3]
    is_non_matrix = spec.frame_class in NON_MATRIX_FRAMES
    case_fn = _non_matrix_mass_case if is_non_matrix else _mass_case
    lo = case_fn(spec, prop, factors, derate, 0.0, GYRO_FILTER_MIN, props, dt)
    base_tau = free_rotor_tau(spec, prop, props, lo.demand)
    if spec.tau_motor is not None and base_tau is not None:  # measured in hover: the rotor inertia of the model has the largest error
        scale = spec.tau_motor / max(base_tau, 1e-6)
        plist = [prop] * len(spec.rotors) if props is None else props
        free = [pr for pr, r in zip(plist, spec.rotors) if r.tau_motor is None]  # a rotor with its own tau_s: set below
        for pr in {id(p): p for p in free}.values():
            pr.rotor_inertia *= scale
    if any(r.tau_motor is not None for r in spec.rotors):  # a rotor with its own tau_s: its inertia gives that lag in hover,
        plist = list([prop] * len(spec.rotors) if props is None else props)  # so the plant and the yaw torque lead agree with it
        x = lo.demand
        for i, r in enumerate(spec.rotors):
            if r.tau_motor is not None:
                pr = plist[i] = replace(plist[i])
                pr.rotor_inertia *= r.tau_motor / max(float(pr.tau(float(pr.omega(pr.duty(x[i]))))), 1e-6)
        props = plist
    # half of the lowest hover rotor frequency, inside the firmware range; INS_GYRO_FILTER is an integer parameter
    gyro_filter_hz = float(min(max(GYRO_FILTER_MIN, round(0.5 * lo.hover_hz)), GYRO_FILTER_MAX))
    _check_lags(spec, props_model, lo.demand)
    lo = case_fn(spec, prop, factors, derate, 0.0, gyro_filter_hz, props, dt)
    hi = case_fn(spec, prop, factors, derate, spec.mass_max - spec.mass_min, gyro_filter_hz, props, dt)
    arms = [np.linalg.norm(r.position[:2]) for r in spec.rotors]
    arm = float(np.mean(arms)) if arms else 0.2
    if spec.frame_class in (8, 9):
        arm = max(arm, spec.vanes.arm if spec.vanes else 0.5 * spec.prop_diameter, 0.1)
    vehicle = Vehicle(spec, prop, factors, derate, arm, gyro_filter_hz, lo, hi, props=props, dt=dt)
    if yaw_part < YAW_REFUSED and _yaw_part(vehicle) < YAW_REFUSED:
        raise SpecError(f"the motor layout cannot control the yaw: {_weak_yaw(spec, prop, cg, derate, props)}")
    empty, full = _balance(vehicle, lo), _balance(vehicle, hi)
    largest, ratio, where = max(empty, full)
    if largest > 0.95 and ratio > 1.15:  # a low thrust on all motors has its own message
        limit = "the motors cannot hold the vehicle level" if largest == math.inf else f"a motor is at its limit in hover ({100 * largest:.0f} % of its full thrust)"
        raise SpecError(f"{limit}: the CG is {where}. Check mass.payload_position_m and battery.position_m, and move the battery or the payload"
                        + (", or lower mass.max_kg" if empty[0] <= 0.95 else ""))
    return vehicle


def at_site(vehicle: Vehicle) -> Vehicle:
    """The vehicle in the air of [site], for the figures and the warnings. The tune stays that of sea level: the firmware divides
    the thrust demand by the density ratio (Thrust_Linearization::get_compensation_gain). site_loop_gain gives what is left."""
    if vehicle.spec.site_density == vehicle.spec.air:
        return vehicle
    try:
        air = analyze(replace(vehicle.spec, air=vehicle.spec.site_density))
    except SpecError as e:
        raise SpecError(f"in the air at {vehicle.spec.site}: {e}") from None
    return replace(air, gyro_filter_hz=vehicle.gyro_filter_hz)


def density_correction(spec: Spec) -> np.ndarray:
    """Roll, pitch, yaw: the factor of the firmware on the commands at [site]."""
    correction = np.full(3, 1 / spec.site_correction)
    if spec.frame_class == 10:  # AP_MotorsTailsitter sends pitch and yaw to the tilt servos without the correction
        correction[1:] = 1.0
    elif spec.vtol is not None and spec.vtol.kind == "tiltrotor" and spec.vtol.tilt_type == 2:  # Tiltrotor::vectoring, the same for yaw
        correction[2] = 1.0
    return correction


def site_loop_gain(vehicle: Vehicle) -> np.ndarray:
    """Roll, pitch, yaw: the loop gain at [site] over that at sea level, with the density correction of the firmware. It is above 1 in thin air:
    the rotor turns faster at the same duty, so the thrust falls less than the density. In cold air, the firmware does not see the full density."""
    spec = vehicle.spec
    if spec.site_density == 1.0:
        return np.ones(3)
    sea, air = analyze(replace(spec, air=1.0)), at_site(vehicle)
    return np.maximum(air.min.ka / sea.min.ka, air.max.ka / sea.max.ka) * density_correction(spec)


ROLL_RATE_MIN = 40.0  # deg/s, steady roll rate at full control travel. The examples have 90 or more
YAW_STABILITY = 0.02  # 1/rad, yaw moment coefficient per sideslip angle, at least. The examples have 0.04 to 0.08


def warnings(vehicle: Vehicle) -> list[str]:
    """Signs of a wrong value in the specification. The vehicle can be correct: these are not errors."""
    spec, out = vehicle.spec, []
    parts = sum((r.motor_mass or spec.motor_mass) + (r.prop_mass or spec.prop_mass) + spec.arm_mass for r in spec.rotors)
    body = spec.mass_min - parts - spec.battery_mass - sum(w.mass for w in spec.wings)
    for name, key, mass, size, low in (("Battery", "battery.size_m", spec.battery_mass, spec.battery_size, 300.0), ("Body", "mass.body_size_m", body, spec.body_size, 0.0)):
        density = mass / max(float(np.prod(size)), 1e-12)  # kg/m^3. Packs: 1200 to 2800. The body has no low limit: it can be empty
        if key not in spec.estimated and not low <= density <= 8000.0:  # steel
            out.append(f"{name} size: {1000 * mass:.0f} g in a box of {' x '.join(f'{1000 * x:.0f}' for x in size)} mm is {density / 1000:.{0 if density > 1e4 else 3}f} times the density of water. "
                       f"Check {key} (in metres) and the weights{': the inertia comes from them' if spec.inertia is None else ''}.")
    if spec.rotors and _yaw_part(vehicle) < YAW_WEAK:
        out.append(f"Weak yaw control: {_weak_yaw(spec, vehicle.prop, vehicle.min.cg, vehicle.derate, vehicle.props)}.")
    for i, w in enumerate(spec.wings):
        if not 0.3 <= w.span**2 / w.area <= 60.0:
            out.append(f"Wing shape: wing {i + 1} has a span of {w.span:g} m and a mean chord of {w.area / w.span:.3g} m. Check span_m (in metres) and area_m2 (in square metres).")
    if spec.wings and spec.cd0 > 0.15:
        out.append(f"Drag: cd0 = {spec.cd0:g} is very high. An airframe has 0.02 to 0.08.")
    if spec.rotors or spec.heli is not None:
        touching = []
        for i, a in enumerate(spec.rotors):
            da = a.prop_diameter or spec.prop_diameter
            for j, b in enumerate(spec.rotors[:i]):
                db = b.prop_diameter or spec.prop_diameter
                gap = float(np.linalg.norm(a.position - b.position))
                min_gap = 0.5 * (da + db)
                if abs(a.position[2] - b.position[2]) < 0.02 and gap < min_gap:
                    touching.append(f"The propellers of motors {j + 1} and {i + 1} touch: the motors are {1000 * gap:.0f} mm apart, "
                                    f"and the combined propeller radius is {1000 * min_gap:.0f} mm. Check the frame size and the propeller.")
        out += touching[:1]  # one pair tells the user
        if spec.battery_c_rating is not None and spec.heli is None:
            limit = spec.battery_c_rating * battery_capacity(spec)
            hover = pack_ends(vehicle, vehicle.max).hover_current_empty
            if hover > limit:
                out.append(f"The battery cannot carry the hover current: {hover:.1f} A at maximum mass and an empty pack, above the "
                           f"continuous {limit:.1f} A of the pack (c_rating x capacity). It overheats and sags. Use a pack with a higher rating or more cells in parallel.")
        high = [f"{axis} {20 * math.log10(g):+.1f} dB (x {1 / g:.2f})" for axis, g in zip(("roll", "pitch", "yaw"), site_loop_gain(vehicle)) if g > 1.12]
        if high:  # 1 dB: what the tuner keeps above its gain margin limit
            out.append(f"Air density at {spec.site}: after the density correction of the firmware, the loop gain is above that of the tune, and the gain margin is "
                       f"smaller by as much: {', '.join(high)}. For flights at this site, multiply the P, I and D rate gains of the axis by the number in parentheses.")
        if spec.avionics_energy and spec.avionics_power and spec.rotors and spec.heli is None:
            own, flight = 60 * USABLE * spec.avionics_energy / spec.avionics_power, hover_minutes(vehicle, vehicle.min)
            if own < flight:
                out.append(f"The avionics battery is empty after {own:.0f} min, before the flight battery ({flight:.0f} min of hover). The flight controller "
                           "loses its power in flight. Use a larger avionics battery.")
        if spec.esc_current is not None and spec.rotors and spec.heli is None:
            largest = pack_ends(vehicle, vehicle.max).motor_current_max
            if largest > spec.esc_current:
                out.append(f"The ESC cannot carry the motor current: {largest:.0f} A at full throttle and a full pack, above the continuous "
                           f"{spec.esc_current:.0f} A of one ESC. Use an ESC with a higher rating, a smaller propeller or a lower KV.")
        if spec.rotors and spec.heli is None:
            minutes = hover_minutes(vehicle, vehicle.max)
            if minutes < 2:
                out.append(f"Very short flight: {minutes:.1f} min of hover at maximum mass. Check the battery (mass {1000 * spec.battery_mass:.0f} g, "
                           f"{1000 * battery_capacity(spec):.0f} mAh) and the weight.")
            if spec.stator_diameter and not 0.03 <= spec.stator_diameter / spec.prop_diameter <= 0.6:
                out.append(f"The stator diameter of {1000 * spec.stator_diameter:g} mm does not fit a propeller of {spec.prop_diameter / 0.0254:g} in. "
                           "Check motor.stator_diameter_mm: a 2212 motor has 22 mm.")
        if spec.rotors and spec.heli is None:
            base = propulsion(spec)
            for name, given, model in _lag_ratios(spec, _rotor_props(spec, base) or [base] * len(spec.rotors), vehicle.min.demand):
                if not LAG_WARNED[0] <= given / model <= LAG_WARNED[1]:
                    out.append(f"{name} = {given:g} s is far from the {model:.3f} s of the model of this motor and propeller. A wrong value gives a tune with almost no phase margin. "
                               "Remove it if you did not measure it.")
                    break
            uneven = [b for b in (_balance(vehicle, case) for case in (vehicle.min, vehicle.max)) if b[1] > UNBALANCED or (b[0] > 0.8 and b[1] > 1.15)]
            if uneven:
                largest, ratio, where = max(uneven)
                out.append(f"Balance: the CG is {where}. One motor hovers at {100 * largest:.0f} % of its full thrust, {ratio:.1f} times the mean. "
                           "Move the battery or the payload.")
            rotors = [(pr, r, r.prop_diameter or spec.prop_diameter) for pr, r in zip([vehicle.prop] * len(spec.rotors) if vehicle.props is None else vehicle.props, spec.rotors)]
            merit = max(float(pr.thrust(1.0)) ** 1.5 / (math.sqrt(0.5 * math.pi * RHO * spec.air) * d * pr.k_q * float(pr.omega(pr.duty(1.0))) ** 3) for pr, _, d in rotors)
            if merit > 1.0:  # ideal power / shaft power. Good propellers: 0.5 to 0.8
                out.append(f"Thrust data: thrust_max_n needs {merit:.1f} times the shaft power that this motor gives with this propeller. "
                           "Check prop.thrust_max_n (one motor, in newton), motor.kv and the number of cells.")
            for i, (pr, r, _) in enumerate(rotors):
                ohm, kg = r.resistance if r.resistance is not None else spec.resistance, r.motor_mass or spec.motor_mass
                if not MOTOR_CONSTANT[0] <= motor_constant(pr.kv, ohm, kg) <= MOTOR_CONSTANT[1]:
                    out.append(f"Motor data: no motor of {1000 * kg:.0f} g has a KV of {pr.kv * 30 / math.pi:.0f} and a resistance of {1000 * ohm:g} milliohm (motor {i + 1}). "
                               "Check motor.resistance_ohm (in ohm, not milliohm), motor.kv and motor.mass_kg.")
                    break
        if vehicle.max.twr < 1.6:
            out.append(f"Low thrust: the maximum thrust is only {vehicle.max.twr:.1f} times the takeoff weight. Check the weight, the motor and the battery.")
        if vehicle.min.twr > 18:
            out.append(f"Very high thrust: {vehicle.min.twr:.0f} times the takeoff weight. Check the weight, the motor and the battery.")
        if spec.heli:
            tip = math.pi * spec.heli.rotor_diameter * spec.heli.head_rpm / 60.0
        else:
            plist = [vehicle.prop] * len(spec.rotors) if vehicle.props is None else vehicle.props
            tip = max(float(pr.omega(1.0)) * (r.prop_diameter or spec.prop_diameter) / 2 for r, pr in zip(spec.rotors, plist))
        if tip > 260:
            if spec.heli:
                out.append(f"Very high rotor speed: {tip:.0f} m/s at the tip. Check head_rpm and rotor_diameter_m.")
            else:
                out.append(f"Very high propeller speed: {tip:.0f} m/s at the tip. Check the KV, the number of cells and the propeller diameter.")
        if vehicle.props is not None and not spec.esc_telemetry and len(spec.rotors) > 1:
            hzs = hover_frequencies(vehicle)
            if hzs.min() > 0 and (hzs.max() - hzs.min()) / hzs.min() > 0.15:
                out.append(f"Heterogeneous rotors hover from {hzs.min():.0f} to {hzs.max():.0f} Hz without ESC telemetry; "
                           "enable esc.telemetry = true (INS_HNTCH_MODE = 3) or configure a second harmonic notch for clean vibration rejection.")
        if spec.heli is not None:
            if spec.heli.hub_stiffness is None:
                out.append(f"Helicopter hub_stiffness_nm_rad was estimated for a '{spec.heli.head_type}' head; set heli.hub_stiffness_nm_rad or heli.head_type for accurate roll/pitch authority.")
            out.append(f"FRAME_CLASS = {spec.frame_class} requires the separate arducopter-heli 4.7 firmware build. Hover cautiously and verify the collective and the head-speed governor.")
            if spec.heli.dual_separation and spec.heli.collective_travel is None:
                out.append("Tandem pitch authority: H_DCP_SCALER and the travel of the collective servos set it. ArduMorph uses H_DCP_SCALER = "
                           f"{spec.heli.dcp_scaler:g} and {math.degrees(collective_travel(spec.heli)):.0f} deg of blade pitch for a servo movement of 1000 us (the ratio of the cyclic). "
                           "Set heli.collective_travel_deg to (H_COL_ANG_MAX - H_COL_ANG_MIN) * 1000 / (H_COL_MAX - H_COL_MIN).")
        if bicopter_tilts(spec) and (spec.tilt is None or spec.tilt.cg_below_rotors_m is None):
            out.append("Bicopter pitch authority depends directly on tilt-axis-to-CG vertical height; set tilt.cg_below_rotors_m for accurate pitch gains.")
        if spec.frame_class == 10 and spec.vtol is not None and spec.vtol.kind == "tiltrotor":
            out.append("ArduPlane 4.6 and later (4.7.3 included) cut the forward thrust of a bicopter tiltrotor when the forward "
                       "transition ends: SLT_Transition::update (state DONE) shuts down the AP_MotorsTailsitter motors, and that sets "
                       "the throttle output to zero (ArduPilot PR 26249 removed the tiltrotor guard). Hover, Q modes and the "
                       "transition fly. Do not fly fixed-wing modes on stock 4.6 or 4.7 firmware.")
        if bicopter_tilts(spec) and len(spec.rotors) == 2:
            # no differential thrust in pitch: the tilt holds the thrust line through the CG (tan = offset / height)
            max_deg = math.degrees(spec.tilt.max_deflection) if spec.tilt else 35.0
            hub = np.mean([r.position for r in spec.rotors], axis=0)
            trim_deg = max(abs(math.degrees(math.atan2(float(hub[0] - case.cg[0]), max(float(case.cg[2] - hub[2]), 1e-3))))
                           for case in (vehicle.min, vehicle.max))
            if trim_deg > 0.25 * max_deg:
                out.append(f"Bicopter CG is not under the rotors: the hover trim takes {trim_deg:.0f} deg of the {max_deg:.0f} deg tilt range "
                           "and leaves little for pitch and yaw control. Move the CG (battery.position_m) under the rotor axis.")
    if spec.wings and spec.cruise is not None and spec.surfaces:
        from . import aero, fixedwing

        v_min = fixedwing._airspeed_bounds(vehicle)[0]
        try:
            if v_min < math.sqrt(fixedwing.BANK_LOAD) * aero.stall_speed(spec, vehicle.max.mass):
                raise SpecError("the lift is not sufficient for the turn")
            light, heavy = fixedwing.turn_trim(vehicle, v_min)
            trim = max(light, heavy)
        except SpecError:  # the 1 g trim holds, the turn does not
            trim = None
            out.append(f"Stall in a turn: at AIRSPEED_MIN ({v_min:.1f} m/s) at maximum mass the wing stalls before a 45 deg turn. "
                       "Set aero.airspeed_min_ms higher or give the wing more area.")
        if trim is not None and trim > fixedwing.TRIM_LIMIT:
            need = (f"the trim needs {100 * trim:.0f} % of the pitch control travel, and little is left for control" if math.isfinite(trim) else
                    "the raised pitch control surfaces take so much lift away that the wing stalls")
            out.append(f"Pitch trim: at AIRSPEED_MIN ({v_min:.1f} m/s) in a 45 deg turn at {'maximum' if heavy >= light else 'minimum'} mass, {need}. "
                       "Move the CG aft (a smaller static margin), give the wing reflex "
                       "or a larger elevator, or set aero.airspeed_min_ms higher.")
        roll_dps = min(fixedwing.max_roll_rate(vehicle, v_min))
        if roll_dps < ROLL_RATE_MIN:
            out.append(f"Low roll control: at AIRSPEED_MIN ({v_min:.1f} m/s), full travel of the ailerons or elevons gives {roll_dps:.0f} deg/s. Less than {ROLL_RATE_MIN:g} deg/s is not "
                       "sufficient in gusts. Check span_fraction, chord_fraction and max_deg of the surfaces.")
        try:
            alpha = fixedwing._level_aoa(vehicle, vehicle.max.cg, vehicle.max.mass, spec.cruise)
            stiff = fixedwing._aero_stiffness(vehicle, vehicle.max.cg, np.eye(3), spec.cruise, alpha)[2]  # N m per rad
        except SpecError:  # the tune gives this error
            stiff = None
        main = max(spec.wings, key=lambda w: w.area)
        if stiff is not None and stiff < YAW_STABILITY * 0.5 * RHO * spec.cruise**2 * main.area * main.span:
            out.append("Yaw stability: the vehicle has almost none. With a small CG error to one side it flies sideways, loses speed and can stall. "
                       "Add a fin or winglets behind the CG ([[wings]] with dihedral_deg = 90), or make them larger.")
    if spec.wings and spec.rotors and spec.vtol is None and not spec.surfaces and spec.cruise is not None:
        from . import aero, fixedwing, flight

        turn = math.sqrt(fixedwing.BANK_LOAD) * aero.stall_speed(spec, vehicle.max.mass)
        if spec.airspeed_min is not None and spec.airspeed_min < turn:
            out.append(f"Stall in a turn: at AIRSPEED_MIN ({spec.airspeed_min:.1f} m/s) at maximum mass the wing stalls before a 45 deg turn. "
                       f"Set aero.airspeed_min_ms to {turn:.1f} or higher{' and aero.cruise_ms above it' if spec.cruise <= turn else ''}, or give the wing more area.")

        try:
            limit = 1e3 * flight.side_limit(vehicle)
            out.append(f"Side balance: in cruise, only the torque of the propellers controls the roll of this vehicle. A CG {limit:.0f} mm from the "
                       f"centre line rolls it over. Keep the CG within {0.5 * limit:.0f} mm: the calibration hover measures it.")
        except SpecError:  # no level flight at the cruise airspeed: the tune gives this error
            pass
    if spec.wings and spec.cruise is not None:
        from . import aero
        v_stall = aero.stall_speed(spec, vehicle.max.mass)
        if spec.airspeed_min is None and min(0.85 * spec.cruise, spec.cruise - 1.0) < 1.2 * v_stall:
            out.append(f"Cruise close to stall: AIRSPEED_MIN is capped below the cruise airspeed ({spec.cruise:.1f} m/s), so it is less "
                       f"than 1.2 times the stall speed at maximum mass ({v_stall:.1f} m/s). Set a higher aero.cruise_ms or give the wing more area.")
        v_level = aero.max_level_speed(vehicle)
        if v_level is not None and v_level <= spec.cruise * 1.02:
            from . import fixedwing

            v_min = fixedwing._airspeed_bounds(vehicle)[0]
            # a QuadPlane or a tiltrotor ends the transition above AIRSPEED_MIN only (a tailsitter ends it on the pitch angle)
            stuck = spec.vtol is not None and spec.vtol.kind != "tailsitter" and v_level < v_min
            out.append(
                f"Low top speed: the model max level speed is {v_level:.1f} m/s at maximum mass, "
                f"below the {spec.cruise:.1f} m/s cruise airspeed. The model keeps the static rotor speed, so the true top speed is higher, "
                "but the propeller pitch can be too low for the cruise airspeed. Check the propeller pitch, the drag and the cruise airspeed."
                + (f" It is also below AIRSPEED_MIN ({v_min:.1f} m/s): the transition to forward flight can fail." if stuck else "")
            )
    max_coup = 0.0
    for payload in (0.0, spec.mass_max - spec.mass_min):
        _, _, inert = mass_properties(spec, payload)
        for i, j in ((0, 1), (0, 2), (1, 2)):
            denom = math.sqrt(max(float(inert[i, i] * inert[j, j]), 1e-18))
            max_coup = max(max_coup, abs(float(inert[i, j])) / denom)
    if max_coup > 0.15:
        out.append(
            f"Strong off-diagonal inertia coupling ({max_coup:.2f} > 0.15): roll, pitch and yaw axes are inertially coupled "
            "(ignored by single-axis tuning); hover cautiously and verify cross-axis damping."
        )
    return out


ACC_MAX_RANGE = np.radians([1800.0, 1800.0, 720.0])  # upper range of ATC_ACC_R/P/Y_MAX


def accel_limits(case: MassCase):
    """ATC_ACC_x_MAX (rad/s^2): half of the angular acceleration available in hover."""
    return np.minimum(0.5 * case.ka * case.sat, ACC_MAX_RANGE)
