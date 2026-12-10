"""Layer 1: first-principles model of the airframe.

Inertia, mixer factors, propulsion operating points, filter seeds and the
dimensionless morphology invariants. Formulas are in docs/method.md.
"""

from dataclasses import dataclass

import numpy as np

from .spec import STANDARD_FRAMES, Spec, SpecError, wing_axes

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
TAU_LOOP = 1.5 / LOOP_HZ  # sample-and-hold plus computation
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

    def at_payload(self, fraction: float) -> MassCase:
        """The mass case with a fraction (0 to 1) of the full payload."""
        payload = fraction * (self.spec.mass_max - self.spec.mass_min)
        return _mass_case(self.spec, self.prop, self.factors, self.derate, payload, self.gyro_filter_hz)

    def demand(self, command, throttle):
        """Thrust demand of each motor for the mixer command (roll, pitch, yaw) and throttle."""
        return throttle * self.factors[:, 3] + self.factors[:, :3] @ command

    def target_filter_hz(self):
        """ATC_RAT_x_FLTT for roll, pitch, yaw: half of the gyro filter, inside the parameter range."""
        return [min(self.gyro_filter_hz / 2, hi) for hi in FLTT_MAX]


def propulsion(spec: Spec) -> Propulsion:
    d = spec.prop_diameter
    volts = spec.cells * spec.cell_v_max
    kv = spec.kv * 2 * np.pi / 60
    # blades as rods about the hub, mass biased to the root; bell as a thin ring
    rotor_inertia = 0.6 * spec.prop_mass * d**2 / 12 + 0.4 * spec.motor_mass * (spec.stator_diameter / 2 + 0.003) ** 2

    c_t = CT_COEF * (spec.prop_pitch / d) * (spec.prop_blades / 2) ** 0.8
    c_p = c_t**1.5 / (FIGURE_OF_MERIT * np.sqrt(np.pi / 2))
    k_t = c_t * RHO * d**4 / (2 * np.pi) ** 2
    k_q = c_p * RHO * d**5 / (2 * np.pi) ** 3
    prop = Propulsion(k_t, k_q, volts, kv, DRIVE_RESISTANCE * spec.resistance, spec.no_load_current, rotor_inertia)
    if float(prop.omega(1.0)) <= 0:
        raise SpecError("the battery voltage cannot overcome motor.resistance_ohm and motor.no_load_current_a")
    if spec.thrust_max is not None:
        # calibrate thrust to the measured full-throttle value; the shaft load stays as modelled
        scale = spec.thrust_max / (prop.k_t * prop.omega(1.0) ** 2)
        if not 0.5 <= scale <= 2.0:
            raise SpecError(f"prop.thrust_max_n = {spec.thrust_max} N is {scale:.2f} times the model value; check the motor, propeller and battery data")
        prop.k_t *= scale

    # MOT_THST_EXPO: the value that makes thrust most linear in thrust demand
    x = np.linspace(0, 1, 101)

    def nonlinearity(e):
        prop.expo = e
        t = prop.thrust(x)
        return np.abs(t - (t[0] + (t[-1] - t[0]) * x)).max()

    prop.expo = min(np.arange(0.0, 0.96, 0.01), key=nonlinearity)
    return prop


def _box_inertia(mass, size):
    a, b, c = size
    return mass / 12 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])


def _shift(mass, r):
    return mass * (r @ r * np.eye(3) - np.outer(r, r))


def _combine(parts):
    mass = sum(p[0] for p in parts)
    cg = sum(p[0] * p[1] for p in parts) / mass
    return mass, cg, sum(p[2] + _shift(p[0], p[1] - cg) for p in parts)


def mass_properties(spec: Spec, payload: float):
    """Mass, CG and inertia tensor about the CG, with a payload mass (kg)."""
    n = len(spec.rotors)
    rotor_mass = spec.motor_mass + spec.prop_mass
    wing = spec.wing
    body = spec.mass_min - n * (rotor_mass + spec.arm_mass) - spec.battery_mass - (wing.mass if wing else 0.0)
    if body <= 0:
        raise SpecError(f"mass.min_kg is less than motors + props + arms + battery + wing by {-body:.3f} kg")
    # (mass, centre, inertia about own centre)
    parts = [(body, np.zeros(3), _box_inertia(body, spec.body_size)),
             (spec.battery_mass, spec.battery_position, _box_inertia(spec.battery_mass, spec.battery_size))]
    if wing:  # a thin plate: chord, span, normal
        chord = wing.area / wing.span
        along, normal = wing_axes(wing)
        axes = np.column_stack([along, [0, 1, 0], normal])
        plate = wing.mass / 12 * np.diag([wing.span**2, chord**2, wing.span**2 + chord**2])
        parts.append((wing.mass, wing.position, axes @ plate @ axes.T))
    for r in spec.rotors:
        parts.append((rotor_mass, r.position, np.zeros((3, 3))))
        arm = r.position
        parts.append((spec.arm_mass, arm / 2, spec.arm_mass / 12 * (arm @ arm * np.eye(3) - np.outer(arm, arm))))
    if spec.inertia is not None:  # measured: scale the tensor of the vehicle without payload
        mass, cg, inertia = _combine(parts)
        ratio = spec.inertia / np.diag(inertia)
        if ratio.min() < 0.5 or ratio.max() > 2:  # a wrong unit gives dangerous gains
            raise SpecError("mass.inertia_kgm2 is " + ", ".join(f"{x:.2g}" for x in ratio) + " times the model value; it must be 0.5 to 2")
        scale = np.sqrt(ratio)
        parts = [(mass, cg, inertia * np.outer(scale, scale))]
    if payload > 0:
        parts.append((payload, spec.payload_position, _box_inertia(payload, spec.payload_size)))
    return _combine(parts)


def effectiveness(spec: Spec, prop: Propulsion, cg, derate):
    """B (4 x N): roll, pitch, yaw moment (N m) and vertical force (N) per newton of rotor thrust."""
    kappa = prop.k_q / prop.k_t  # reaction torque per newton of thrust
    cols = []
    for r, d in zip(spec.rotors, derate):
        # the derate is on thrust only: a rotor in a wake takes the same shaft torque
        moment = d * np.cross(r.position - cg, r.axis) - r.spin * kappa * r.axis
        cols.append(np.append(moment, -d * r.axis[2]))
    return np.array(cols).T


def _coax_derate(spec: Spec):
    """A rotor directly below another rotor makes less thrust."""
    derate = np.ones(len(spec.rotors))
    for i, a in enumerate(spec.rotors):
        for b in spec.rotors:
            below = a.position[2] > b.position[2] + 1e-6
            if below and np.linalg.norm(a.position[:2] - b.position[:2]) < 0.25 * spec.prop_diameter:
                derate[i] = COAX_LOWER_THRUST
    return derate


def mixer_factors(spec: Spec, b: np.ndarray):
    """Motor factors in ArduPilot normalization: max |roll, pitch, yaw| = 0.5, max throttle = 1."""
    if spec.frame_class is None:
        if np.linalg.matrix_rank(b) < 4:
            raise SpecError("the motor layout cannot control roll, pitch, yaw and thrust independently")
        f = np.linalg.pinv(b)  # column j = thrust pattern for unit demand on axis j
        f[:, :3] *= 0.5 / np.abs(f[:, :3]).max(axis=0)
        f[:, 3] /= f[:, 3].max()
        if f[:, 3].min() <= 0:
            raise SpecError("the motor layout needs negative thrust on a motor to hover")
        return f

    key = (spec.frame_class, spec.frame_type)
    if key not in STANDARD_FRAMES:
        raise SpecError(f"frame class/type {key} is not supported; remove [frame] to use the scripting mixer")
    table = STANDARD_FRAMES[key]
    if len(table) != len(spec.rotors):
        raise SpecError(f"frame class/type {key} has {len(table)} motors, the spec has {len(spec.rotors)}")
    ang = np.radians([t[0] for t in table])
    f = np.column_stack([np.cos(ang + np.pi / 2), np.cos(ang), [t[1] for t in table], np.ones(len(table))])
    f[:, :3] *= 0.5 / np.abs(f[:, :3]).max(axis=0)
    # the motors in the spec must be in the firmware order of this frame
    for i, (row, fw) in enumerate(zip(b[:3].T, f[:, :3])):
        for axis, name in enumerate(("roll", "pitch", "yaw")):
            if abs(fw[axis]) > 0.1 and row[axis] * fw[axis] <= 0:
                raise SpecError(f"motors[{i}] does not match frame class/type {key}: wrong {name} direction")
    return f


def headroom(factors, demand):
    """Roll, pitch and yaw command available before a motor saturates, from the thrust demand of each motor."""
    return (np.minimum(demand, 1 - demand)[:, None] / np.maximum(np.abs(factors[:, :3]), 1e-9)).min(axis=0)


def _mass_case(spec, prop, factors, derate, payload, gyro_filter_hz) -> MassCase:
    mass, cg, inertia = mass_properties(spec, payload)
    b = effectiveness(spec, prop, cg, derate)
    up = b[3]  # vertical force per newton, per motor
    lift = lambda x: float(up @ prop.thrust(x * factors[:, 3]))
    if lift(1.0) <= mass * G:
        raise SpecError(f"the vehicle cannot lift {mass:.2f} kg: maximum thrust is {lift(1.0) / G:.2f} kg")
    lo, hi = 0.0, 1.0
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if lift(mid) < mass * G else (lo, mid)
    hover = 0.5 * (lo + hi)
    if hover > HOVER_MAX:
        raise SpecError(f"hover throttle at {mass:.2f} kg is {hover:.2f}; the firmware limit is {HOVER_MAX}")

    x = hover * factors[:, 3]
    h = 1e-3
    xc = np.clip(x, h, 1 - h)
    slope = (prop.thrust(xc + h) - prop.thrust(xc - h)) / (2 * h)  # N per unit thrust demand, per motor
    omega = float(np.mean(prop.omega(prop.duty(x))))
    tau_m = float(prop.tau(omega))
    j = np.diag(inertia)
    ka = np.array([b[a] @ (slope * factors[:, a]) for a in range(3)]) / j
    if np.any(ka <= 0):
        raise SpecError("a mixer axis has no control authority")
    sat = np.minimum(headroom(factors, x), 1.0)
    tau_z = prop.rotor_inertia / (2 * prop.k_q * omega)

    tau_filt = np.sqrt(2) / (2 * np.pi * gyro_filter_hz)  # low-frequency delay of a 2-pole Butterworth
    invariants = np.array([
        *(ka * tau_m**2),  # authority against actuator bandwidth, per axis (omega_c0 = 1 / tau_m)
        j[0] / j[1],
        j[2] / np.sqrt(j[0] * j[1]),
        lift(1.0) / (mass * G),
        (tau_m + TAU_LOOP + tau_filt) / tau_m,
    ])
    return MassCase(mass, cg, j, hover, omega / (2 * np.pi), tau_m, tau_z, ka, sat, lift(1.0) / (mass * G), invariants)


def analyze(spec: Spec) -> Vehicle:
    prop = propulsion(spec)
    derate = _coax_derate(spec)
    _, cg, _ = mass_properties(spec, 0.0)
    factors = mixer_factors(spec, effectiveness(spec, prop, cg, derate))
    lo = _mass_case(spec, prop, factors, derate, 0.0, GYRO_FILTER_MIN)
    if spec.tau_motor is not None:  # measured in hover without payload: the rotor inertia of the model has the largest error
        prop.rotor_inertia *= spec.tau_motor / lo.tau_m
    # half of the lowest hover rotor frequency, inside the firmware range; INS_GYRO_FILTER is an integer parameter
    gyro_filter_hz = float(min(max(GYRO_FILTER_MIN, round(0.5 * lo.hover_hz)), GYRO_FILTER_MAX))
    lo = _mass_case(spec, prop, factors, derate, 0.0, gyro_filter_hz)
    hi = _mass_case(spec, prop, factors, derate, spec.mass_max - spec.mass_min, gyro_filter_hz)
    arm = float(np.mean([np.linalg.norm(r.position[:2]) for r in spec.rotors]))
    return Vehicle(spec, prop, factors, derate, arm, gyro_filter_hz, lo, hi)


def warnings(vehicle: Vehicle) -> list[str]:
    """Signs of a wrong value in the specification. The vehicle can be correct: these are not errors."""
    spec, out = vehicle.spec, []
    for i, a in enumerate(spec.rotors):
        for j, b in enumerate(spec.rotors[:i]):
            gap = float(np.linalg.norm(a.position - b.position))
            if abs(a.position[2] - b.position[2]) < 0.02 and gap < spec.prop_diameter:
                out.append(f"The propellers of motors {j + 1} and {i + 1} touch: the motors are {1000 * gap:.0f} mm apart, "
                           f"and the propeller diameter is {1000 * spec.prop_diameter:.0f} mm. Check the frame size and the propeller.")
    out = out[:1]  # one pair tells the user
    if vehicle.max.twr < 1.6:
        out.append(f"Low thrust: the maximum thrust is only {vehicle.max.twr:.1f} times the takeoff weight. Check the weight, the motor and the battery.")
    if vehicle.min.twr > 18:
        out.append(f"Very high thrust: {vehicle.min.twr:.0f} times the takeoff weight. Check the weight, the motor and the battery.")
    tip = float(vehicle.prop.omega(1.0)) * spec.prop_diameter / 2
    if tip > 260:
        out.append(f"Very high propeller speed: {tip:.0f} m/s at the tip. Check the KV, the number of cells and the propeller diameter.")
    return out


ACC_MAX_RANGE = np.radians([1800.0, 1800.0, 720.0])  # upper range of ATC_ACC_R/P/Y_MAX


def accel_limits(case: MassCase):
    """ATC_ACC_x_MAX (rad/s^2): half of the angular acceleration available in hover."""
    return np.minimum(0.5 * case.ka * case.sat, ACC_MAX_RANGE)
