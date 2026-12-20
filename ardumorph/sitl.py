"""ArduCopter or ArduPlane (QuadPlane tailsitter) SITL with an ArduMorph physics plant on the JSON backend.

The plant is a 6-DoF rigid body with the Layer 1 propulsion model, any motor
layout, a payload that can drop in flight and optional arm bending modes.
The built-in SITL frames have none of these.
"""

import json
import math
import os
import socket
import struct
import subprocess
import threading
import time
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from . import aero, export, fixedwing, physics, sim
from . import params as table
from .frames import motor_channels
from .sim import FLEX_DAMPING, FLEX_GAIN


def _mavutil():
    try:
        from pymavlink import mavutil
    except ImportError as error:
        raise RuntimeError("pymavlink is required for SITL flights; install it with `pip install 'ardumorph[sitl]'`") from error
    return mavutil

LINEAR_DRAG = 0.25  # 1/s, keeps free flight speeds bounded. A vehicle with a wing has the aero.py drag in its place.
COPTER_MODES = {"STABILIZE": 0, "ALT_HOLD": 2, "GUIDED": 4, "LOITER": 5, "AUTOTUNE": 15, "SYSTEMID": 25}
PLANE_MODES = {"MANUAL": 0, "FBWA": 5, "FBWB": 6, "CRUISE": 7, "AUTO": 10, "RTL": 11, "LOITER": 12, "TAKEOFF": 13, "QSTABILIZE": 17, "QHOVER": 18, "QLOITER": 19}
IMU_HZ = 1000.0  # gyro sample rate of SITL
SENSOR_HZ = 400.0  # a vibration above this frequency would alias in the SITL gyro. A real gyro removes it.
SYSID_SWITCH = 7  # index of RC8 in Sitl.rc; RC8_OPTION = 184 starts and stops a chirp in ArduPlane
DEFAULT_SERVO_TAU = 0.02  # s, default first-order servo actuator time constant
DEFAULT_SERVO_RATE_DPS = 300.0  # deg/s, default servo slew rate limit


def _rot_x(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _rot_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _channel_map(servo_params: dict[str, int]) -> dict[int, int]:
    """Map ArduPilot SERVOx_FUNCTION numbers to 0-based PWM channel indices."""
    out: dict[int, int] = {}
    for key, val in servo_params.items():
        if key.startswith("SERVO") and key.endswith("_FUNCTION"):
            fn = int(val)
            if fn > 0:
                ch = int(key[5:-9]) - 1
                out.setdefault(fn, ch)
    return out


@dataclass
class _ServoActuator:
    """Rate-limited first-order servo actuator mapping PWM [pwm_min, pwm_max] to angle [lo, hi] (rad)."""

    channel: int
    lo: float
    hi: float
    tau: float = DEFAULT_SERVO_TAU
    rate_max: float = math.radians(DEFAULT_SERVO_RATE_DPS)
    pwm_min: float = 1000.0
    pwm_max: float = 2000.0
    pwm_trim: float = 1500.0
    bipolar: bool = True
    angle: float = 0.0

    def step(self, pwm, dt: float) -> float:
        raw = float(pwm[self.channel]) if self.channel < len(pwm) else self.pwm_trim
        if self.bipolar:
            span = max((self.pwm_max - self.pwm_trim) if raw >= self.pwm_trim else (self.pwm_trim - self.pwm_min), 1.0)
            u = max(-1.0, min(1.0, (raw - self.pwm_trim) / span))
            cmd = u * self.hi if u >= 0.0 else -u * self.lo
        else:
            span = max(self.pwm_max - self.pwm_min, 1.0)
            u = max(0.0, min(1.0, (raw - self.pwm_min) / span))
            cmd = self.lo + u * (self.hi - self.lo)
        rate = (cmd - self.angle) / max(self.tau, dt)
        rate = max(-self.rate_max, min(self.rate_max, rate))
        self.angle = max(self.lo, min(self.hi, self.angle + rate * dt))
        return self.angle


# Firmware setup of a single-rotor helicopter in SITL (arducopter-heli): H1 swashplate (SERVO1 roll, SERVO2 pitch, SERVO3
# collective), SERVO4 tail pitch servo, SERVO8 rotor speed controller, motor interlock on RC8.
HELI_PARAMS = {
    "H_SW_TYPE": 1, "H_SW_COL_DIR": 0, "H_COL_MIN": 1000, "H_COL_MAX": 2000, "H_COL_ANG_MIN": -2.0, "H_COL_ANG_MAX": 12.0,
    "H_COL_ZERO_THRST": 0.0, "H_TAIL_TYPE": 0, "H_RSC_MODE": 2, "H_RSC_SETPOINT": 70,
    "H_RSC_RAMP_TIME": 1, "H_RSC_RUNUP_TIME": 2,
    "SERVO1_FUNCTION": 33, "SERVO2_FUNCTION": 34, "SERVO3_FUNCTION": 35, "SERVO4_FUNCTION": 36, "SERVO8_FUNCTION": 31,
    **{f"SERVO{i}_REVERSED": 0 for i in (1, 2, 3, 4, 8)}, "RC8_OPTION": 32,
}
HELI_SPOOL_TAU = 0.5  # s, time constant of the head speed toward the governor set point


class _HeliRotor:
    """Single main rotor and tail rotor in time: the model of physics._heli_mass_case (flapping, hub stiffness, thrust
    tilt, tail rotor), driven by the servo outputs of HELI_PARAMS. One unit of firmware roll or pitch output gives
    cyclic_max * 4500 / H_CYC_MAX of blade pitch: the full cyclic comes at the output H_CYC_MAX / 4500."""

    def __init__(self, vehicle: physics.Vehicle, params: dict):
        h = vehicle.spec.heli
        self.h, self.params = h, params
        r_tip = h.rotor_diameter / 2
        self.omega0 = h.head_rpm * 2 * math.pi / 60
        i_blade = h.blade_mass * r_tip**2 / 3
        gamma = physics.RHO * h.blade_chord * 5.73 * r_tip**4 / max(i_blade, 1e-9)
        self.tau_flap = 16.0 / max(gamma * self.omega0, 1e-3)
        self.area = math.pi * r_tip**2
        self.t_max = 0.5 * physics.RHO * self.area * (self.omega0 * r_tip) ** 2 * (0.015 * h.collective_max / math.radians(12.0))
        sigma = h.blades * h.blade_chord / (math.pi * r_tip)
        lam = math.sqrt(vehicle.max.mass * physics.G / (2 * physics.RHO * self.area)) / (self.omega0 * r_tip)
        # heave damping of a hovering rotor (Padfield): dT/dw = 2 a s rho (Omega R) A / (16 lambda + a s)
        self.heave = 2 * 5.73 * sigma * physics.RHO * self.omega0 * r_tip * self.area / (16 * lam + 5.73 * sigma)
        weight = vehicle.max.mass * physics.G
        if h.hub_stiffness is not None:
            self.hub_k = h.hub_stiffness
        elif h.head_type == "teetering":
            self.hub_k = 0.05 * weight * r_tip
        else:
            self.hub_k = 0.05 * h.blades * i_blade * self.omega0**2
        self.tail_arm = h.tail_arm or 1.2 * r_tip
        q_hover = weight * math.sqrt(weight / (2 * physics.RHO * self.area)) / (self.omega0 * physics.FIGURE_OF_MERIT)
        t_tail_hover = q_hover / self.tail_arm
        self.t_tail = h.tail_thrust_max or 3.0 * t_tail_hover
        v_i_tail = math.sqrt(max(t_tail_hover, 0.1) / (2 * physics.RHO * math.pi * (0.2 * r_tip) ** 2))
        self.tail_damp = t_tail_hover / max(v_i_tail, 1.0) * self.tail_arm**2
        self.hub = np.array([0.0, 0.0, -h.rotor_height])  # from the CG
        self.servo = np.array([0.0, 0.0, 0.0, 0.0])  # roll, pitch (firmware output), collective (0 to 1), tail (-1 to 1)
        self.beta = np.zeros(2)  # tip-path plane tilt from the shaft: right, back (rad)
        self.rotor = 0.0  # rad/s
        self.moment = np.zeros(3)

    def _theta(self, col):
        lo, hi = self.params["H_COL_ANG_MIN"], self.params["H_COL_ANG_MAX"]
        return math.radians(lo + col * (hi - lo))

    def thrust(self, col, climb=0.0, rotor=None):
        n = (self.omega0 if rotor is None else rotor) / self.omega0
        return self.t_max * n * n * self._theta(col) / self.h.collective_max - self.heave * n * climb

    def torque(self, thrust, rotor=None):
        """N m, the main rotor torque (induced power over the figure of merit)."""
        t = abs(thrust)
        return t * math.sqrt(t / (2 * physics.RHO * self.area)) / ((self.omega0 if rotor is None else max(rotor, 1.0)) * physics.FIGURE_OF_MERIT)

    def col_hover(self, mass):
        """Collective servo position (0 to 1) of a hover at head speed."""
        lo, hi = self.params["H_COL_ANG_MIN"], self.params["H_COL_ANG_MAX"]
        theta = math.degrees(self.h.collective_max) * mass * physics.G / self.t_max
        return (theta - lo) / (hi - lo)

    def tail_trim(self, mass):
        """Tail servo position (-1 to 1) that holds the main rotor torque in a hover at head speed."""
        return self.torque(mass * physics.G) / (self.t_tail * self.tail_arm)

    def step(self, pwm, dt, v_body, omega):
        """Force and moment about the CG (body frame)."""
        target = np.array([(pwm[0] - 1500) / 450, (pwm[1] - 1500) / 450,  # H1: PWM = 1500 + 500 x 2 x 0.45 x output (AP_MotorsHeli_Swash)
                           (pwm[2] - self.params["H_COL_MIN"]) / (self.params["H_COL_MAX"] - self.params["H_COL_MIN"]),
                           (pwm[3] - 1500) / 500])
        self.servo += (target - self.servo) * min(dt / self.h.servo_tau, 1.0)
        rsc = (pwm[7] - 1000) / 1000 / (self.params["H_RSC_SETPOINT"] / 100)
        self.rotor += (self.omega0 * min(max(rsc, 0.0), 1.0) - self.rotor) * min(dt / HELI_SPOOL_TAU, 1.0)
        n = self.rotor / self.omega0
        cyclic = self.servo[:2] * self.h.cyclic_max * 4500 / self.h.cyc_max * n * n
        # the tip-path plane follows the cyclic with the flapping lag and stays behind the body rotation
        self.beta += ((cyclic - self.beta) / self.tau_flap - omega[:2]) * dt
        thrust = self.thrust(self.servo[2], -v_body[2], self.rotor)
        rotor_force = thrust * np.array([-self.beta[1], self.beta[0], -1.0])
        tail = self.t_tail * n * n * self.servo[3]
        yaw = tail * self.tail_arm - self.tail_damp * omega[2] - self.torque(thrust, self.rotor)
        self.moment = aero.cross(self.hub, rotor_force) + np.array([self.hub_k * n * n * self.beta[0], self.hub_k * n * n * self.beta[1], yaw])
        return rotor_force + np.array([0.0, -tail, 0.0]), self.moment


def _rotation(q):
    """Body frame to NED frame."""
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


@dataclass
class Rough:
    """A plant that is not the model of the tuner: gyro noise, rotor vibration, an arm bending mode, and errors in the airframe model.

    The sizes of the airframe errors are standard deviations of the logarithm, or of the CG as a fraction of the arm length.
    thrust: from the 182 static tests of docs/results.md (median error 10 %, 90th percentile 25 %). The others are estimates.
    """

    seed: int
    noise: float = 0.03  # rad/s for each 400 Hz sample, as in the cost of the tuner
    vibration: float = 0.2  # rad/s in hover: the rotors together, once per revolution, on each axis
    flex: bool = True  # a bending mode between the soft and the stiff frame of the tuner
    airframe: bool = True  # errors in thrust, torque, inertia, rotor inertia and CG
    thrust: float = 0.148
    inertia: float = 0.15  # of the mean square distance of the mass along each axis, not of Ixx, Iyy, Izz
    rotor: float = 0.20
    cg: float = 0.03
    voltage_sag: float = 0.08  # fractional bus voltage drop at 100% average motor duty
    spindown_factor: float = 0.6  # scale on the braking (negative) motor torque: 1 is full active braking, 0 a freewheeling ESC
    delay_ms: tuple[float, float] = (2.0, 8.0)  # ESC/PWM transport latency range (ms)
    gust: float = 0.05  # external random-walk disturbance moment (fraction of hover thrust * arm length)


class Airframe:
    def __init__(self, vehicle: physics.Vehicle, payload: float, flex_hz: float = 0.0, view_pitch: float = 0.0,
                 rough: Rough | None = None, servo_map: dict[str, int] | None = None):
        """view_pitch (rad): pitch of the hover frame (the spec frame) from the firmware body frame. 90 deg for a tailsitter.
        servo_map: optional dict of SERVOx_FUNCTION parameters (defaults to export.servo_functions(vehicle.spec))."""
        self._lock = threading.RLock()
        self.rough, self.spread_factor, self.cg_error = rough, np.ones(3), np.zeros(3)
        self.delay_s = 0.0
        self._delay_queue: deque[np.ndarray] = deque()
        self._delay_dt: float | None = None
        self._gust = np.zeros(3)
        if rough:
            # draws first, in a fixed order: the same seed gives the same airframe with and without the other effects
            draws = np.random.default_rng(rough.seed).normal(size=8)
            flex = np.random.default_rng(rough.seed + 1).uniform(1, 2)
            self._rng = np.random.default_rng(rough.seed + 2)
            lo_ms, hi_ms = rough.delay_ms
            self.delay_s = float(np.random.default_rng(rough.seed + 3).uniform(lo_ms, hi_ms)) / 1000.0 if hi_ms > 0 else 0.0
            if rough.airframe:
                e = lambda x, size: float(np.exp(x * size))
                kt_s, kq_s, jr_s = e(draws[0], rough.thrust), e(draws[1], rough.thrust), e(draws[2], rough.rotor)
                perturb = lambda pr: replace(pr, k_t=pr.k_t * kt_s, k_q=pr.k_q * kq_s, rotor_inertia=pr.rotor_inertia * jr_s)
                prop = perturb(vehicle.prop)
                props = None if vehicle.props is None else [perturb(pr) for pr in vehicle.props]
                vehicle = replace(vehicle, prop=prop, props=props)
                self.spread_factor = np.exp(draws[[4, 3, 5]] * rough.inertia)  # x, y, z; the spread on y sets most of the roll inertia
                self.cg_error = np.array([*draws[6:8], 0.0]) * rough.cg * vehicle.arm_length
            if rough.flex:
                flex_hz = min(flex * physics.FLEX_HZ_M / vehicle.arm_length, 0.45 * SENSOR_HZ)
        self.phase = np.zeros(len(vehicle.spec.rotors))
        self.vehicle, self.prop, self.spec = vehicle, vehicle.prop, vehicle.spec
        if vehicle.props is not None:
            self._volts = np.array([pr.volts for pr in vehicle.props])
            self._kv = np.array([pr.kv for pr in vehicle.props])
            self._res = np.array([pr.resistance for pr in vehicle.props])
            self._i0 = np.array([pr.no_load_current for pr in vehicle.props])
            self._kq = np.array([pr.k_q for pr in vehicle.props])
            self._jr = np.array([pr.rotor_inertia for pr in vehicle.props])
        else:
            p = vehicle.prop
            self._volts, self._kv, self._res, self._i0, self._kq, self._jr = p.volts, p.kv, p.resistance, p.no_load_current, p.k_q, p.rotor_inertia
        c, s = math.cos(view_pitch), math.sin(view_pitch)
        self.to_hover = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])  # firmware body frame to hover frame (AP_AHRS_View)
        self.view_quat = np.array([math.cos(view_pitch / 2), 0.0, math.sin(view_pitch / 2), 0.0])
        self.flex_hz = flex_hz
        self.set_payload(payload)
        self.pos, self.vel = np.zeros(3), np.zeros(3)
        self.wind = np.zeros(3)  # m/s, NED velocity of the air mass (a gust test sets it in flight)
        self.quat = np.array([1.0, 0.0, 0.0, 0.0])
        self.omega = np.zeros(3)
        self.rotor = np.zeros(len(self.spec.rotors))  # rad/s
        self.flex = np.zeros((3, 2))  # per axis: deflection, rate
        self.gyro, self.accel_body = np.zeros(3), np.array([0.0, 0.0, -physics.G])
        self.time = 0.0
        self._flex_dt = None
        spec = self.spec
        self._has_actuators = bool(
            spec.frame_class in physics.NON_MATRIX_FRAMES
            or spec.surfaces
            or (spec.vtol is not None and spec.vtol.kind in ("quadplane", "tiltrotor", "tailsitter"))
            or (spec.wings and not spec.rotors)
        )
        self.servo_functions: dict[int, int] = {}
        self.cruise_rotor = 0.0
        self.heli = _HeliRotor(vehicle, HELI_PARAMS) if spec.heli is not None and not spec.heli.dual_separation else None
        if self._has_actuators:
            self._init_actuators(export.servo_functions(spec) if servo_map is None else servo_map)

    def _init_actuators(self, servo_params: dict[str, int]):
        """Build PWM channel maps and rate-limited first-order servo actuators from exported SERVOx_FUNCTION values."""
        spec = self.spec
        fn_to_ch = _channel_map(servo_params)
        self.servo_functions = fn_to_ch
        self._base_axes = np.array([r.axis for r in spec.rotors], dtype=float) if spec.rotors else np.zeros((0, 3))
        self.rotor_axes = self._base_axes.copy()

        # Rotor motor PWM channels in spec.rotors order
        self._motor_ch: list[int] = []
        if spec.rotors:
            if spec.frame_class == 8:
                self._motor_ch = [fn_to_ch[37]]
            elif spec.frame_class == 9:
                self._motor_ch = [fn_to_ch[37 if r.spin > 0 else 38] for r in spec.rotors]
            elif spec.frame_class == 10:
                self._motor_ch = [fn_to_ch[73 if r.position[1] < 0 else 74] for r in spec.rotors]
            else:
                self._motor_ch = [fn_to_ch[export._motor_servo_function(ch)] for ch in motor_channels(spec.frame_class, len(spec.rotors))]

        # Forward cruise motor (pure planes and QuadPlanes with k_throttle = 70)
        self._cruise_ch: int | None = None
        self._cruise_prop = self.prop
        if 70 in fn_to_ch and (not spec.rotors or (spec.vtol is not None and spec.vtol.kind == "quadplane")):
            self._cruise_ch = fn_to_ch[70]
            self._cruise_prop = aero.forward_prop(self.vehicle, self.prop)

        # Tricopter tail yaw servo (k_motor7 = 39)
        self._yaw_servo: tuple[int, _ServoActuator, float] | None = None
        if spec.frame_class == 7 and 39 in fn_to_ch:
            ys = spec.yaw_servo
            max_rad = ys.max_deflection if ys else math.radians(30.0)
            tau = ys.tau_servo if ys else DEFAULT_SERVO_TAU
            idx = ys.motor_index if ys else 2
            sign = -1.0 if spec.rotors[idx].position[0] < 0 else 1.0
            self._yaw_servo = (idx, _ServoActuator(fn_to_ch[39], lo=-max_rad, hi=max_rad, tau=tau), sign)

        # Bicopter tilt servos (k_tiltMotorLeft = 75, k_tiltMotorRight = 76)
        self._bicopter_servos: list[tuple[int, _ServoActuator]] = []
        if spec.frame_class == 10 and not (spec.vtol is not None and spec.vtol.kind == "tiltrotor"):  # else: the nacelle servos below
            tl = spec.tilt
            max_rad = tl.max_deflection if tl else math.radians(35.0)
            tau = tl.tau_servo if tl else DEFAULT_SERVO_TAU
            for i, r in enumerate(spec.rotors):
                fn = 75 if r.position[1] < 0 else 76
                if fn in fn_to_ch:
                    self._bicopter_servos.append((i, _ServoActuator(fn_to_ch[fn], lo=-max_rad, hi=max_rad, tau=tau)))

        # Tiltrotor nacelle tilt servos
        self._tilt_servos: list[tuple[list[int], _ServoActuator]] = []
        if spec.vtol is not None and spec.vtol.kind == "tiltrotor":
            vt = spec.vtol
            channels = motor_channels(spec.frame_class, len(spec.rotors))
            tilted = [(i, spec.rotors[i]) for i, ch in enumerate(channels) if vt.tilt_mask & (1 << ch)]
            if vt.tilt_type == 3:
                # Bicopter (export.bicopter_tilt_servo): full forward at 1000 us, up at the trim, back by Q_TILT_YAW_ANGLE at
                # 2000 us. Hover pitch and yaw tilt both motors about the pitch axis, as the Copter bicopter servos above
                # (positive angle: back).
                yaw_deg, trim = export.bicopter_tilt_servo(spec)
                rate_max = math.radians(max(vt.tilt_rate_dps, DEFAULT_SERVO_RATE_DPS))
                for i, r in tilted:
                    fn = 75 if r.position[1] < 0 else 76
                    if fn in fn_to_ch:
                        act = _ServoActuator(fn_to_ch[fn], lo=-math.radians(90.0), hi=math.radians(yaw_deg), tau=spec.tilt.tau_servo,
                                             rate_max=rate_max, pwm_trim=float(trim))
                        self._bicopter_servos.append((i, act))
            elif vt.tilt_type == 2:
                yaw_deg = vt.tilt_yaw_angle_deg if vt.tilt_yaw_angle_deg is not None else 30.0
                lo, hi = -math.radians(yaw_deg), math.radians(90.0)
                rate_max = math.radians(max(vt.tilt_rate_dps, DEFAULT_SERVO_RATE_DPS))
                has_front_lr = any(r.position[0] >= 0 and abs(r.position[1]) > 1e-3 for _, r in tilted)
                has_rear_lr = any(r.position[0] < 0 and abs(r.position[1]) > 1e-3 for _, r in tilted)
                by_fn: dict[int, list[int]] = {}
                for i, r in tilted:
                    if abs(r.position[1]) <= 1e-3:
                        fn = 45
                    elif has_front_lr and has_rear_lr and r.position[0] < 0:
                        fn = 46 if r.position[1] < 0 else 47
                    else:
                        fn = 75 if r.position[1] < 0 else 76
                    by_fn.setdefault(fn, []).append(i)
                for fn, idxs in by_fn.items():
                    if fn in fn_to_ch:
                        act = _ServoActuator(fn_to_ch[fn], lo=lo, hi=hi, tau=vt.tilt_tau, rate_max=rate_max, bipolar=False, angle=0.0)
                        self._tilt_servos.append((idxs, act))
            elif 41 in fn_to_ch:
                act = _ServoActuator(fn_to_ch[41], lo=0.0, hi=math.radians(90.0), tau=vt.tilt_tau,
                                     rate_max=math.radians(vt.tilt_rate_dps), bipolar=False, angle=0.0)
                self._tilt_servos.append(([i for i, _ in tilted], act))

        # SingleCopter / CoaxCopter prop-wash vanes (MOT_1..4 = functions 33..36)
        self._vane_servos: list[_ServoActuator] = []
        if spec.frame_class in (8, 9):
            vn = spec.vanes
            max_rad = vn.max_deflection if vn else math.radians(30.0)
            tau = vn.tau_servo if vn else DEFAULT_SERVO_TAU
            self._vane_servos = [_ServoActuator(fn_to_ch[33 + k], lo=-max_rad, hi=max_rad, tau=tau) for k in range(4) if (33 + k) in fn_to_ch]

        # Fixed-wing control surfaces
        self._surface_items: list[dict] = []
        y_frac = aero._STRIP_FRAC
        abs_frac = np.abs(y_frac) * 2.0
        for s in spec.surfaces:
            w = spec.wings[s.wing]
            _, _, _, aspect, _, _, normal_s = aero._wing_geom(
                float(w.span), float(w.area), float(w.incidence), float(getattr(w, "dihedral", 0.0)),
                float(getattr(w, "sweep", 0.0)), float(w.position[0]), float(w.position[1]), float(w.position[2]),
            )
            cl_alpha = aero.SLOPE * 2.0 * math.pi * aspect / (2.0 + math.sqrt(4.0 + aspect**2))
            cl_delta = cl_alpha * fixedwing.glauert_tau_f(s.chord_fraction)
            cm_delta = fixedwing.glauert_cm_delta(s.chord_fraction, cl_alpha)
            span_coord = (y_frac + 0.5) if s.kind == "rudder" else abs_frac
            mask = (span_coord >= s.span_fraction[0]) & (span_coord <= s.span_fraction[1])
            item = {"wing": s.wing, "kind": s.kind, "mask": mask, "cl_delta": cl_delta, "cm_delta": cm_delta,
                    "chord_fraction": s.chord_fraction, "left_mask": mask & (y_frac < 0), "right_mask": mask & (y_frac > 0)}
            if s.kind == "aileron" and 4 in fn_to_ch:
                item["act"] = _ServoActuator(fn_to_ch[4], lo=-s.max_deflection, hi=s.max_deflection, tau=s.tau_servo)
                self._surface_items.append(item)
            elif s.kind == "elevator" and 19 in fn_to_ch:
                item["act"] = _ServoActuator(fn_to_ch[19], lo=-s.max_deflection, hi=s.max_deflection, tau=s.tau_servo)
                self._surface_items.append(item)
            elif s.kind == "rudder" and 21 in fn_to_ch:
                item["act"] = _ServoActuator(fn_to_ch[21], lo=-s.max_deflection, hi=s.max_deflection, tau=s.tau_servo)
                item["sign"] = 1.0 if normal_s[0, 1] <= 0.0 else -1.0
                self._surface_items.append(item)
            elif s.kind == "elevon" and 77 in fn_to_ch and 78 in fn_to_ch:
                item["act_l"] = _ServoActuator(fn_to_ch[77], lo=-s.max_deflection, hi=s.max_deflection, tau=s.tau_servo)
                item["act_r"] = _ServoActuator(fn_to_ch[78], lo=-s.max_deflection, hi=s.max_deflection, tau=s.tau_servo)
                self._surface_items.append(item)
            elif s.kind == "ruddervator" and abs(w.position[1]) <= 1e-3 and 79 in fn_to_ch and 80 in fn_to_ch:
                # one centered V-tail wing: its left half is VTAIL_LEFT, its right half VTAIL_RIGHT (as the elevons)
                item["act_l"] = _ServoActuator(fn_to_ch[79], lo=-s.max_deflection, hi=s.max_deflection, tau=s.tau_servo)
                item["act_r"] = _ServoActuator(fn_to_ch[80], lo=-s.max_deflection, hi=s.max_deflection, tau=s.tau_servo)
                self._surface_items.append(item)
            elif s.kind == "ruddervator":
                is_right = (w.position[1] > 0.0) if abs(w.position[1]) > 1e-3 else (w.dihedral > 0.0)
                fn = 80 if is_right else 79
                if fn in fn_to_ch:
                    item["act"] = _ServoActuator(fn_to_ch[fn], lo=-s.max_deflection, hi=s.max_deflection, tau=s.tau_servo)
                    self._surface_items.append(item)

    def _step_actuators(self, pwm, dt: float):
        """Advance all servo actuators and return (rotor_axes_or_None, wing_deltas_or_None)."""
        axes = None
        if self._yaw_servo is not None or self._bicopter_servos or self._tilt_servos:
            axes = self._base_axes.copy()
            if self._yaw_servo is not None:
                idx, act, sign = self._yaw_servo
                ang = act.step(pwm, dt)
                axes[idx] = _rot_x(sign * ang) @ self._base_axes[idx]
            for idx, act in self._bicopter_servos:
                ang = act.step(pwm, dt)
                axes[idx] = _rot_y(ang) @ self._base_axes[idx]
            for idxs, act in self._tilt_servos:
                ang = act.step(pwm, dt)
                rot_t = _rot_y(-ang)
                for idx in idxs:
                    axes[idx] = rot_t @ self._base_axes[idx]
            self.rotor_axes = axes

        for act in self._vane_servos:
            act.step(pwm, dt)

        wing_deltas = None
        if self._surface_items:
            n_w = len(self.spec.wings)
            d_cl = [np.zeros(aero.STRIPS) for _ in range(n_w)]
            d_cm = [np.zeros(aero.STRIPS) for _ in range(n_w)]
            d_cd = [np.zeros(aero.STRIPS) for _ in range(n_w)]
            for item in self._surface_items:
                wi = item["wing"]
                kind = item["kind"]
                cl_d, cm_d, cf = item["cl_delta"], item["cm_delta"], item["chord_fraction"]
                if kind == "aileron":
                    ang = item["act"].step(pwm, dt)
                    lm, rm = item["left_mask"], item["right_mask"]
                    d_cl[wi][lm] += cl_d * ang
                    d_cl[wi][rm] -= cl_d * ang
                    d_cm[wi][lm] += cm_d * ang
                    d_cm[wi][rm] -= cm_d * ang
                    drag_d = 0.9 * cf * math.sin(ang) ** 2
                    d_cd[wi][item["mask"]] += drag_d
                elif kind == "elevon" or "act_l" in item:  # elevons and the halves of a centered V-tail
                    ang_l = item["act_l"].step(pwm, dt)
                    ang_r = item["act_r"].step(pwm, dt)
                    lm, rm = item["left_mask"], item["right_mask"]
                    d_cl[wi][lm] += cl_d * (-ang_l)
                    d_cl[wi][rm] += cl_d * (-ang_r)
                    d_cm[wi][lm] += cm_d * (-ang_l)
                    d_cm[wi][rm] += cm_d * (-ang_r)
                    d_cd[wi][lm] += 0.9 * cf * math.sin(ang_l) ** 2
                    d_cd[wi][rm] += 0.9 * cf * math.sin(ang_r) ** 2
                elif kind == "rudder":
                    ang = item["act"].step(pwm, dt) * item["sign"]
                    m = item["mask"]
                    d_cl[wi][m] += cl_d * ang
                    d_cm[wi][m] += cm_d * ang
                    d_cd[wi][m] += 0.9 * cf * math.sin(ang) ** 2
                else:  # elevator, ruddervator: positive PWM = trailing edge UP = negative aerodynamic delta
                    ang = item["act"].step(pwm, dt)
                    m = item["mask"]
                    d_cl[wi][m] += cl_d * (-ang)
                    d_cm[wi][m] += cm_d * (-ang)
                    d_cd[wi][m] += 0.9 * cf * math.sin(ang) ** 2
            wing_deltas = [(d_cl[i], d_cm[i], d_cd[i]) for i in range(n_w)]
        return axes, wing_deltas

    def _step_cruise_motor(self, pwm, dt: float, v_body: np.ndarray) -> np.ndarray:
        """Advance forward cruise motor (k_throttle = 70) and return body-frame thrust force [Fx, 0, 0]."""
        raw = float(pwm[self._cruise_ch]) if self._cruise_ch < len(pwm) else 1000.0
        duty = max(0.0, min(1.0, (raw - 1000.0) / 1000.0))
        cp = self._cruise_prop
        torque = ((duty * cp.volts - self.cruise_rotor / cp.kv) / cp.resistance - cp.no_load_current) / cp.kv
        pitch = cp.pitch if cp.pitch > 0 else self.spec.prop_pitch
        net = torque - float(aero.inflow_torque(cp.k_q, self.cruise_rotor, float(v_body[0]), pitch))
        self.cruise_rotor = max(self.cruise_rotor + (net / cp.rotor_inertia) * dt, 0.0)
        thrust = cp.k_t * self.cruise_rotor**2
        thrust = max(thrust - cp.k_t * self.cruise_rotor * float(v_body[0]) * 2.0 * math.pi / (aero.ZERO_THRUST_ADVANCE * pitch), 0.0)
        return np.array([thrust, 0.0, 0.0])

    def _vane_loads(self) -> tuple[np.ndarray, np.ndarray]:
        """Force and moment about CG from the 4 prop-wash vanes of SingleCopter (8) or CoaxCopter (9)."""
        spec = self.spec
        vn, d_prop = spec.vanes, spec.prop_diameter
        area = vn.area if vn else 0.35 * d_prop**2
        arm_v = vn.arm if vn else 0.6 * d_prop
        aspect = vn.aspect if vn else 1.5
        k_t = self.prop.k_t if self.vehicle.props is None else np.array([pr.k_t for pr in self.vehicle.props])
        t_total = float(np.sum(self.vehicle.derate * k_t * self.rotor**2))
        if t_total <= 1e-6:
            return np.zeros(3), np.zeros(3)
        v_slip = math.sqrt(t_total / (physics.RHO * math.pi * (0.5 * d_prop) ** 2))
        a_v = 2.0 * math.pi * aspect / (2.0 + math.sqrt(4.0 + aspect**2))
        q_s = 0.5 * physics.RHO * v_slip**2 * area * a_v
        d0, d1, d2, d3 = (act.angle for act in self._vane_servos)
        f0, f1, f2, f3 = q_s * d0, q_s * d1, q_s * d2, q_s * d3
        force = np.array([f1 - f3, f2 - f0, 0.0])
        moment = np.array([arm_v * (f0 - f2), arm_v * (f1 - f3), -0.5 * arm_v * (f0 + f1 + f2 + f3)])
        return force, moment

    def __getstate__(self):  # worker processes (upset.check) get a copy: a lock does not pickle
        state = self.__dict__.copy()
        state.pop("_lock", None)
        return state

    def __setstate__(self, state):
        self.__dict__.update(state)
        self._lock = threading.RLock()

    def set_payload(self, payload: float):
        with self._lock:
            self.mass, self.cg, self.inertia = physics.mass_properties(self.spec, payload)
            self.cg = self.cg + self.cg_error
            # The errors are on the mean square distance of the mass along each axis, not on the inertia: Izz > Ixx + Iyy is not possible for a rigid body.
            spread = np.trace(self.inertia) / 2 * np.eye(3) - self.inertia
            spread = spread * np.sqrt(np.outer(self.spread_factor, self.spread_factor))
            self.inertia = np.trace(spread) * np.eye(3) - spread
            self.inertia_inv = np.linalg.inv(self.inertia)

    def scale_inertia(self, inverse: float):
        """Divide the inertia by `inverse` (the inverse inertia is multiplied by it), atomically with the plant step."""
        with self._lock:
            self.inertia = self.inertia / inverse
            self.inertia_inv = self.inertia_inv * inverse

    def _flex_step(self, accel, dt):
        if self._flex_dt != dt:
            wf = 2 * math.pi * self.flex_hz
            m = np.array([[0, 1, 0], [-wf * wf, -2 * FLEX_DAMPING * wf, 2 * FLEX_DAMPING * FLEX_GAIN], [0, 0, 0]])
            self._flex_matrix = sim.expm(m * dt)
            self._flex_dt = dt
        state = np.column_stack([self.flex, accel]) @ self._flex_matrix.T
        self.flex = state[:, :2]

    def step(self, pwm, dt):
        if self.heli is not None:
            rot = _rotation(self.quat)
            force_body, moment = self.heli.step(pwm, dt, rot.T @ (self.vel - self.wind), self.omega)
        else:
            if self._has_actuators:
                if len(self.rotor) > 0:
                    raw_m = np.array([pwm[ch] if ch < len(pwm) else 1000.0 for ch in self._motor_ch], dtype=float)
                    duty = np.clip((raw_m - 1000.0) / 1000.0, 0.0, 1.0)
                else:
                    duty = np.zeros(0, dtype=float)
            else:
                duty = np.clip((np.asarray(pwm[: len(self.rotor)], dtype=float) - 1000) / 1000, 0, 1)
            if len(self.rotor) > 0:
                if self.delay_s > 0:
                    steps = max(0, int(round(self.delay_s / dt)))
                    if self._delay_dt != dt:
                        self._delay_queue = deque([np.zeros_like(duty) for _ in range(steps)], maxlen=steps + 1)
                        self._delay_dt = dt
                    if steps > 0:
                        self._delay_queue.append(duty)
                        duty = self._delay_queue.popleft()
                volts = self._volts
                if self.rough and self.rough.voltage_sag > 0:
                    volts = volts * max(0.7, 1.0 - self.rough.voltage_sag * float(np.mean(duty)))
                torque = ((duty * volts - self.rotor / self._kv) / self._res - self._i0) / self._kv
                if self.rough and 0 <= self.rough.spindown_factor < 1:
                    # an ESC without full active braking: a weaker negative (braking) motor torque. The propeller drag is unchanged,
                    # and a small slow-down in hover, where the motor still drives, is not affected.
                    torque = np.where(torque < 0, torque * self.rough.spindown_factor, torque)
                net = torque - self._kq * self.rotor**2
                rotor_accel = net / self._jr
                self.rotor = np.maximum(self.rotor + rotor_accel * dt, 0.0)
            else:
                rotor_accel = np.zeros(0, dtype=float)

            rot = _rotation(self.quat)
            v_body = rot.T @ (self.vel - self.wind)
            if self._has_actuators:
                rotor_axes, wing_deltas = self._step_actuators(pwm, dt)
                force_body, moment = aero.loads(self.vehicle, self.cg, v_body, self.omega, self.rotor, rotor_accel,
                                                rotor_axes=rotor_axes, wing_deltas=wing_deltas)
                if self._cruise_ch is not None:
                    force_body = force_body + self._step_cruise_motor(pwm, dt, v_body)
                if self._vane_servos:
                    vf, vm = self._vane_loads()
                    force_body = force_body + vf
                    moment = moment + vm
            else:
                force_body, moment = aero.loads(self.vehicle, self.cg, v_body, self.omega, self.rotor, rotor_accel)
        if self.rough and self.rough.gust > 0:
            tau_g = 0.5  # s, correlation time of external wind gust moment
            decay = math.exp(-dt / tau_g)
            sigma = self.rough.gust * (self.mass * physics.G * self.vehicle.arm_length) * 0.15
            self._gust = decay * self._gust + math.sqrt(max(0.0, 1.0 - decay * decay)) * sigma * self._rng.normal(size=3)
            moment = moment + self._gust
        accel = rot @ force_body / self.mass
        if not self.spec.wings:
            accel = accel - LINEAR_DRAG * (self.vel - self.wind)
        accel_total = accel + np.array([0.0, 0.0, physics.G])
        on_ground = self.pos[2] >= 0 and accel_total[2] >= 0
        if on_ground:
            self.pos[2] = 0.0
            if self._has_actuators and self.spec.wings and not self.spec.rotors:
                # Runway roll for fixed-wing planes: allow horizontal acceleration and nose-up rotation for takeoff.
                self.vel[2] = 0.0
                ground_accel = np.array([accel[0], accel[1], 0.0])
                speed_h = float(np.hypot(self.vel[0], self.vel[1]))
                if speed_h > 0.05:
                    ground_accel[:2] -= 0.03 * physics.G * self.vel[:2] / speed_h
                self.vel[:2] += ground_accel[:2] * dt
                self.pos[:2] += self.vel[:2] * dt
                pitch_acc = float((self.inertia_inv @ moment)[1])
                pitch_now = math.asin(max(-1.0, min(1.0, 2.0 * (self.quat[0] * self.quat[2] - self.quat[3] * self.quat[1]))))
                if pitch_acc > 0.0 or pitch_now > 0.0:
                    self.omega = np.array([0.0, max(0.0 if pitch_now <= 0.0 else -2.0, min(2.0, self.omega[1] + pitch_acc * dt)), 0.0])
                    w, x, y, z = self.quat
                    oy = self.omega[1]
                    self.quat += 0.5 * dt * np.array([-y * oy, -z * oy, w * oy, x * oy])
                    self.quat /= math.sqrt(self.quat @ self.quat)
                else:
                    self.omega[:] = 0.0
                self.accel_body = rot.T @ np.array([ground_accel[0], ground_accel[1], -physics.G])
                thrust_accel = np.zeros(3)
            else:
                self.vel[:] = 0.0
                self.omega[:] = 0.0
                self.accel_body = rot.T @ np.array([0.0, 0.0, -physics.G])
                thrust_accel = np.zeros(3)
        else:
            thrust_accel = self.inertia_inv @ moment
            self.omega += (thrust_accel - self.inertia_inv @ aero.cross(self.omega, self.inertia @ self.omega)) * dt
            self.vel += accel_total * dt
            self.pos += self.vel * dt
            self.accel_body = rot.T @ accel
            w, x, y, z = self.quat
            ox, oy, oz = self.omega
            self.quat += 0.5 * dt * np.array([-x * ox - y * oy - z * oz, w * ox + y * oz - z * oy,
                                              w * oy - x * oz + z * ox, w * oz + x * oy - y * ox])
            self.quat /= math.sqrt(self.quat @ self.quat)  # np.linalg.norm of a vector, without its overhead
        if self.flex_hz > 0:
            self._flex_step(thrust_accel, dt)
        self.gyro = self.omega + self.flex[:, 1]
        if self.rough:
            self._vibrate(dt)
        self.time += dt

    def _vibrate(self, dt):
        """Rotor imbalance and white noise on the gyro."""
        self.phase = (self.phase + self.rotor * dt) % (2 * math.pi)
        hover = 2 * math.pi * self.vehicle.min.hover_hz
        size = (self.rotor / hover) ** 2 * (self.rotor < 2 * math.pi * SENSOR_HZ) * self.rough.vibration / math.sqrt(len(self.rotor))
        tone = np.array([size @ np.sin(self.phase), size @ np.cos(self.phase), size @ np.sin(self.phase + 1.0)])
        self.gyro = self.gyro + tone + self._rng.normal(size=3) * self.rough.noise * math.sqrt(IMU_HZ * sim.DT)

    def json(self) -> bytes:
        w, x, y, z = self.quat
        vw, _, vy, _ = self.view_quat
        quat = [w * vw - y * vy, x * vw - z * vy, y * vw + w * vy, z * vw + x * vy]  # hover attitude times the view rotation
        body = self.to_hover.T
        state = {"timestamp": self.time, "imu": {"gyro": (body @ self.gyro).tolist(), "accel_body": (body @ self.accel_body).tolist()},
                 "position": self.pos.tolist(), "quaternion": quat, "velocity": self.vel.tolist()}
        return ("\n" + json.dumps(state) + "\n").encode()


def serve(airframe: Airframe, port: int, stop: threading.Event):
    """Answer each servo packet from SITL with the next physics state (lock-step)."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    sock.settimeout(0.2)
    last_frame = -1
    while not stop.is_set():
        try:
            data, address = sock.recvfrom(128)
        except socket.timeout:
            continue
        if len(data) != 40:
            continue
        magic, rate, frame, *pwm = struct.unpack("<HHI16H", data)
        if magic != 18458:
            continue
        if frame == last_frame:
            continue  # SITL sends a frame again after 1 s without an answer; a second answer would put it one frame behind
        with airframe._lock:
            airframe.step(pwm, 1.0 / rate)
            last_frame = frame
            reply = airframe.json()
        sock.sendto(reply, address)
    sock.close()


def binary(plane=False, heli=False) -> Path:
    """The arducopter SITL binary, or the arduplane or arducopter-heli binary in the same folder."""
    path = os.environ.get("ARDUMORPH_SITL_BIN")
    if not path or not Path(path).is_file():
        raise RuntimeError("set ARDUMORPH_SITL_BIN to the arducopter SITL binary")
    name = "arduplane" if plane else ("arducopter-heli" if heli else None)
    if name and not Path(path).with_name(name).is_file():
        raise RuntimeError(f"missing {Path(path).with_name(name)}: build it with `./waf {'plane' if plane else 'heli'}`")
    return Path(path).with_name(name) if name else Path(path)


class Sitl:
    """One SITL instance with its plant. Use as a context manager."""

    def __init__(self, vehicle, run_dir, params: dict, script: str | None = None, payload: float | None = None,
                 flex_hz: float = 0.0, speedup: float = 5.0, instance: int = 0, plane: bool | None = None, view_deg: float | None = None, rough: Rough | None = None):
        """params: ArduCopter names. plane: fly ArduPlane as a motor-only QuadPlane tailsitter; the names are translated.
        The default is ArduPlane for a vehicle with a wing.

        view_deg: pitch of the hover frame from the fixed-wing frame of the firmware. The default is the incidence of the reference wing, or 90.
        """
        spec = vehicle.spec
        if spec.frame_class in (11, 13) or (spec.heli is not None and spec.heli.dual_separation):
            raise NotImplementedError(f"the SITL plant has no tandem or quad helicopter (frame_class={spec.frame_class})")
        wings = bool(spec.wings)
        plane = wings if plane is None else plane
        is_pure_plane = wings and not spec.rotors
        is_motor_tailsitter = wings and bool(spec.rotors) and spec.vtol is None and not spec.surfaces
        is_tailsitter = is_motor_tailsitter or (spec.vtol is not None and spec.vtol.kind == "tailsitter")
        if view_deg is None:
            if is_tailsitter:
                view_deg = math.degrees(spec.incidence)
            elif plane and not wings:
                view_deg = 90.0
            else:
                view_deg = 0.0
        heli = spec.heli is not None
        autotest = binary(plane, heli).parents[3] / "Tools/autotest"
        if heli:
            defaults = [autotest / "default_params/copter-heli.parm"]
        elif is_pure_plane:
            defaults = [autotest / "models/plane.parm"]
        elif plane:
            defaults = [autotest / "models/plane.parm", autotest / "default_params/quadplane.parm"]
        else:
            defaults = [autotest / "default_params/copter.parm"]
        for file in defaults:
            if not file.is_file():
                raise RuntimeError(f"missing {file}")
        servo_fns = export.servo_functions(spec)
        self.vehicle = vehicle
        self.run_dir = Path(run_dir)
        self.payload = spec.mass_max - spec.mass_min if payload is None else payload
        self.airframe = Airframe(vehicle, self.payload, flex_hz, math.radians(view_deg) if plane else 0.0, rough, servo_map=servo_fns)
        self.instance = instance
        self.plane = plane
        self.is_pure_plane = is_pure_plane
        self.modes = PLANE_MODES if plane else COPTER_MODES
        self.hover_mode = "FBWB" if is_pure_plane else ("QHOVER" if plane else "ALT_HOLD")

        (self.run_dir / "scripts").mkdir(parents=True, exist_ok=True)
        for old in list(self.run_dir.glob("logs/*")) + [self.run_dir / "eeprom.bin"]:
            old.unlink(missing_ok=True)
        if script:
            (self.run_dir / "scripts/ardumorph.lua").write_text(script, encoding="utf-8")
        n = len(spec.rotors)
        servo_ranges = {}
        if self.airframe._has_actuators:
            for key, fn in servo_fns.items():
                if fn > 0:
                    ch_num = key[5:-9]
                    servo_ranges[f"SERVO{ch_num}_MIN"] = 1000
                    servo_ranges[f"SERVO{ch_num}_MAX"] = 2000
                    if fn in (70, 73, 74) or (fn in range(33, 41) and not (spec.frame_class in (8, 9) and fn <= 36) and not (spec.frame_class == 7 and fn == 39)):
                        servo_ranges[f"SERVO{ch_num}_TRIM"] = 1000
                    elif fn in (75, 76) and spec.vtol is not None and spec.vtol.tilt_type == 3:
                        servo_ranges[f"SERVO{ch_num}_TRIM"] = export.bicopter_tilt_servo(spec)[1]
                    else:
                        servo_ranges[f"SERVO{ch_num}_TRIM"] = 1500
        sim_params = {
            "SIM_BATT_VOLTAGE": spec.cells * spec.cell_v_max,
            "ARMING_SKIPCHK": -1,
            "LOG_DISARMED": 0,
            "LOG_FILE_DSRMROT": 1,
            "LOG_FILE_BUFSIZE": 16000,  # KiB: with the default 200 KiB, a slow disk (WSL /mnt/c) loses log rows
            "SCHED_LOOP_RATE": 400 if spec.controller.fast_rate else int(round(spec.controller.loop_hz)),  # FSTRATE runs the fast loop
            "RC_OVERRIDE_TIME": -1,
            "FLTMODE_CH": 0,
            "BARO_GND_TEMP": 15,  # standard atmosphere, so the firmware air-density gain is 1
            "SCR_ENABLE": 1 if script else 0,
            **servo_fns,
            **servo_ranges,
        }
        if is_pure_plane:
            sim_params |= {
                "LOG_BITMASK": 65535,
                "Q_ENABLE": 0,
                "THR_FAILSAFE": 0,
                f"RC{SYSID_SWITCH + 1}_OPTION": 184,
            }
        elif plane and (spec.vtol is not None or spec.surfaces):
            sim_params |= {
                "LOG_BITMASK": 65535 | 1 << 20,  # all + attitude and QuadPlane PID at the loop rate
                "THR_FAILSAFE": 0,
                f"RC{SYSID_SWITCH + 1}_OPTION": 184,
            }
        elif plane:
            sim_params |= {
                "LOG_BITMASK": 65535 | 1 << 20,  # all + attitude and QuadPlane PID at the loop rate
                **export.plane_setup(n, view_deg, spec.controller.loop_hz, spec.frame_class),
                "THR_FAILSAFE": 0,
                f"RC{SYSID_SWITCH + 1}_OPTION": 184,
            }
        else:
            sim_params |= {
                "LOG_BITMASK": 176126 | 1 | 4096,  # default + fast attitude + PID
                "FS_THR_ENABLE": 0,
                "FS_GCS_ENABLE": 0,
                "FS_EKF_ACTION": 0,
                "PILOT_THR_BHV": 0,
            }
        if heli:
            h, middle = self.airframe.heli, physics.mass_properties(spec, 0.5 * self.payload)[0]
            sim_params |= HELI_PARAMS | {"H_COL_HOVER": round(h.col_hover(middle), 3), "H_YAW_TRIM": round(h.tail_trim(middle), 3),
                                         "H_CYC_MAX": round(spec.heli.cyc_max)}
        flight = dict(params)
        if params.get("INS_HNTCH_ENABLE"):
            flight |= export.notch(vehicle, esc_telemetry=False)  # the JSON backend has no ESC telemetry
        if plane:
            flight.pop("LOG_BITMASK", None)  # the bits have other meanings in ArduPlane
        sim_params |= table.plane(flight) if plane else flight
        (self.run_dir / "sitl.parm").write_text("".join(f"{k} {v}\n" for k, v in sim_params.items()))
        self.heli = heli
        self._command = [str(binary(plane, heli)), "-w", "--model", "JSON:127.0.0.1", "--speedup", str(speedup), "-I", str(instance),
                         "--home", "-35.0,149.0,0,0",  # sea level: the plant uses standard sea-level air density
                         "--defaults", ",".join(str(f) for f in [*defaults, self.run_dir.resolve() / "sitl.parm"])]

    def __enter__(self):
        self._stop = threading.Event()
        self._plant = threading.Thread(target=serve, args=(self.airframe, 9002 + 10 * self.instance, self._stop), daemon=True)
        self._plant.start()
        self._log = open(self.run_dir / "sitl.log", "w")
        self._process = subprocess.Popen(self._command, cwd=self.run_dir, stdout=self._log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        mavutil = _mavutil()
        self.mav = mavutil.mavlink_connection(f"tcp:127.0.0.1:{5760 + 10 * self.instance}", retries=30)
        self.mav_lock = threading.RLock()  # serializes pymavlink sends between the flight and viewer threads
        self.mav.wait_heartbeat(timeout=60)
        self.mav.mav.request_data_stream_send(self.mav.target_system, self.mav.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)
        self.rc = [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000]
        self.sim_time, self.texts, self.on_tick = 0.0, [], None
        return self

    def __exit__(self, *exc):
        self._process.terminate()
        self._process.wait(timeout=10)
        self._stop.set()
        self._plant.join()
        self._log.close()
        self.mav.close()

    # --- flight helpers. Time is simulation time. Altitude and climb rate are plant truth. ---

    @property
    def alt(self):
        return -self.airframe.pos[2]

    @property
    def climb(self):
        return -self.airframe.vel[2]

    def pump(self, seconds=0.0, until=None, timeout=120.0):
        """Read telemetry and send RC for a time, or until a condition is true."""
        start, wall, last = self.sim_time, time.time(), self.sim_time
        while True:
            msg = self.mav.recv_match(blocking=True, timeout=1.0)
            if self._process.poll() is not None:
                raise RuntimeError(f"SITL exited; see {self.run_dir / 'sitl.log'}")
            if msg is not None:
                kind = msg.get_type()
                if kind == "SYSTEM_TIME":
                    self.sim_time = msg.time_boot_ms / 1000
                    with self.mav_lock:
                        self.mav.mav.rc_channels_override_send(self.mav.target_system, self.mav.target_component, *self.rc)
                    if self.on_tick:
                        self.on_tick()
                elif kind == "STATUSTEXT":
                    self.texts.append(msg.text)
            if until is not None:
                if until():
                    return
                if self.sim_time - start > timeout:
                    raise TimeoutError(f"condition not met in {timeout} s; last messages: {self.texts[-5:]}")
            elif self.sim_time - start >= seconds:
                return
            if self.sim_time != last:
                last, wall = self.sim_time, time.time()
            if time.time() - wall > 600:
                raise TimeoutError("SITL made no progress for 600 s of wall time")


    def set_params(self, values: dict):
        for name, value in values.items():
            for _ in range(3):  # a busy link can lose the answer
                with self.mav_lock:
                    self.mav.param_set_send(name, value)
                ack = self.mav.recv_match(type="PARAM_VALUE", condition=f"PARAM_VALUE.param_id=='{name}'", blocking=True, timeout=10)
                if ack is not None and abs(ack.param_value - value) <= 1e-4 * max(1.0, abs(value)):
                    break
            else:
                raise RuntimeError(f"parameter {name} was not set (asked for {value}, answer {ack and ack.param_value})")

    def get_param(self, name: str) -> float:
        with self.mav_lock:
            self.mav.param_fetch_one(name)
        msg = self.mav.recv_match(type="PARAM_VALUE", condition=f"PARAM_VALUE.param_id=='{name}'", blocking=True, timeout=10)
        if msg is None:
            raise RuntimeError(f"parameter {name} does not exist in this firmware")
        return msg.param_value

    def mode(self, name: str):
        number = self.modes[name]
        with self.mav_lock:
            self.mav.set_mode(number)
        self.pump(until=lambda: self.mav.messages.get("HEARTBEAT") is not None and self.mav.messages["HEARTBEAT"].custom_mode == number, timeout=10)

    def wait_ready(self):
        """Wait until the estimator has attitude, velocity and position."""
        self.pump(until=lambda: (m := self.mav.messages.get("EKF_STATUS_REPORT")) is not None and m.flags & 0x37 == 0x37, timeout=120)

    def doublets(self, step=200, seconds=1.5):
        """Roll, then pitch: stick right, centre, left, centre."""
        for channel in (0, 1):
            for pwm in (1500 + step, 1500, 1500 - step, 1500):
                self.rc[channel] = pwm
                self.pump(seconds)

    def arm(self, on=True):
        """Arm or disarm, without the firmware checks."""
        mavutil = _mavutil()
        with self.mav_lock:
            self.mav.mav.command_long_send(self.mav.target_system, self.mav.target_component,
                                           mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, int(on), 21196, 0, 0, 0, 0, 0)
        self.pump(until=lambda: bool(self.mav.motors_armed()) == on, timeout=20)

    def takeoff(self, altitude=10.0):
        """Arm in the altitude-hold mode (ALT_HOLD or QHOVER), climb, then hold. Pure planes roll and climb in FBWA then hold in FBWB."""
        self.wait_ready()
        if self.is_pure_plane:
            self.mode("FBWA")
            self.arm()
            v_rot = 0.85 * float(self.vehicle.spec.cruise or 18.0)
            self.rc[2] = 2000
            self.rc[1] = 1500
            self.pump(until=lambda: float(np.linalg.norm(self.airframe.vel[:2])) >= v_rot or self.alt >= 2.0, timeout=30)
            self.rc[1] = 1750  # nose-up pitch demand for rotation and climb
            self.pump(until=lambda: self.alt >= altitude, timeout=60)
            self.rc[1] = 1500
            self.rc[2] = 1500
            self.mode("FBWB")
            self.pump(4.0)
            return
        self.mode(self.hover_mode)
        self.arm()
        if self.heli:  # motor interlock on RC8: the rotor runs up to head speed before the climb
            self.rc[7] = 2000
            self.pump(HELI_PARAMS["H_RSC_RUNUP_TIME"] + 2.0)
        self.rc[2] = 1800
        self.pump(until=lambda: self.alt >= altitude, timeout=60)
        self.rc[2] = 1500
        self.pump(4.0)

    def stabilize_hover(self):
        """Switch to STABILIZE and hold altitude with the throttle stick (SYSID needs a manual-throttle mode)."""
        target = self.alt
        state = {"trim": 1500.0}

        def hold():
            state["trim"] = float(np.clip(state["trim"] - 3.0 * self.climb, 1100, 1900))
            self.rc[2] = int(np.clip(state["trim"] - 60.0 * self.climb - 30.0 * (self.alt - target), 1050, 1950))

        self.on_tick = hold
        self.mode("STABILIZE")

    def sysid(self, axis: int, magnitude: float, f_start=1.0, f_stop=100.0, seconds=20.0, surfaces=False):
        """Fly a SYSID mixer chirp on roll (0), pitch (1) or yaw (2), then hold altitude again.

        surfaces: the chirp is on the control surfaces of a Plane in forward flight, in degrees."""
        self.set_params({"SID_AXIS": (22 if surfaces else 10) + axis, "SID_MAGNITUDE": magnitude, "SID_F_START_HZ": f_start,
                         "SID_F_STOP_HZ": f_stop, "SID_T_FADE_IN": 2, "SID_T_REC": seconds, "SID_T_FADE_OUT": 1})
        seen = len(self.texts)
        wait = seconds + 2 / f_start + 3.0
        if self.plane:  # ArduPlane: a switch starts the chirp in QHOVER or CRUISE
            self.rc[SYSID_SWITCH] = 2000
            self.pump(wait)
            self.rc[SYSID_SWITCH] = 1000
            if not any("SystemID Starting" in t for t in self.texts[seen:]):
                raise RuntimeError(f"the chirp on axis {axis} did not start: {self.texts[seen:]}")
        else:  # ArduCopter: the SYSTEMID mode, entered from a manual-throttle mode
            self.stabilize_hover()
            self.pump(2.0)
            self.mode("SYSTEMID")
            self.pump(wait)
            stopped = [t for t in self.texts[seen:] if "SystemID Stopped" in t]
            if stopped:
                raise RuntimeError(f"the chirp on axis {axis} did not finish: {stopped[0]}")
            self.on_tick = None
            self.rc[2] = 1500
            self.mode("ALT_HOLD")
        self.pump(2.0)

    def land(self):
        """Disarm in the air: the log closes and the plant falls."""
        self.on_tick = None
        self.arm(False)
        self.pump(2.0)

    def log_path(self) -> Path:
        logs = sorted((self.run_dir / "logs").glob("*.BIN"))
        if not logs:
            raise RuntimeError("SITL wrote no dataflash log")
        return logs[-1]
