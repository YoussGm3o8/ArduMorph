"""ArduCopter or ArduPlane (QuadPlane tailsitter) SITL with an ArduMorph physics plant on the JSON backend.

The plant is a 6-DoF rigid body with the Layer 1 propulsion model, any motor
layout, a payload that can drop in flight and optional arm bending modes.
The built-in SITL frames have none of these.
"""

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

LINEAR_DRAG = 0.25  # 1/s, keeps free flight speeds bounded. A vehicle with a wing or [aero] body_drag_area_m2 has the aero.py drag in its place.
COPTER_MODES = {"STABILIZE": 0, "ALT_HOLD": 2, "GUIDED": 4, "LOITER": 5, "FLIP": 14, "AUTOTUNE": 15, "SYSTEMID": 25}
PLANE_MODES = {"MANUAL": 0, "FBWA": 5, "FBWB": 6, "CRUISE": 7, "AUTO": 10, "RTL": 11, "LOITER": 12, "TAKEOFF": 13, "QSTABILIZE": 17, "QHOVER": 18, "QLOITER": 19}
IMU_HZ = 1000.0  # gyro sample rate of SITL
WHEELS = 0.1  # mean chords, distance of the CG ahead of the main wheels of a plane: its weight holds the nose down on the runway
GEAR_RATE = 2.0  # 1/s, rate at which the landing gear levels a vehicle that stands with a lean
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
        self.h = h
        self.params = params | {"H_COL_ANG_MAX": round(math.degrees(h.collective_max), 2)}  # the collective limit of the spec
        r_tip = h.rotor_diameter / 2
        self.omega0 = h.head_rpm * 2 * math.pi / 60
        i_blade = h.blade_mass * r_tip**2 / 3
        gamma = physics.RHO * h.blade_chord * 5.73 * r_tip**4 / max(i_blade, 1e-9)
        self.tau_flap = 16.0 / max(gamma * self.omega0, 1e-3)
        self.area = math.pi * r_tip**2
        self.t_max = physics.rotor_thrust_max(h)
        weight = vehicle.max.mass * physics.G
        self.heave = physics.rotor_damping(h, weight, 0.0)[0]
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
        self._col_lo = float(self.params["H_COL_ANG_MIN"])
        self._col_span = float(self.params["H_COL_ANG_MAX"]) - self._col_lo
        self._col_pwm = (float(self.params["H_COL_MIN"]), 1.0 / (float(self.params["H_COL_MAX"]) - float(self.params["H_COL_MIN"])))
        self._rsc_inv = 1.0 / (10.0 * float(self.params["H_RSC_SETPOINT"]))
        self._cyc_scale = h.cyclic_max * 4500.0 / h.cyc_max
        self._torque_den = 2.0 * physics.RHO * self.area
        self._theta_scale = self.t_max / h.collective_max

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
        a = min(dt / self.h.servo_tau, 1.0)
        s0, s1, s2, s3 = self.servo.tolist()
        col_lo, col_inv = self._col_pwm
        s0, s1 = s0 + ((pwm[0] - 1500.0) / 450.0 - s0) * a, s1 + ((pwm[1] - 1500.0) / 450.0 - s1) * a
        s2, s3 = s2 + ((pwm[2] - col_lo) * col_inv - s2) * a, s3 + ((pwm[3] - 1500.0) / 500.0 - s3) * a
        self.servo[0], self.servo[1], self.servo[2], self.servo[3] = s0, s1, s2, s3
        rsc = min(max((pwm[7] - 1000.0) * self._rsc_inv, 0.0), 1.0)
        self.rotor += (self.omega0 * rsc - self.rotor) * min(dt / HELI_SPOOL_TAU, 1.0)
        n = self.rotor / self.omega0
        n2 = n * n
        cs, inv_tf = self._cyc_scale * n2, 1.0 / self.tau_flap
        b0, b1 = self.beta.tolist()
        ox, oy, oz = omega if isinstance(omega, tuple) else omega.tolist()
        b0, b1 = b0 + ((s0 * cs - b0) * inv_tf - ox) * dt, b1 + ((s1 * cs - b1) * inv_tf - oy) * dt
        self.beta[0], self.beta[1] = b0, b1
        thrust = self._theta_scale * n2 * math.radians(self._col_lo + s2 * self._col_span) + self.heave * n * v_body[2]
        rfx, rfy, rfz = -thrust * b1, thrust * b0, -thrust
        tail = self.t_tail * n2 * s3
        t_abs = abs(thrust)
        yaw = tail * self.tail_arm - self.tail_damp * oz - t_abs * math.sqrt(t_abs / self._torque_den) / (max(self.rotor, 1.0) * physics.FIGURE_OF_MERIT)
        hx, hy, hz = self.hub.tolist()
        mx, my, mz = hy * rfz - hz * rfy + self.hub_k * n2 * b0, hz * rfx - hx * rfz + self.hub_k * n2 * b1, hx * rfy - hy * rfx + yaw
        self.moment[0], self.moment[1], self.moment[2] = mx, my, mz
        return (rfx, rfy - tail, rfz), (mx, my, mz)


# Firmware setup of a tandem helicopter: two H1 swashplates. SERVO1 to 3 are roll, pitch and collective of the front rotor, SERVO4 to 6 of the rear rotor.
TANDEM_PARAMS = {k: v for k, v in HELI_PARAMS.items() if k != "H_TAIL_TYPE"} | {
    "H_SW2_TYPE": 1, "H_SW2_COL_DIR": 0, "H_DUAL_MODE": 0, "H_YAW_SCALER": 1, "H_DCP_YAW": 0, "H_DCP_TRIM": 0, "ATC_HOVR_ROL_TRM": 0,
    **{f"SERVO{i}_FUNCTION": 32 + i for i in range(1, 7)}, **{f"SERVO{i}_REVERSED": 0 for i in range(1, 7)},
}


class _TandemRotors:
    """Two main rotors in time, one behind the other, that turn against each other. Each one has the blade flapping of _HeliRotor. The servo
    outputs are those of AP_MotorsHeli_Dual::mix_tandem with TANDEM_PARAMS, so the firmware does the mixing: H_DCP_SCALER, H_COL_MIN and
    H_COL_MAX have the effect that they have on a real vehicle. The front rotor turns to the left: its torque turns the body to the right.
    ponytail: hover aerodynamics. The rear rotor does not fly in the wash of the front rotor. Add that before a test in fast forward flight."""

    def __init__(self, vehicle: physics.Vehicle):
        h = vehicle.spec.heli
        self.h, r_tip = h, h.rotor_diameter / 2
        lo, hi, travel = -2.0, math.degrees(h.collective_max), math.degrees(physics.collective_travel(h))
        lo = max(lo, hi - travel)
        half_us = round(500 * (hi - lo) / travel)
        ends = {"MIN": 1500 - half_us, "MAX": 1500 + half_us}
        self.params = TANDEM_PARAMS | {"H_COL_ANG_MIN": round(lo, 2), "H_COL_ANG_MAX": round(hi, 2), "H_DCP_SCALER": h.dcp_scaler,
                                       **{f"H_COL{n}_{k}": v for n in ("", 2) for k, v in ends.items()}}
        self.omega0 = h.head_rpm * 2 * math.pi / 60
        i_blade = h.blade_mass * r_tip**2 / 3
        self.tau_flap = 16.0 / max(physics.RHO * h.blade_chord * 5.73 * r_tip**4 / max(i_blade, 1e-9) * self.omega0, 1e-3)
        self.area = math.pi * r_tip**2
        self.slope = physics.rotor_thrust_max(h) / h.collective_max  # N/rad, one rotor
        weight = vehicle.max.mass * physics.G
        self.heave, self.flap_back = physics.rotor_damping(h, 0.5 * weight, 0.5 * weight / self.slope)
        if h.hub_stiffness is not None:
            self.hub_k = h.hub_stiffness
        elif h.head_type == "teetering":
            self.hub_k = 0.025 * weight * r_tip
        else:
            self.hub_k = 0.05 * h.blades * i_blade * self.omega0**2
        self.servo = [0.0, 0.0, 0.5, 0.0, 0.0, 0.5]  # roll, pitch (firmware output), collective (0 to 1 of the servo travel): front, rear
        self.beta = [0.0, 0.0, 0.0, 0.0]  # tip-path plane tilt from the shaft, right and back (rad): front, rear
        self.rotor = 0.0  # rad/s: one drive for both rotors

    def _blade(self, servo):
        """Blade pitch (rad) at a collective servo position (0 to 1 of the travel)."""
        p = self.params
        return math.radians(p["H_COL_ANG_MIN"] + (1000 * servo + 1000 - p["H_COL_MIN"]) / (p["H_COL_MAX"] - p["H_COL_MIN"]) * (p["H_COL_ANG_MAX"] - p["H_COL_ANG_MIN"]))

    def col_hover(self, mass):
        """Collective (0 to 1 between H_COL_MIN and H_COL_MAX) of a hover at head speed."""
        lo, hi = self.params["H_COL_ANG_MIN"], self.params["H_COL_ANG_MAX"]
        return (math.degrees(0.5 * mass * physics.G / self.slope) - lo) / (hi - lo)

    def step(self, pwm, dt, v_body, omega, cg):
        """Force and moment about the CG (body frame)."""
        a, h = min(dt / self.h.servo_tau, 1.0), self.h
        self.rotor += (self.omega0 * min(max((pwm[7] - 1000.0) / (10.0 * self.params["H_RSC_SETPOINT"]), 0.0), 1.0) - self.rotor) * min(dt / HELI_SPOOL_TAU, 1.0)
        n = self.rotor / self.omega0
        n2, cyclic = n * n, h.cyclic_max * 4500.0 / h.cyc_max * n * n
        (vx, vy, vz), (ox, oy, oz) = v_body, omega
        force, moment = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        for i, x, spin in ((0, 0.5 * h.dual_separation, 1.0), (1, -0.5 * h.dual_separation, -1.0)):
            servo, beta = self.servo, self.beta
            for k, target in enumerate(((pwm[3 * i] - 1500.0) / 450.0, (pwm[3 * i + 1] - 1500.0) / 450.0, (pwm[3 * i + 2] - 1000.0) / 1000.0)):
                servo[3 * i + k] += (target - servo[3 * i + k]) * a
            x, y, z = x - cg[0], -cg[1], -h.rotor_height  # the hub from the CG
            hx, hy, hz = vx + oy * z - oz * y, vy + oz * x - ox * z, vz + ox * y - oy * x
            back = self.flap_back * n  # the disk tilts against the motion through the air
            beta[2 * i] += ((servo[3 * i] * cyclic - back * hy - beta[2 * i]) / self.tau_flap - ox) * dt
            beta[2 * i + 1] += ((servo[3 * i + 1] * cyclic + back * hx - beta[2 * i + 1]) / self.tau_flap - oy) * dt
            b0, b1 = beta[2 * i], beta[2 * i + 1]
            thrust = self.slope * n2 * self._blade(servo[3 * i + 2]) + self.heave * n * hz
            fx, fy, fz = -thrust * b1, thrust * b0, -thrust
            t_abs = abs(thrust)
            torque = t_abs * math.sqrt(t_abs / (2.0 * physics.RHO * self.area)) / (max(self.rotor, 1.0) * physics.FIGURE_OF_MERIT)
            for k, f in enumerate((fx, fy, fz)):
                force[k] += f
            moment[0] += y * fz - z * fy + self.hub_k * n2 * b0
            moment[1] += z * fx - x * fz + self.hub_k * n2 * b1
            moment[2] += x * fy - y * fx + spin * torque
        return tuple(force), tuple(moment)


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
        n_r = len(self.spec.rotors)
        props = [vehicle.prop] * n_r if vehicle.props is None else vehicle.props
        self._motors = tuple((float(pr.volts), 1.0 / pr.kv, 1.0 / (pr.resistance * pr.kv),
                              pr.no_load_current / pr.kv, float(pr.k_q), 1.0 / pr.rotor_inertia) for pr in props)
        c, s = math.cos(view_pitch), math.sin(view_pitch)
        self.to_hover = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])  # firmware body frame to hover frame (AP_AHRS_View)
        self.view_quat = np.array([math.cos(view_pitch / 2), 0.0, math.sin(view_pitch / 2), 0.0])
        self._vc, self._vs, self._vw, self._vy = c, s, math.cos(view_pitch / 2), math.sin(view_pitch / 2)
        self.flex_hz = flex_hz
        self._rotor_table = aero.rotor_table(vehicle) if n_r else None
        self._linear_drag = not self.spec.wings and (self.spec.heli is not None or not self.spec.body_drag_area_given)
        self._wing_set = aero._spec_wing_set(self.spec) if self.spec.wings else None
        control = vehicle.max.ka * vehicle.max.inertia
        c_max = float(max(control[0], control[1]))
        g_base = physics.G * vehicle.arm_length * 0.15
        self._gust_unit = tuple(g_base * min(float(control[i]) / c_max, 1.0) for i in range(3))
        self._gust_dt = None
        self._vib_inv = (1.0 / (2.0 * math.pi * vehicle.min.hover_hz) ** 2 / math.sqrt(n_r)) if n_r else 0.0
        self._noise_unit = math.sqrt(IMU_HZ * sim.DT)
        main_w = max(self.spec.wings, key=lambda w: w.area) if self.spec.wings else None
        self._wheel_arm = (WHEELS * main_w.area / main_w.span) if main_w is not None else 0.0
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
        self.heli = None if spec.heli is None else _TandemRotors(vehicle) if spec.heli.dual_separation else _HeliRotor(vehicle, HELI_PARAMS)
        if self._has_actuators:
            self._init_actuators(export.servo_functions(spec) if servo_map is None else servo_map)

    def _init_actuators(self, servo_params: dict[str, int]):
        """Build PWM channel maps and rate-limited first-order servo actuators from exported SERVOx_FUNCTION values."""
        spec = self.spec
        fn_to_ch = _channel_map(servo_params)
        self.servo_functions = fn_to_ch
        self._base_axes = np.array([r.axis for r in spec.rotors], dtype=float) if spec.rotors else np.zeros((0, 3))
        self._base_axes_l = [tuple(row) for row in self._base_axes.tolist()]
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
            cp = self._cruise_prop
            pitch = cp.pitch if cp.pitch > 0 else spec.prop_pitch
            self._cruise_c = (cp.volts, 1.0 / cp.kv, 1.0 / (cp.resistance * cp.kv), cp.no_load_current / cp.kv,
                              cp.k_q, 1.0 / cp.rotor_inertia, cp.k_t, 2.0 * math.pi / (aero.ZERO_THRUST_ADVANCE * pitch))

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
                by_fn: dict[int, list[int]] = {}
                for i, r in tilted:
                    by_fn.setdefault(export.tilt_function(r, [t for _, t in tilted]), []).append(i)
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
            d_prop = spec.prop_diameter
            area = vn.area if vn else 0.35 * d_prop**2
            aspect = vn.aspect if vn else 1.5
            a_v = 2.0 * math.pi * aspect / (2.0 + math.sqrt(4.0 + aspect**2))
            self._vane_arm = vn.arm if vn else 0.6 * d_prop
            self._vane_q_per_t = 0.5 * area * a_v / (math.pi * (0.5 * d_prop) ** 2)
            self._vane_kt = tuple(float(self.vehicle.derate[i] * (self.prop.k_t if self.vehicle.props is None else self.vehicle.props[i].k_t))
                                  for i in range(len(spec.rotors)))

        # Fixed-wing control surfaces
        self._surface_items: list[dict] = []
        self._wash: list[tuple] = []  # surface strips in the wash of a propeller: actuator, rotor, area / disk area, chord, lift and moment slope, geometry
        y_frac = aero._STRIP_FRAC
        for s in spec.surfaces:
            w = spec.wings[s.wing]
            _, _, _, aspect, _, _, normal_s = aero.wing_geom(w)
            cl_alpha = aero.SLOPE * 2.0 * math.pi * aspect / (2.0 + math.sqrt(4.0 + aspect**2))
            cl_delta = cl_alpha * fixedwing.glauert_tau_f(s.chord_fraction)
            cm_delta = fixedwing.glauert_cm_delta(s.chord_fraction, cl_alpha)
            mask = aero.surface_weights(w, s.span_fraction, rudder=s.kind == "rudder")
            item = {"wing": s.wing, "kind": s.kind, "mask": mask, "cl_delta": cl_delta, "cm_delta": cm_delta,
                    "chord_fraction": s.chord_fraction, "left_mask": mask * (y_frac < 0), "right_mask": mask * (y_frac > 0)}
            act = lambda fn: _ServoActuator(fn_to_ch[fn], lo=-s.max_deflection, hi=s.max_deflection, tau=s.tau_servo)
            pair = {"elevon": (77, 78), "ruddervator": (79, 80)}.get(s.kind)
            if pair and not (s.kind == "ruddervator" and abs(w.position[1]) > 1e-3) and all(fn in fn_to_ch for fn in pair):
                # elevon, or one centered V-tail wing: its left half is the first function, its right half the second
                item["act_l"], item["act_r"] = act(pair[0]), act(pair[1])
                lm, rm = item["left_mask"].tolist(), item["right_mask"].tolist()
                item["l_strips"] = tuple((k, -lm[k] * cl_delta, -lm[k] * cm_delta, lm[k] * 0.9 * s.chord_fraction) for k in range(aero.STRIPS) if lm[k])
                item["r_strips"] = tuple((k, -rm[k] * cl_delta, -rm[k] * cm_delta, rm[k] * 0.9 * s.chord_fraction) for k in range(aero.STRIPS) if rm[k])
            else:
                fn = {"aileron": 4, "elevator": 19, "rudder": 21}.get(s.kind)
                if s.kind == "ruddervator":
                    fn = 80 if ((w.position[1] > 0.0) if abs(w.position[1]) > 1e-3 else (w.dihedral > 0.0)) else 79
                if fn not in fn_to_ch:
                    continue
                item["act"] = act(fn)
                if s.kind == "aileron":
                    lm, rm, ml = item["left_mask"].tolist(), item["right_mask"].tolist(), mask.tolist()
                    item["strips"] = tuple((k, (lm[k] - rm[k]) * cl_delta, (lm[k] - rm[k]) * cm_delta, ml[k] * 0.9 * s.chord_fraction)
                                           for k in range(aero.STRIPS) if ml[k])
                else:
                    sign = (1.0 if normal_s[0, 1] <= 0.0 else -1.0) if s.kind == "rudder" else -1.0
                    if s.kind == "rudder":
                        item["sign"] = sign
                    ml = mask.tolist()
                    item["strips"] = tuple((k, ml[k] * cl_delta * sign, ml[k] * cm_delta * sign, ml[k] * 0.9 * s.chord_fraction)
                                           for k in range(aero.STRIPS) if ml[k])
            self._surface_items.append(item)
            _, _, _, _, pos, span_s, _ = aero.wing_geom(w)
            for k, i in aero.wash_strips(spec, s):
                radius = 0.5 * (spec.rotors[i].prop_diameter or spec.prop_diameter)
                parts = [(item[a], t) for a, t in (("act", "strips"), ("act_l", "l_strips"), ("act_r", "r_strips")) if a in item]
                self._wash += [(act, i, w.area / aero.STRIPS / (math.pi * radius**2), w.area / w.span, cl, cm, *pos[k].tolist(), *normal_s[k].tolist(), *span_s[k].tolist())
                               for act, name in parts for n, cl, cm, _ in item[name] if n == k]

    def _step_actuators(self, pwm, dt: float, raw: bool = False):
        """Advance all servo actuators and return (rotor_axes_or_None, wing_deltas_or_None)."""
        axes = None
        if self._yaw_servo is not None or self._bicopter_servos or self._tilt_servos:
            axes, ra = list(self._base_axes_l), self.rotor_axes
            if self._yaw_servo is not None:
                idx, act, sign = self._yaw_servo
                ang = sign * act.step(pwm, dt)
                c, s = math.cos(ang), math.sin(ang)
                bx, by, bz = self._base_axes_l[idx]
                axes[idx] = ra[idx, 0], ra[idx, 1], ra[idx, 2] = bx, c * by - s * bz, s * by + c * bz
            for idxs, act, sgn in [([i], a, 1.0) for i, a in self._bicopter_servos] + [(ii, a, -1.0) for ii, a in self._tilt_servos]:
                ang = sgn * act.step(pwm, dt)
                c, s = math.cos(ang), math.sin(ang)
                for idx in idxs:
                    bx, by, bz = self._base_axes_l[idx]
                    axes[idx] = ra[idx, 0], ra[idx, 1], ra[idx, 2] = c * bx + s * bz, by, -s * bx + c * bz

        for act in self._vane_servos:
            act.step(pwm, dt)

        wing_deltas = None
        if self._surface_items:
            n_w = len(self.spec.wings)
            d_cl, d_cm, d_cd = ([[0.0] * aero.STRIPS for _ in range(n_w)] for _ in range(3))
            for item in self._surface_items:
                wi = item["wing"]
                cl_w, cm_w, cd_w = d_cl[wi], d_cm[wi], d_cd[wi]
                pairs = ((item["act_l"], item["l_strips"]), (item["act_r"], item["r_strips"])) if "act_l" in item else ((item["act"], item["strips"]),)
                for act, strips in pairs:
                    ang = act.step(pwm, dt)
                    if ang:
                        s2 = math.sin(ang) ** 2
                        for k, cl_k, cm_k, cd_k in strips:
                            cl_w[k] += cl_k * ang
                            cm_w[k] += cm_k * ang
                            cd_w[k] += cd_k * s2
            wing_deltas = [(d_cl[i], d_cm[i], d_cd[i]) for i in range(n_w)]
            if not raw:
                wing_deltas = [(np.array(a), np.array(b), np.array(c)) for a, b, c in wing_deltas]
        return (axes if raw else (self.rotor_axes if axes is not None else None)), wing_deltas

    def _step_cruise_motor(self, pwm, dt: float, v_body) -> float:
        """Advance forward cruise motor (k_throttle = 70) and return forward thrust Fx (N)."""
        raw = float(pwm[self._cruise_ch]) if self._cruise_ch < len(pwm) else 1000.0
        duty = min(max((raw - 1000.0) * 0.001, 0.0), 1.0)
        volts, inv_kv, inv_rk, i0_kv, kq, inv_jr, kt, inflow_k = self._cruise_c
        w = self.cruise_rotor
        q_stat = kq * w * w
        drop = min(aero.TORQUE_DROP * kq * w * max(v_body[0], 0.0) * inflow_k, aero.TORQUE_DROP * q_stat)
        net = (duty * volts - w * inv_kv) * inv_rk - i0_kv - (q_stat - drop)
        self.cruise_rotor = w = max(w + net * inv_jr * dt, 0.0)
        return max(kt * w * (w - v_body[0] * inflow_k), 0.0)

    def _vane_loads(self, rotor_l):
        """Force and moment about CG from the 4 prop-wash vanes of SingleCopter (8) or CoaxCopter (9)."""
        t_total = sum(kt * w * w for kt, w in zip(self._vane_kt, rotor_l))
        if t_total <= 1e-6:
            return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        q_s, arm_v = t_total * self._vane_q_per_t, self._vane_arm
        f0, f1, f2, f3 = (q_s * act.angle for act in self._vane_servos)
        return f1 - f3, f2 - f0, 0.0, arm_v * (f0 - f2), arm_v * (f1 - f3), -0.5 * arm_v * (f0 + f1 + f2 + f3)

    def _wash_loads(self, rotor_l, cg, v_body):
        """Force and moment about the CG of the control surfaces in the propeller wash: its pressure is the thrust / the disk area."""
        out = [0.0] * 6
        thrust = []
        for (_, _, _, ax, ay, az, kt, inflow, *_), w in zip(self._rotor_table, rotor_l):
            thrust.append(max(kt * w * w - inflow * w * (v_body[0] * ax + v_body[1] * ay + v_body[2] * az), 0.0))
        for act, i, share, chord, cl, cm, px, py, pz, nx, ny, nz, sx, sy, sz in self._wash:
            f = thrust[i] * share * act.angle
            lift, m, rx, ry, rz = f * cl, f * cm * chord, px - cg[0], py - cg[1], pz - cg[2]
            fx, fy, fz = lift * nx, lift * ny, lift * nz
            for k, v in enumerate((fx, fy, fz, ry * fz - rz * fy + m * sx, rz * fx - rx * fz + m * sy, rx * fy - ry * fx + m * sz)):
                out[k] += v
        return out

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
            wf = 2.0 * math.pi * self.flex_hz
            m = np.array([[0, 1, 0], [-wf * wf, -2 * FLEX_DAMPING * wf, 2 * FLEX_DAMPING * FLEX_GAIN], [0, 0, 0]])
            self._flex_matrix = sim.expm(m * dt)
            fm = self._flex_matrix.tolist()
            self._fm = (fm[0][0], fm[0][1], fm[0][2], fm[1][0], fm[1][1], fm[1][2])
            self._flex_dt = dt
        m00, m01, m02, m10, m11, m12 = self._fm
        fl, (ax, ay, az) = self.flex, accel
        (d0, r0), (d1, r1), (d2, r2) = fl.tolist()
        nr0, nr1, nr2 = m10 * d0 + m11 * r0 + m12 * ax, m10 * d1 + m11 * r1 + m12 * ay, m10 * d2 + m11 * r2 + m12 * az
        fl[0, 0], fl[0, 1] = m00 * d0 + m01 * r0 + m02 * ax, nr0
        fl[1, 0], fl[1, 1] = m00 * d1 + m01 * r1 + m02 * ay, nr1
        fl[2, 0], fl[2, 1] = m00 * d2 + m01 * r2 + m02 * az, nr2
        return nr0, nr1, nr2

    def step(self, pwm, dt):
        pwm_l = pwm.tolist() if isinstance(pwm, np.ndarray) else pwm
        q, pos, vel, wind, om = self.quat, self.pos, self.vel, self.wind, self.omega
        w, x, y, z = q.tolist() if isinstance(q, np.ndarray) else q
        xx, yy, zz, xy, xz, yz = x * x, y * y, z * z, x * y, x * z, y * z
        wx_q, wy_q, wz_q = w * x, w * y, w * z
        r00, r01, r02 = 1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz_q), 2.0 * (xz + wy_q)
        r10, r11, r12 = 2.0 * (xy + wz_q), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx_q)
        r20, r21, r22 = 2.0 * (xz - wy_q), 2.0 * (yz + wx_q), 1.0 - 2.0 * (xx + yy)

        px, py, pz = pos.tolist() if isinstance(pos, np.ndarray) else pos
        vx, vy, vz = vel.tolist() if isinstance(vel, np.ndarray) else vel
        wx, wy, wz = wind.tolist() if isinstance(wind, np.ndarray) else wind
        ox, oy, oz = om.tolist() if isinstance(om, np.ndarray) else om
        dvx, dvy, dvz = vx - wx, vy - wy, vz - wz
        vbx, vby, vbz = r00 * dvx + r10 * dvy + r20 * dvz, r01 * dvx + r11 * dvy + r21 * dvz, r02 * dvx + r12 * dvy + r22 * dvz

        rough, n_r, rot_l = self.rough, len(self._motors), None
        if self.heli is not None:
            cg = (self.cg.tolist(),) if self.spec.heli.dual_separation else ()
            (fx, fy, fz), (mx, my, mz) = self.heli.step(pwm_l, dt, (vbx, vby, vbz), (ox, oy, oz), *cg)
        else:
            ra_l = None
            if n_r > 0:
                n_p = len(pwm_l)
                if self._has_actuators:
                    duty = [min(max((pwm_l[ch] - 1000.0) * 0.001 if ch < n_p else 0.0, 0.0), 1.0) for ch in self._motor_ch]
                else:
                    duty = [min(max((pwm_l[i] - 1000.0) * 0.001, 0.0), 1.0) for i in range(n_r)]
                if self.delay_s > 0.0:
                    steps = max(0, int(round(self.delay_s / dt)))
                    if self._delay_dt != dt:
                        self._delay_queue = deque([[0.0] * n_r for _ in range(steps)], maxlen=steps + 1)
                        self._delay_dt = dt
                    if steps > 0:
                        self._delay_queue.append(duty)
                        duty = self._delay_queue.popleft()
                sag = max(0.7, 1.0 - rough.voltage_sag * (sum(duty) / n_r)) if (rough and rough.voltage_sag > 0.0) else 1.0
                sd = rough.spindown_factor if (rough and 0.0 <= rough.spindown_factor < 1.0) else 1.0
                rot_arr = self.rotor
                rot_l = rot_arr.tolist() if isinstance(rot_arr, np.ndarray) else list(rot_arr)
                ra_l = [0.0] * n_r
                for i, (volts, inv_kv, inv_rk, i0_kv, kq, inv_jr) in enumerate(self._motors):
                    rw = rot_l[i]
                    tq = (duty[i] * volts * sag - rw * inv_kv) * inv_rk - i0_kv
                    if tq < 0.0 and sd < 1.0:
                        tq *= sd
                    ra = (tq - kq * rw * rw) * inv_jr
                    ra_l[i] = ra
                    rw = rw + ra * dt
                    rot_l[i] = rot_arr[i] = 0.0 if rw < 0.0 else rw  # nan stays nan

            cg = self.cg
            cgx, cgy, cgz = cg.tolist() if isinstance(cg, np.ndarray) else cg
            if self._has_actuators:
                axes, wd = self._step_actuators(pwm_l, dt, raw=True)
                fx, fy, fz, mx, my, mz = aero._loads_scalar(self.spec, cgx, cgy, cgz, vbx, vby, vbz, ox, oy, oz,
                                                            rot_l, ra_l, axes, wd, self._rotor_table, self._wing_set)
                if self._cruise_ch is not None:
                    fx += self._step_cruise_motor(pwm_l, dt, (vbx, vby, vbz))
                if self._vane_servos:
                    vfx, vfy, vfz, vmx, vmy, vmz = self._vane_loads(rot_l)
                    fx, fy, fz, mx, my, mz = fx + vfx, fy + vfy, fz + vfz, mx + vmx, my + vmy, mz + vmz
                if self._wash:
                    wfx, wfy, wfz, wmx, wmy, wmz = self._wash_loads(rot_l, (cgx, cgy, cgz), (vbx, vby, vbz))
                    fx, fy, fz, mx, my, mz = fx + wfx, fy + wfy, fz + wfz, mx + wmx, my + wmy, mz + wmz
            else:
                fx, fy, fz, mx, my, mz = aero._loads_scalar(self.spec, cgx, cgy, cgz, vbx, vby, vbz, ox, oy, oz,
                                                            rot_l, ra_l, None, None, self._rotor_table, self._wing_set)

        if rough and rough.gust > 0.0:
            if self._gust_dt != dt:
                decay = math.exp(-dt / 0.5)  # 0.5 s correlation time of external wind gust moment
                self._gust_decay, self._gust_gain, self._gust_dt = decay, math.sqrt(max(0.0, 1.0 - decay * decay)), dt
            n0, n1, n2 = self._rng.normal(size=3).tolist()
            sc, (gux, guy, guz), gd, g_st = self._gust_gain * rough.gust * self.mass, self._gust_unit, self._gust_decay, self._gust
            gx_g, gy_g, gz_g = g_st.tolist()
            gx_g, gy_g, gz_g = gd * gx_g + sc * gux * n0, gd * gy_g + sc * guy * n1, gd * gz_g + sc * guz * n2
            g_st[0], g_st[1], g_st[2] = gx_g, gy_g, gz_g
            mx, my, mz = mx + gx_g, my + gy_g, mz + gz_g

        inv_m = 1.0 / self.mass
        ax, ay, az = (r00 * fx + r01 * fy + r02 * fz) * inv_m, (r10 * fx + r11 * fy + r12 * fz) * inv_m, (r20 * fx + r21 * fy + r22 * fz) * inv_m
        if self._linear_drag:
            ax, ay, az = ax - LINEAR_DRAG * dvx, ay - LINEAR_DRAG * dvy, az - LINEAR_DRAG * dvz
        atz = az + physics.G
        if pz >= 0.0 and atz >= 0.0:
            pz = tx = ty = tz = 0.0
            if self._has_actuators and self.spec.wings and not self.spec.rotors:
                vz, gax, gay = 0.0, ax, ay  # runway roll for fixed-wing planes: horizontal acceleration and nose-up rotation
                speed_h = math.hypot(vx, vy)
                if speed_h > 0.05:
                    drag_h = 0.03 * physics.G / speed_h
                    gax, gay = gax - drag_h * vx, gay - drag_h * vy
                vx, vy = vx + gax * dt, vy + gay * dt
                px, py = px + vx * dt, py + vy * dt
                j1 = self.inertia_inv.tolist()[1]
                pitch_acc = j1[0] * mx + j1[1] * (my - self.mass * atz * self._wheel_arm) + j1[2] * mz
                pitch_now = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
                if pitch_acc > 0.0 or pitch_now > 0.0:
                    ox, oy, oz = 0.0, max(0.0 if pitch_now <= 0.0 else -2.0, min(2.0, oy + pitch_acc * dt)), 0.0
                    self._turn(dt, w, x, y, z, 0.0, oy, 0.0)
                else:
                    ox = oy = oz = 0.0
                self.accel_body = np.array([r00 * gax + r10 * gay - r20 * physics.G, r01 * gax + r11 * gay - r21 * physics.G, r02 * gax + r12 * gay - r22 * physics.G])
            else:
                vx = vy = vz = 0.0
                ox, oy, oz = -GEAR_RATE * r21, GEAR_RATE * r20, 0.0  # landing gear levels a vehicle that touches down with a lean
                self._turn(dt, w, x, y, z, ox, oy, 0.0)
                self.accel_body = np.array([-r20 * physics.G, -r21 * physics.G, -r22 * physics.G])
        else:
            (i00, i01, i02), (i10, i11, i12), (i20, i21, i22) = self.inertia.tolist()
            (j00, j01, j02), (j10, j11, j12), (j20, j21, j22) = self.inertia_inv.tolist()
            tx, ty, tz = j00 * mx + j01 * my + j02 * mz, j10 * mx + j11 * my + j12 * mz, j20 * mx + j21 * my + j22 * mz
            iwx, iwy, iwz = i00 * ox + i01 * oy + i02 * oz, i10 * ox + i11 * oy + i12 * oz, i20 * ox + i21 * oy + i22 * oz
            cx, cy, cz = oy * iwz - oz * iwy, oz * iwx - ox * iwz, ox * iwy - oy * iwx
            ox += (tx - (j00 * cx + j01 * cy + j02 * cz)) * dt
            oy += (ty - (j10 * cx + j11 * cy + j12 * cz)) * dt
            oz += (tz - (j20 * cx + j21 * cy + j22 * cz)) * dt
            vx, vy, vz = vx + ax * dt, vy + ay * dt, vz + atz * dt
            px, py, pz = px + vx * dt, py + vy * dt, pz + vz * dt
            self.accel_body = np.array([r00 * ax + r10 * ay + r20 * az, r01 * ax + r11 * ay + r21 * az, r02 * ax + r12 * ay + r22 * az])
            self._turn(dt, w, x, y, z, ox, oy, oz)
        pos[0], pos[1], pos[2] = px, py, pz
        vel[0], vel[1], vel[2] = vx, vy, vz
        om[0], om[1], om[2] = ox, oy, oz

        if self.flex_hz > 0.0:
            fr0, fr1, fr2 = self._flex_step((tx, ty, tz), dt)
        else:
            (_, fr0), (_, fr1), (_, fr2) = self.flex.tolist()
        if rough:
            self._vibrate(dt, rot_l, (ox + fr0, oy + fr1, oz + fr2))
        else:
            self.gyro = np.array([ox + fr0, oy + fr1, oz + fr2])
        self.time += dt

    def _turn(self, dt, w=None, x=0.0, y=0.0, z=0.0, ox=0.0, oy=0.0, oz=0.0):
        """The attitude after dt at the body rate."""
        if w is None:
            w, x, y, z = self.quat.tolist()
            ox, oy, oz = self.omega.tolist()
        hd = 0.5 * dt
        nw, nx = w + hd * (-x * ox - y * oy - z * oz), x + hd * (w * ox + y * oz - z * oy)
        ny, nz = y + hd * (w * oy - x * oz + z * ox), z + hd * (w * oz + x * oy - y * ox)
        inv_n = 1.0 / math.sqrt(nw * nw + nx * nx + ny * ny + nz * nz)
        self.quat[0], self.quat[1], self.quat[2], self.quat[3] = nw * inv_n, nx * inv_n, ny * inv_n, nz * inv_n

    def _vibrate(self, dt, rot_l=None, gyro=None):
        """Rotor imbalance and white noise on the gyro."""
        rough, n_r = self.rough, len(self._motors)
        gx, gy, gz = self.gyro.tolist() if gyro is None else gyro
        if n_r > 0:
            ph_arr, ph_l = self.phase, self.phase.tolist()
            if rot_l is None:
                rot_l = self.rotor.tolist()
            two_pi, max_w, vib_sc = 2.0 * math.pi, 2.0 * math.pi * SENSOR_HZ, rough.vibration * self._vib_inv
            _sin, _cos = math.sin, math.cos
            for i in range(n_r):
                rw = rot_l[i]
                ph = (ph_l[i] + rw * dt) % two_pi
                ph_arr[i] = ph
                if rw < max_w:
                    sz = rw * rw * vib_sc
                    gx, gy, gz = gx + sz * _sin(ph), gy + sz * _cos(ph), gz + sz * _sin(ph + 1.0)
        n0, n1, n2 = self._rng.normal(size=3).tolist()
        ns = rough.noise * self._noise_unit
        self.gyro = np.array([gx + n0 * ns, gy + n1 * ns, gz + n2 * ns])

    def json(self) -> bytes:
        w, x, y, z = self.quat.tolist()
        gx, gy, gz = self.gyro.tolist()
        ax, ay, az = self.accel_body.tolist()
        px, py, pz = self.pos.tolist()
        vx, v_y, vz = self.vel.tolist()
        c, s, vw, vy = self._vc, self._vs, self._vw, self._vy
        return (f'\n{{"timestamp": {self.time}, "imu": {{"gyro": [{c * gx - s * gz}, {gy}, {s * gx + c * gz}], '
                f'"accel_body": [{c * ax - s * az}, {ay}, {s * ax + c * az}]}}, "position": [{px}, {py}, {pz}], '
                f'"quaternion": [{w * vw - y * vy}, {x * vw - z * vy}, {y * vw + w * vy}, {z * vw + x * vy}], '
                f'"velocity": [{vx}, {v_y}, {vz}]}}\n').encode()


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
        if spec.frame_class == 13:
            raise NotImplementedError("the SITL plant has no quad helicopter (frame_class=13)")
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
        for old in list(self.run_dir.glob("logs/*")) + [self.run_dir / "eeprom.bin", self.run_dir / "scripts/ardumorph.lua"]:  # a script of an earlier run too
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
            sim_params |= h.params | {"H_COL_HOVER": round(h.col_hover(middle), 3), "H_CYC_MAX": round(spec.heli.cyc_max)}
            if not spec.heli.dual_separation:
                sim_params["H_YAW_TRIM"] = round(h.tail_trim(middle), 3)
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
        self.sim_time, self.texts, self.on_tick, self.lowest = 0.0, [], None, math.inf  # lowest: m, since the end of takeoff()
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
                    self.lowest = min(self.lowest, float(self.alt))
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
            self.lowest = float(self.alt)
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
        self.lowest = float(self.alt)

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
