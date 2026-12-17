"""Large-disturbance check of a tailsitter tune: the closed loop in time, with the nonlinear plant and the firmware limits.

The tuner works on linear loops at trim points. Two things are outside them, and both decide forward flight in a strong
updraft or a hard stop:
- the motors at their lower limit: in forward flight the wing carries the weight, and an updraft (more lift) or a pull-up
  takes the throttle demand to zero. With Q_A_THR_MIX_MAX at its default 0.5 the mixer then keeps little room for the attitude
  (SITL, hwing at 18 m/s in a 4 m/s updraft: a 45 deg pitch swing at 1.4 Hz). At 0.9 the attitude comes first;
- the rate integrator: when the throttle demand sits at the edge of zero (a weak updraft) the loop changes from one side to the
  other, and an integrator corner (rate I / rate P) near the crossover holds a slow pitch limit cycle. A higher rate P at
  airspeed (predict.WING_LADDER) ends it.

This module flies the 6-DoF plant of sitl.py (the plant of the SITL flights) with a model of the ArduPlane 4.7 QHOVER control:
input shaping and the sqrt angle controller (AC_AttitudeControl), the rate PIDs with IMAX and the limit flags (AC_PID), the
mixer with its throttle mix (AP_MotorsMatrix::output_armed_stabilizing, AC_AttitudeControl_Multi::get_throttle_avg_max), the
thrust curve (Thrust_Linearization), the vertical position, velocity and acceleration controllers (AC_PosControl) and the
airspeed schedule of ardumorph.lua on a pitot along the wing chord (the SITL pitot model). The gyro has the INS_GYRO_FILTER
low-pass; the estimator is ideal.

It is a check, not a replica: the time histories differ from SITL in detail, but the ranking of tunes is the same
(tests/test_upset.py).
"""

import atexit
import copy
import math
import os
import sys
from collections import deque
from dataclasses import dataclass

import numpy as np

from . import physics, sitl
from .sim import alpha

AXES = ("RLL", "PIT", "YAW")
IMAX = 0.5  # Q_A_RAT_x_IMAX default
RATE_MAX = 75.0  # deg/s, Q_A_RATE_R_MAX, Q_A_RATE_P_MAX, Q_A_RATE_Y_MAX defaults
THR_MIX = 0.5  # Q_A_THR_MIX_MAX default; QHOVER uses it while the vehicle holds or climbs (QuadPlane::update_throttle_mix).
# A demanded descent uses Q_A_THR_MIX_MIN; every scenario holds the altitude, so the model uses the max only.
YAW_HEADROOM = 0.2  # MOT_YAW_HEADROOM 200
THROTTLE_FILTER_HZ = 2.0  # AC_PosControl: throttle to the attitude controller
VEL_FILTER_HZ, ACC_FILTER_HZ = 5.0, 10.0  # Q_P_D_VEL_FLTE, Q_P_D_ACC_FLTE
ACC_D_P, ACC_D_I, ACC_D_IMAX = 0.03, 0.1, 0.8  # ArduPlane AC_PosControl defaults
AIRSPEED_TC = 1.0  # s, ardumorph.lua
SETTLE = 15.0  # s of full forward stick before a disturbance at cruise
PITOT_AOA = math.radians(20)  # SITL Aircraft::update_eas_airspeed: the pitot reads the full airspeed up to 20 deg off its axis


@dataclass
class Result:
    t: np.ndarray  # s from the disturbance
    err: np.ndarray  # [T, 3] rad, attitude error in the body frame (rotation vector from the body to the shaped target)
    rate: np.ndarray  # [T, 3] rad/s, body rate
    alt: np.ndarray  # m
    airspeed: float  # m/s at the disturbance

    def score(self, seconds) -> dict:
        w = (self.t >= 0) & (self.t < seconds)
        err = np.degrees(self.err[w])
        return {
            "pitch_err_rms": float(np.sqrt(np.mean(err[:, 1] ** 2))),
            "roll_err_rms": float(np.sqrt(np.mean(err[:, 0] ** 2))),
            "q_rms": float(np.sqrt(np.mean(np.degrees(self.rate[w, 1]) ** 2))),
            "alt_dev": float(np.max(np.abs(self.alt[w] - self.alt[self.t < 0][-1]))),
            "alt_min": float(np.min(self.alt[self.t >= 0])),
        }


def _sqrt_controller(error: float, p: float, second_ord_lim: float, dt: float) -> float:
    """sim.sqrt_controller on floats: the same operations, without the numpy overhead of one-element arrays."""
    linear_dist = second_ord_lim / p**2
    size = abs(error)
    if size > linear_dist:
        rate = math.copysign(math.sqrt(max(2 * second_ord_lim * (size - linear_dist / 2), 1e-12)), error)
    else:
        rate = error * p
    return min(max(rate, -size / dt), size / dt)


def _euler(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def _quat(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (f(a / 2) for a in (roll, pitch, yaw) for f in (math.cos, math.sin))
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def _rotvec(q):
    """Rotation vector of a unit quaternion."""
    q = q if q[0] >= 0 else -q
    s = math.sqrt(q[1] ** 2 + q[2] ** 2 + q[3] ** 2)
    if s < 1e-9:
        return 2 * q[1:]
    return 2 * math.atan2(s, q[0]) / s * q[1:]


class _Biquad:
    """LowPassFilter2p of AP_Math (second-order Butterworth)."""

    def __init__(self, hz, dt):
        fr = 1 / (min(hz, 0.4 / dt) * dt)  # the firmware keeps the cutoff at or below 0.4 times the sample rate
        ohm = math.tan(math.pi / fr)
        c = 1 + 2 * math.cos(math.pi / 4) * ohm + ohm * ohm
        self.b0 = ohm * ohm / c
        self.b1, self.b2 = 2 * self.b0, self.b0
        self.a1 = 2 * (ohm * ohm - 1) / c
        self.a2 = (1 - 2 * math.cos(math.pi / 4) * ohm + ohm * ohm) / c
        self.d1 = self.d2 = None

    def apply(self, x):
        if self.d1 is None:
            self.d1 = self.d2 = x / (1 + self.a1 + self.a2)
        d0 = x - self.d1 * self.a1 - self.d2 * self.a2
        out = d0 * self.b0 + self.d1 * self.b1 + self.d2 * self.b2
        self.d2, self.d1 = self.d1, d0
        return out


class Schedule:
    """Gains on airspeed, as ardumorph.lua at one mass: points [(sensor airspeed, values dict)], hover first."""

    def __init__(self, points):
        self.points = sorted(points, key=lambda p: p[0])

    def __call__(self, airspeed):
        pts = self.points
        if airspeed <= pts[0][0] or len(pts) == 1:
            return pts[0][1]
        for (a0, v0), (a1, v1) in zip(pts, pts[1:]):
            if airspeed <= a1:
                f = (airspeed - a0) / (a1 - a0)
                return {k: v0[k] + f * (v1[k] - v0[k]) for k in v0 if k in v1}
        return pts[-1][1]


def schedule(prediction, heavy: bool = False) -> Schedule:
    """Schedule of a Prediction at minimum mass: hover gains, then the gains of each airspeed point.
    heavy: at maximum mass, with the maximum-mass gains (the Lua adapter at lambda = 1) and the hover throttle the firmware learns."""
    if not heavy:
        return Schedule([(0.0 if k == 0 else float(sp.sensor), dict(sp.low)) for k, sp in enumerate(prediction.speed)])
    # the points are airspeeds at minimum mass: ardumorph.lua (segment) reads them at an airspeed higher by sqrt(mass ratio)
    spec = prediction.vehicle.spec
    scale = math.sqrt(spec.mass_max / spec.mass_min)
    hover = {"MOT_THST_HOVER": float(prediction.vehicle.max.hover)}
    return Schedule([(0.0 if k == 0 else float(sp.sensor) * scale, dict(sp.high) | hover) for k, sp in enumerate(prediction.speed)])


def fly(vehicle: physics.Vehicle, values: dict, gains: Schedule, scenario: str, strength: float, payload: float = 0.0) -> Result:
    """Fly a scenario in QHOVER and return the time history from the disturbance on.

    scenario: "updraft" (cruise, then a vertical wind of strength m/s), "crosswind" (cruise, then a side wind),
    "dash" (cruise, then full back stick for 4 s: strength is ignored), "hovergust" (hover, horizontal wind steps).
    values: the firmware values that are not scheduled (ArduCopter names: ATC_RAT_x_FLTT, ATC_INPUT_TC, ATC_ANGLE_MAX, MOT_*, Q_P_D_*).
    """
    return fly_all(vehicle, values, gains, [(scenario, strength)], payload)[0]


def _clone(air):
    """Copy of an Airframe state: its arrays and actuator states are copied, the vehicle is shared."""
    out = copy.copy(air)
    for k, v in vars(air).items():
        if isinstance(v, np.ndarray):
            setattr(out, k, v.copy())
        elif isinstance(v, deque):
            setattr(out, k, deque(x.copy() for x in v))
        elif isinstance(v, np.random.Generator):
            setattr(out, k, copy.deepcopy(v))
    if getattr(air, "_has_actuators", False):
        for attr in ("_yaw_servo", "_bicopter_servos", "_tilt_servos", "_vane_servos", "_surface_items"):
            if hasattr(air, attr):
                setattr(out, attr, copy.deepcopy(getattr(air, attr)))
    return out


class _Flight:
    """QHOVER control of one flight in the plant: the firmware values, the loop states and the mixer. Each method is one firmware
    stage of step (attitude_command_model and the angle controller, AC_PID, AC_PosControl, AP_MotorsMatrix)."""

    def __init__(self, vehicle: physics.Vehicle, values: dict, gains: Schedule, payload: float):
        dt = self.dt = vehicle.dt
        self.gains = gains
        air = sitl.Airframe(vehicle, payload)
        air.pos[2] = -40.0
        self.n = len(vehicle.spec.rotors)
        self.factors = np.asarray(vehicle.factors, dtype=float)
        self.spin_min, self.spin_max = float(values.get("MOT_SPIN_MIN", physics.SPIN_MIN)), float(values.get("MOT_SPIN_MAX", physics.SPIN_MAX))
        self.expo = float(values.get("MOT_THST_EXPO", vehicle.prop.expo))
        self.angle_max = math.radians(float(values.get("ATC_ANGLE_MAX", 45.0)))
        self.input_tc = float(values.get("ATC_INPUT_TC", 0.15))
        self.angle_boost = bool(values.get("ATC_ANGLE_BOOST", 1))
        self.thr_mix = float(values.get("ATC_THR_MIX_MAX", THR_MIX))
        self.pos_p, self.vel_p = float(values.get("Q_P_D_POS_P", 1.0)), float(values.get("Q_P_D_VEL_P", 5.0))
        self.a_fltt = [alpha(float(values.get(f"ATC_RAT_{a}_FLTT", 20.0)), dt) for a in AXES]
        self.rate_max = [math.radians(float(values.get(f"ATC_RATE_{c}_MAX", RATE_MAX))) for c in "RPY"]
        # gain names of each axis: the schedule is a dict looked up at every step
        self.acc_keys = [f"ATC_ACC_{c}_MAX" for c in "RPY"]
        self.ang_keys = [f"ATC_ANG_{a}_P" for a in AXES]
        self.pid_keys = [tuple(f"ATC_RAT_{a}_{t}" for t in ("P", "I", "D", "FLTD", "FLTE", "IMAX")) for a in AXES]
        self.acc_lim = [(math.radians(40), math.radians(720))] * 2 + [(math.radians(10), math.radians(120))]
        inc = vehicle.spec.incidence
        self.chord = np.array([math.cos(inc), 0.0, -math.sin(inc)])  # pitot axis in the hover frame: the fixed-wing x axis
        self.a_thr = alpha(THROTTLE_FILTER_HZ, dt)
        self.a_vel, self.a_acc = alpha(VEL_FILTER_HZ, dt), alpha(ACC_FILTER_HZ, dt)
        # hover at rest: rotors and throttle at the hover trim
        self.hover_thr = float(gains(0.0).get("MOT_THST_HOVER", vehicle.min.hover))
        air.rotor = np.asarray(physics.rotor_omegas(vehicle, self.hover_thr * self.factors[:, 3]), dtype=float).reshape(self.n).copy()
        self.air = air
        self.filter = [_Biquad(vehicle.gyro_filter_hz, dt) for _ in range(3)]
        self.st = {
            "tgt": np.array([0.0, 0.0, 0.0]), "tgt_rate": np.zeros(3),
            "fl_t": np.zeros(3), "fl_e": np.zeros(3), "der": np.zeros(3), "integ": np.zeros(3), "limit": np.zeros(3, bool),
            "alt_tgt": -air.pos[2], "vel_e": 0.0, "acc_e": 0.0, "acc_i": 0.0, "thr": self.hover_thr,
            "thr_lower": False, "thr_upper": False, "airspeed": 0.0,
        }

    def save(self):
        return _clone(self.air), copy.deepcopy(self.st), copy.deepcopy(self.filter)

    def restore(self, state):
        self.air, self.st, self.filter = _clone(state[0]), copy.deepcopy(state[1]), copy.deepcopy(state[2])

    def run(self, seconds, stick, t0, rec):
        """Fly seconds at a pitch stick; rec (a list or None) gets (t, attitude error [3], body rate [3], altitude) at each step."""
        for k in range(int(round(seconds / self.dt))):
            err = self.step(stick)
            if rec is not None:
                air = self.air
                rec.append((t0 + k * self.dt, *err, *air.omega, -air.pos[2]))

    def step(self, stick_pitch):
        air, st, dt = self.air, self.st, self.dt
        st["airspeed"] += dt / AIRSPEED_TC * (_pitot(air, self.chord) - st["airspeed"])
        gv = self.gains(st["airspeed"])
        gyro = np.array([f.apply(x) for f, x in zip(self.filter, air.gyro)])
        err, rate_tgt = self._attitude(gv, stick_pitch)
        out = self._rate_pids(gv, rate_tgt, gyro)
        thr, thr_in = self._throttle(gv)
        thrust = self._mix(out, thr, thr_in)
        pwm = 1000 + 1000 * self._actuator(thrust)
        air.step(np.concatenate([pwm, np.full(16 - self.n, 1000.0)]), dt)
        return err

    def _attitude(self, gv, stick_pitch):
        """Input shaping of the pitch demand (attitude_command_model), roll held level, yaw held; then the attitude error in the
        body frame, the sqrt angle controller and the feedforward of the shaped rate. Returns the error and the rate target."""
        air, st, dt, rate_max = self.air, self.st, self.dt, self.rate_max
        acc_max = [math.radians(gv.get(k, 1000.0)) for k in self.acc_keys]
        demand = (0.0, -stick_pitch * self.angle_max)
        for i in (0, 1):
            err = demand[i] - st["tgt"][i]
            want = _sqrt_controller(err, 1 / self.input_tc, acc_max[i], dt)
            want = min(max(want, -rate_max[i]), rate_max[i])
            st["tgt_rate"][i] = min(max(want, st["tgt_rate"][i] - acc_max[i] * dt), st["tgt_rate"][i] + acc_max[i] * dt)
            st["tgt"][i] += st["tgt_rate"][i] * dt
        st["tgt_rate"][2] = 0.0
        q_t = _quat(*st["tgt"])
        q_c = np.array([air.quat[0], -air.quat[1], -air.quat[2], -air.quat[3]])
        err = _rotvec(_qmul(q_c, q_t))
        rate_tgt = np.empty(3)
        for i in range(3):
            ang_p = float(gv[self.ang_keys[i]])
            lim = min(max(acc_max[i] / 2, self.acc_lim[i][0]), self.acc_lim[i][1])
            rate_tgt[i] = _sqrt_controller(float(err[i]), ang_p, lim, dt) + (st["tgt_rate"][i] if i < 2 else 0.0)
            rate_tgt[i] = min(max(rate_tgt[i], -rate_max[i]), rate_max[i])  # ang_vel_limit
        return err, rate_tgt

    def _rate_pids(self, gv, rate_tgt, gyro):
        """Rate PIDs (AC_PID::update_all), with the integrator held while the mixer limits the axis."""
        st, dt = self.st, self.dt
        out = np.empty(3)
        for i in range(3):
            k_p, k_i, k_d, k_fd, k_fe, k_imax = self.pid_keys[i]
            kp, ki, kd = float(gv[k_p]), float(gv[k_i]), float(gv[k_d])
            fd, fe = float(gv.get(k_fd, 0.0)), float(gv.get(k_fe, 0.0))
            st["fl_t"][i] += self.a_fltt[i] * (rate_tgt[i] - st["fl_t"][i])
            last = st["fl_e"][i]
            st["fl_e"][i] += alpha(fe, dt) * (st["fl_t"][i] - gyro[i] - st["fl_e"][i])
            st["der"][i] += alpha(fd, dt) * ((st["fl_e"][i] - last) / dt - st["der"][i])
            e = st["fl_e"][i]
            if not st["limit"][i] or st["integ"][i] * e < 0:
                imax = float(gv.get(k_imax, IMAX))
                st["integ"][i] = min(max(st["integ"][i] + e * ki * dt, -imax), imax)
            out[i] = kp * e + st["integ"][i] + kd * st["der"][i]
        return out

    def _throttle(self, gv):
        """Vertical position, velocity and acceleration controllers (AC_PosControl::D_update_controller) in the up direction,
        angle boost (AC_AttitudeControl_Multi::get_throttle_boosted) and the motor throttle filter. Returns the filtered throttle
        and the throttle demand before the boost."""
        air, st, dt, hover_thr = self.air, self.st, self.dt, self.hover_thr
        roll, pitch, _ = _euler(air.quat)
        alt, climb = -air.pos[2], -air.vel[2]
        vel_tgt = self.pos_p * (st["alt_tgt"] - alt)
        st["vel_e"] += self.a_vel * (vel_tgt - climb - st["vel_e"])
        acc_tgt = self.vel_p * st["vel_e"]
        acc_up = -float(air.accel_body @ np.array(_rotation_row(air.quat))) - physics.G
        st["acc_e"] += self.a_acc * (acc_tgt - acc_up - st["acc_e"])
        acc_p, acc_i = float(gv.get("PSC_D_ACC_P", ACC_D_P)), float(gv.get("PSC_D_ACC_I", ACC_D_I))
        imax = max(ACC_D_IMAX, hover_thr)
        if not (st["thr_lower"] or st["thr_upper"]) or st["acc_e"] * st["acc_i"] < 0:
            st["acc_i"] = min(max(st["acc_i"] + st["acc_e"] * acc_i * dt, -imax), imax)
        thr_in = min(max(hover_thr + acc_p * st["acc_e"] + st["acc_i"], 0.0), 1.0)
        cos_tilt = math.cos(roll) * math.cos(pitch)
        boosted = thr_in * min(max(10 * cos_tilt, 0.0), 1.0) / min(max(cos_tilt, 0.1), 1.0) if self.angle_boost else thr_in
        st["thr"] += self.a_thr * (boosted - st["thr"])
        return st["thr"], thr_in

    def _mix(self, out, thr, thr_in):
        """Mixer (AP_MotorsMatrix::output_armed_stabilizing): motor thrusts [n] and the limit flags of the PIDs and the throttle."""
        st, factors = self.st, self.factors
        thr = min(max(thr, 0.0), 1.0)
        st["thr_lower"], st["thr_upper"] = thr <= 0.0, thr >= 1.0
        avg_max = max(thr, thr_in * (1 - self.thr_mix) + self.hover_thr * self.thr_mix)
        avg_max = min(max(avg_max, thr), 1.0)
        best = min(0.5, avg_max)
        rp = factors[:, 0] * out[0] + factors[:, 1] * out[1]
        yaw_allowed = 1.0
        for k in range(self.n):
            if factors[k, 2] != 0:
                room = 1 - (best + rp[k]) if out[2] * factors[k, 2] > 0 else best + rp[k]
                yaw_allowed = min(yaw_allowed, max(room, 0.0) / abs(factors[k, 2]))
        yaw_allowed = max(yaw_allowed, YAW_HEADROOM)
        limit = np.zeros(3, bool)
        y = out[2]
        if abs(y) > yaw_allowed:
            y = math.copysign(yaw_allowed, y)
            limit[2] = True
        rpy = rp + factors[:, 2] * y
        lo, hi = float(rpy.min()), float(rpy.max())
        scale = 1.0
        if hi - lo > 1.0:
            scale = 1.0 / (hi - lo)
        if avg_max + lo < 0:
            scale = min(scale, -avg_max / lo)
        hi, lo = hi * scale, lo * scale
        best = -lo
        adj = thr - best
        if scale < 1.0:
            limit[:] = True
            st["thr_upper"] = st["thr_upper"] or adj > 0
            adj = 0.0
        elif adj < 0:
            adj = 0.0
        elif adj > 1 - (best + hi):
            adj = 1 - (best + hi)
            st["thr_upper"] = True
        st["limit"] = limit
        return (best + adj) * factors[:, 3] + scale * rpy

    def _actuator(self, thrust):
        """Thrust [0, 1] to the motor output with MOT_THST_EXPO and the spin limits."""
        thrust = np.clip(thrust, 0.0, 1.0)
        expo = self.expo
        if expo == 0:
            ratio = thrust
        else:
            ratio = ((expo - 1) + np.sqrt((1 - expo) ** 2 + 4 * expo * thrust)) / (2 * expo)
        return self.spin_min + (self.spin_max - self.spin_min) * ratio


def _prefix(vehicle: physics.Vehicle, values: dict, gains: Schedule, payload: float, cruise: bool):
    """The flight before the disturbances, flown once: a hover, then (cruise) full forward stick from the hover.
    Returns the flight and the start of each branch: {"hover" or "cruise": (saved state, record of the last second)}."""
    f = _Flight(vehicle, values, gains, payload)
    f.run(3.0, 0.0, 0.0, None)  # hover
    hover = f.save()
    pre_hover = []
    f.run(1.0, 0.0, -1.0, pre_hover)
    starts = {"hover": (f.save(), pre_hover)}
    if cruise:
        f.restore(hover)
        f.run(SETTLE - 1.0, 1.0, 0.0, None)
        pre_cruise = []
        f.run(1.0, 1.0, -1.0, pre_cruise)
        starts["cruise"] = (f.save(), pre_cruise)
    return f, starts


def _branches(f: _Flight, starts: dict, scenarios) -> list:
    """Fly each (scenario, strength) from its start in starts (_prefix)."""
    results = []
    for scenario, strength in scenarios:
        state, pre = starts["hover" if scenario == "hovergust" else "cruise"]
        f.restore(state)
        rec = list(pre)
        speed = float(np.linalg.norm(f.air.vel - f.air.wind))
        if scenario == "updraft":
            f.air.wind = np.array([0.0, 0.0, -strength])
            f.run(7.0, 1.0, 0.0, rec)
        elif scenario == "crosswind":
            f.air.wind = np.array([0.0, strength, 0.0])
            f.run(7.0, 1.0, 0.0, rec)
        elif scenario == "dash":
            f.run(4.0, -1.0, 0.0, rec)
            f.run(5.0, 0.0, 4.0, rec)
        elif scenario == "hovergust":
            f.air.wind = np.array([strength, 0.0, 0.0])
            f.run(4.0, 0.0, 0.0, rec)
            f.air.wind = np.array([0.0, strength, 0.0])
            f.run(4.0, 0.0, 4.0, rec)
            f.air.wind = np.zeros(3)
            f.run(4.0, 0.0, 8.0, rec)
        else:
            raise ValueError(scenario)
        a = np.array(rec)
        results.append(Result(a[:, 0], a[:, 1:4], a[:, 4:7], a[:, 7], speed))
    return results


def fly_all(vehicle: physics.Vehicle, values: dict, gains: Schedule, scenarios, payload: float = 0.0) -> list:
    """fly for several (scenario, strength): the hover and the cruise before the disturbance are flown once."""
    f, starts = _prefix(vehicle, values, gains, payload, any(name != "hovergust" for name, _ in scenarios))
    return _branches(f, starts, scenarios)


def _pitot(air, chord) -> float:
    """Airspeed of a pitot along chord (hover frame), as SITL Aircraft::update_eas_airspeed: the full airspeed up to PITOT_AOA
    off the axis, a cosine fall to zero at 90 deg, zero beyond."""
    v = sitl._rotation(air.quat).T @ (air.vel - air.wind)
    speed = math.sqrt(v @ v)
    if speed < 1e-6:
        return 0.0
    aoa = math.acos(max(-1.0, min(1.0, float(v @ chord) / speed)))
    if aoa > math.pi / 2:
        return 0.0
    return speed * (math.cos((aoa - PITOT_AOA) * (math.pi / 2) / (math.pi / 2 - PITOT_AOA)) if aoa > PITOT_AOA else 1.0)


def _rotation_row(q):
    """Third row of the body-to-earth rotation: the down component of a body vector."""
    w, x, y, z = q
    return (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))


# The large-disturbance check of a tailsitter tune (predict._predict_wing): at minimum mass, where the throttle is lowest and an
# updraft takes it to zero first. Updrafts from weak (the throttle at the edge of zero: the hardest case for the rate integrator)
# to strong (no throttle at all), a hard stop from cruise, a side gust at cruise and gusts in hover.
CHECK = (("updraft", 1.0), ("updraft", 1.5), ("updraft", 2.0), ("updraft", 3.0), ("updraft", 4.0), ("updraft", 5.0),
         ("crosswind", 6.0), ("hovergust", 6.0), ("dash", 0.0))
WINDOW = {"dash": 9.0, "hovergust": 12.0}  # s of the score from the disturbance; 7 s for the others
LIMIT = 2.2  # deg, largest RMS attitude error of a disturbance (roll or pitch). SITL, hwing at 18 m/s: 1.7-2.3 deg with no limit cycle, 4-10 deg with one; this model reads about 1.5 deg low at the edge (a 1 m/s updraft)
DASH_LIMIT = 6.0  # deg, largest RMS pitch error of the hard stop (the tune follows the stick; the error is mostly lag)
GROUND = 5.0  # m, lowest altitude in any scenario (each starts at 40 m or higher): lower is a crash, and the plant stops on the ground


@dataclass
class Check:
    rows: list  # (scenario, strength, score dict)
    worst: float  # deg, the largest RMS attitude error of the disturbances
    dash: float  # deg, RMS pitch error of the hard stop
    alt_min: float  # m, the lowest altitude of all scenarios

    @property
    def ok(self) -> bool:
        return self.worst <= LIMIT and self.dash <= DASH_LIMIT and self.alt_min >= GROUND


# Worker processes for check(): the shared hover and cruise (19 of the 89 s) are flown once, then each worker flies its own group
# of branches from the saved state, so the results are the same numbers as one serial fly_all (tests/test_upset.py).
# Serial by default: a spawned worker imports the __main__ module of the program, so only the guarded entry points (cli.main,
# app.py) turn the workers on (use_workers). ARDUMORPH_WORKERS sets the count; the browser (Pyodide) has no processes.
WORKERS = int(os.environ.get("ARDUMORPH_WORKERS") or 1)
_pool = None


def use_workers():
    """Fly the check in worker processes, one for each scenario up to the CPU count (unless ARDUMORPH_WORKERS is set)."""
    global WORKERS
    if not os.environ.get("ARDUMORPH_WORKERS"):
        WORKERS = min(os.cpu_count() or 1, len(CHECK))


def _workers():
    """The pool of worker processes, or None when the check flies in turn (WORKERS 1, the browser, no processes here)."""
    global _pool
    if WORKERS <= 1 or sys.platform == "emscripten":
        return None
    if _pool is None:
        try:
            import concurrent.futures
            import multiprocessing
            _pool = concurrent.futures.ProcessPoolExecutor(WORKERS, mp_context=multiprocessing.get_context("spawn"))
            atexit.register(_pool.shutdown, cancel_futures=True)
        except (OSError, NotImplementedError, RuntimeError):
            return None
    return _pool


def _start(fn, *args):
    """Start fn(*args) in a worker process if there are workers. Returns a function that gives the result (fn here if the
    pool cannot run it)."""
    global _pool
    pool = _workers()
    if pool is None:
        return lambda: fn(*args)
    try:
        job = pool.submit(fn, *args)
    except (OSError, NotImplementedError, RuntimeError):
        _pool = None
        return lambda: fn(*args)

    def result():
        global _pool
        try:
            return job.result()
        except (OSError, NotImplementedError, RuntimeError):  # a broken pool: fly it here
            _pool = None
            return fn(*args)
    return result


def _fly_groups(vehicle, values, gains, scenarios) -> list:
    """fly_all, with the branches in worker processes: the prefix is flown once here and its saved state goes to each worker."""
    k = min(WORKERS, len(scenarios))
    if k <= 1 or _workers() is None:
        return fly_all(vehicle, values, gains, scenarios)
    f, starts = _prefix(vehicle, values, gains, 0.0, any(name != "hovergust" for name, _ in scenarios))
    groups = [list(range(len(scenarios)))[i::k] for i in range(k)]
    jobs = [_start(_branches, f, starts, [scenarios[i] for i in g]) for g in groups]
    out = [None] * len(scenarios)
    for g, job in zip(groups, jobs):
        for i, r in zip(g, job()):
            out[i] = r
    return out


def check(prediction, scenarios=CHECK) -> Check:
    """Fly a tailsitter prediction through scenarios with its firmware values and Lua schedule at minimum mass (the lowest
    throttle, worst in an updraft). With a payload range, the hard stop is also flown at maximum mass (the most inertia)."""
    vehicle = prediction.vehicle
    span = vehicle.spec.mass_max - vehicle.spec.mass_min
    heavy = None
    if span > 0 and any(name == "dash" for name, _ in scenarios):  # in a worker, while the minimum-mass flights run
        heavy = _start(fly_all, vehicle, prediction.values, schedule(prediction, heavy=True), [("dash", 0.0)], span)
    results = _fly_groups(vehicle, prediction.values, schedule(prediction), scenarios)
    rows = [(name, g, r.score(WINDOW.get(name, 7.0))) for (name, g), r in zip(scenarios, results)]
    if heavy is not None:
        rows.append(("dash_max", 0.0, heavy()[0].score(WINDOW["dash"])))
    err = lambda s: max(s["pitch_err_rms"], s["roll_err_rms"])
    worst = max([err(s) for name, _, s in rows if not name.startswith("dash")], default=0.0)
    dash = max([s["pitch_err_rms"] for name, _, s in rows if name.startswith("dash")], default=0.0)
    return Check(rows, worst, dash, min(s["alt_min"] for _, _, s in rows))


def report(result: Check, tried: list, chosen) -> str:
    """Markdown section of the check. tried: [(rate P floor, Check or None)] in order; None: the tune misses the margin limits."""
    label = {"updraft": "updraft at cruise", "crosswind": "side gust at cruise", "hovergust": "gusts in hover", "dash": "hard stop from cruise",
             "dash_max": "hard stop from cruise, maximum mass"}
    lines = ["## Large disturbances", "",
             "The nonlinear plant flown in QHOVER with the firmware limits (upset.py): motors at zero throttle, rate limits, integrator limits.",
             f"Limits: {LIMIT:g} deg RMS attitude error in a disturbance, {DASH_LIMIT:g} deg RMS pitch error in the hard stop, "
             f"{GROUND:g} m lowest altitude.", "",
             "| rate P floor at airspeed (x start) | worst disturbance (deg) | hard stop (deg) | lowest altitude (m) | result |",
             "|---|---|---|---|---|"]
    for floor, c in tried:
        name = "none" if floor is None else f"{floor:g}"
        mark = " (chosen)" if floor == chosen else ""
        if c is None:
            lines.append(f"| {name} | - | - | - | margins fail |")
        else:
            lines.append(f"| {name} | {c.worst:.1f} | {c.dash:.1f} | {c.alt_min:.0f} | {'pass' if c.ok else 'fail'}{mark} |")
    lines += ["", "| scenario | strength (m/s) | pitch error RMS (deg) | roll error RMS (deg) | pitch rate RMS (deg/s) | altitude change (m) |",
              "|---|---|---|---|---|---|"]
    for name, g, s in result.rows:
        lines.append(f"| {label.get(name, name)} | {g:g} | {s['pitch_err_rms']:.1f} | {s['roll_err_rms']:.1f} | {s['q_rms']:.0f} | {s['alt_dev']:.1f} |")
    if not result.ok:
        lines += ["", "No rate P floor of the ladder meets the check: fly the first gusty flights with the oscillation guard on."]
    return "\n".join(lines) + "\n"
