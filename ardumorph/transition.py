"""VTOL transition smoothness optimizer and nonlinear longitudinal 3-DOF simulator."""

import math
from dataclasses import dataclass

import numpy as np

from . import aero
from .physics import G, RHO, SPIN_MAX, SPIN_MIN, Vehicle


@dataclass
class TransitionMetrics:
    direction: str  # "forward" or "back"
    max_alt_error_m: float
    sink_m: float
    climb_m: float
    duration_s: float
    peak_pitch_err_deg: float


def _rot_pitch(pitch: float) -> np.ndarray:
    """Spec frame to earth frame (x fwd, y right, z down) for spec pitch (rad, negative = nose down/fwd)."""
    cp, sp = math.cos(pitch), math.sin(pitch)
    return np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])


def _cruise_trim_pitch(vehicle: Vehicle, v_cruise: float) -> float:
    """Spec-frame pitch (rad) where aero lift balances weight at v_cruise."""
    spec, mass = vehicle.spec, vehicle.max.mass
    is_tailsit = (spec.vtol and spec.vtol.kind == "tailsitter") or (spec.vtol is None and not spec.surfaces)
    lo, hi = (-spec.incidence, -spec.incidence + math.radians(14.0)) if is_tailsit else (math.radians(-6.0), math.radians(14.0))

    def lift_up(pitch_rad):
        r = _rot_pitch(pitch_rad)
        v_body = v_cruise * r[0]
        f_body = sum((aero.wing_loads(w, vehicle.max.cg, v_body, np.zeros(3), spec.cd0)[0] for w in spec.wings), np.zeros(3))
        return -float(r[2] @ f_body)

    for _ in range(36):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if lift_up(mid) < mass * G else (lo, mid)
    return 0.5 * (lo + hi)


def transition_params(vehicle: Vehicle, v_min: float, v_cruise: float, trim_aoa_deg: float | None = None) -> dict:
    """Compute VTOL transition parameters that hold vertical force equilibrium (T_z + L ≈ mg).

    Supports QuadPlane lift+cruise, Tiltrotor, control-surface Tailsitter, and motors-only Tailsitter.
    """
    spec = vehicle.spec
    twr = max(float(vehicle.min.twr), 1.3)
    vtol_kind = spec.vtol.kind if spec.vtol else "tailsitter"
    is_tailsit = vtol_kind == "tailsitter"
    if trim_aoa_deg is None:
        p_rad = _cruise_trim_pitch(vehicle, v_cruise)
        aoa_deg = float(np.degrees(spec.incidence + p_rad)) if is_tailsit else float(np.degrees(p_rad))
    else:
        aoa_deg = trim_aoa_deg

    s_lift = max(sum(w.area * abs(math.cos(w.dihedral)) for w in spec.wings), 1e-4)
    v_stall = math.sqrt(2.0 * vehicle.max.mass * G / (RHO * s_lift * 1.15))
    v_assist = round(min(max(1.05 * v_stall, v_min - 2.0), 0.90 * v_min), 1)
    if is_tailsit:
        a_fwd = max(G * math.sqrt(max(twr**2 - 1.0, 0.25)) * 0.45, 2.5)
    elif vtol_kind == "tiltrotor":
        a_fwd = max(G * math.sin(math.radians(55.0)) * (twr * 0.45), 2.5)
    else:
        a_fwd = max(2.8, 0.28 * G * min(twr, 3.0))

    t_accel = max(v_min, v_assist) / a_fwd
    trans_ms = int(np.clip(round(1000.0 * (t_accel + 2.0) / 50.0) * 50, 3500, 12000))
    decel = float(np.clip(round(0.18 * G * (v_min / max(v_cruise, 1.0)) + 1.1, 2), 1.5, 4.0))
    posz_p = float(np.clip(round(1.4 + 0.30 * (twr - 1.5), 2), 1.0, 2.8))
    velz_p = float(np.clip(round(5.5 + 0.60 * (twr - 1.5), 2), 4.5, 8.0))

    out = {
        "Q_ASSIST_SPEED": v_assist,
        "Q_TRANSITION_MS": trans_ms,
        "Q_TRANS_DECEL": decel,
        "Q_P_D_POS_P": posz_p,
        "Q_P_D_VEL_P": velz_p,
        "PTCH_TRIM_DEG": round(float(np.clip(aoa_deg, -10.0, 10.0)), 2),
    }
    if vtol_kind in ("quadplane", "tiltrotor"):
        out["Q_VFWD_GAIN"] = 0.05
    if vtol_kind == "tiltrotor":
        tilt_max = spec.vtol.tilt_max_deg if spec.vtol else 45.0
        cap = float(np.clip(spec.vtol.tilt_rate_dps, 10.0, 300.0)) if spec.vtol else 90.0
        # ArduPlane: Q_TILT_RATE_DN tilts downward (hover -> FW); Q_TILT_RATE_UP tilts upward (FW -> hover).
        rate_dn = float(np.clip(round(90.0 / max(t_accel * 1.1, 1.2), 1), 10.0, min(90.0, cap)))
        rate_up = float(np.clip(round(90.0 / max((v_cruise - v_min) / decel, 1.2), 1), 10.0, min(90.0, cap)))
        out |= {"Q_TILT_MAX": tilt_max, "Q_TILT_RATE_UP": rate_up, "Q_TILT_RATE_DN": rate_dn}
    elif is_tailsit:
        view_deg = float(np.degrees(spec.incidence))
        # The firmware ends the forward transition on the pitch angle (Q_TAILSIT_ANGLE) alone. A fast pitch-over hands the
        # vehicle to fixed-wing control while it still hovers: TECS takes full throttle, the motors saturate and the pitch
        # loop loses authority. SITL (wing45, hwing): 50 deg/s tripped the oscillation guard; 20 deg/s with the handover at
        # the wing angle did not, and halved the rate peaks in updrafts (local/dev/wing_disturb.py).
        rat_fw = float(np.clip(round(view_deg / max(t_accel * 0.65, 0.90), 1), 10.0, 20.0))
        rat_vt = float(np.clip(round(view_deg / 0.85, 1), 40.0, 65.0))
        out |= {"Q_TAILSIT_RAT_FW": rat_fw, "Q_TAILSIT_RAT_VT": rat_vt}
        if spec.vtol is None:
            # Back transition: the firmware holds hover (or cruise) throttle until the nose is up, and the vehicle trades its
            # speed for height. SITL (wing45, hwing, from 17 m/s): the climb fell from 7-9 m to about 2 m at a quarter of
            # hover thrust, with 0.3 m loss and no guard trip. Q_TAILSIT_THR_VT is an actuator level (thrust_to_actuator).
            t, e = 0.25 * float(vehicle.min.hover), float(vehicle.prop.expo)
            curve = t if abs(e) < 1e-6 else ((e - 1) + math.sqrt((1 - e) ** 2 + 4 * e * t)) / (2 * e)
            out["Q_TAILSIT_THR_VT"] = round(100 * (SPIN_MIN + (SPIN_MAX - SPIN_MIN) * curve))
    return out


def _transition_rates(vehicle: Vehicle, params: dict) -> tuple[str, float, float, float, float]:
    """Return (kind, tilt_max_rad, rate_fwd_rad_s, rate_back_rad_s, view_rad)."""
    spec = vehicle.spec
    kind = spec.vtol.kind if spec.vtol else "tailsitter"
    if kind == "tailsitter":
        view_rad = float(spec.incidence)
        return kind, view_rad, math.radians(params.get("Q_TAILSIT_RAT_FW", 50.0)), math.radians(params.get("Q_TAILSIT_RAT_VT", 50.0)), view_rad
    if kind == "tiltrotor":
        # Q_TILT_RATE_DN = hover -> FW (0 inherits Q_TILT_RATE_UP); Q_TILT_RATE_UP = FW -> hover.
        q_up = float(params.get("Q_TILT_RATE_UP", 40.0))
        q_dn = float(params.get("Q_TILT_RATE_DN", 0.0))
        return kind, math.radians(90.0), math.radians(q_dn if q_dn > 0 else q_up), math.radians(q_up), 0.0
    return kind, math.radians(15.0), math.radians(20.0), math.radians(25.0), 0.0


def _step_pitch(is_tailsit: bool, kind: str, in_q: bool, is_fwd: bool, u: float, z: float, vz: float,
                v_cruise: float, v_min: float, v_assist: float, tilt_ang: float,
                pitch_target_fw: float, pitch_cruise: float) -> tuple[float, float, float]:
    """Return (spec-frame pitch, nacelle tilt, pitch error deg) for one simulation step."""
    fw_hold = (not in_q) or (is_tailsit and not is_fwd and u > max(v_assist, 1.05 * v_min))
    if fw_hold:
        d_th = float(np.clip(0.18 * z + 0.25 * vz + 0.04 * max(0.0, v_cruise - u) / max(v_cruise, 1.0), -0.18, 0.25))
        pitch_spec = pitch_target_fw + d_th
        err_deg = abs(math.degrees(pitch_spec - pitch_cruise)) if not in_q else 0.0
        return pitch_spec, 0.0, err_deg
    if is_tailsit:
        return max(pitch_cruise, -tilt_ang), 0.0, 0.0
    pitch_spec = (-0.04 if is_fwd else 0.05) + float(np.clip(0.06 * z + 0.08 * vz, -0.10, 0.10))
    return pitch_spec, (tilt_ang if kind == "tiltrotor" else 0.0), 0.0


def _aero_loads(vehicle: Vehicle, r: np.ndarray, u: float, vz: float) -> tuple[float, float]:
    """Return (lift_up, drag_fwd) in earth frame (N)."""
    spec = vehicle.spec
    v_body = u * r[0] + vz * r[2]
    speed = float(np.linalg.norm(v_body))
    f_body = sum((aero.wing_loads(w, vehicle.min.cg, v_body, np.zeros(3), spec.cd0)[0] for w in spec.wings), np.zeros(3))
    if speed > 0.2:
        f_body = f_body - 0.5 * RHO * speed * spec.body_drag_area * v_body
    return -float(r[2] @ f_body), float(r[0] @ f_body)


def simulate_transition(vehicle: Vehicle, params: dict, direction: str = "forward", dt: float = 0.005) -> TransitionMetrics:
    """Simplified 3-DOF longitudinal VTOL transition simulation (forward or back)."""
    spec = vehicle.spec
    kind, tilt_max, rate_fwd, rate_back, _ = _transition_rates(vehicle, params)
    is_tailsit, is_fwd = kind == "tailsitter", direction == "forward"
    mass, weight = vehicle.min.mass, vehicle.min.mass * G
    max_thrust = float(vehicle.min.twr) * weight
    v_cruise = float(spec.cruise or params.get("AIRSPEED_CRUISE", 18.0))
    v_min = float(spec.airspeed_min or params.get("AIRSPEED_MIN", 0.65 * v_cruise))
    v_assist = float(params.get("Q_ASSIST_SPEED", 1.15 * v_min))
    trans_s = float(params.get("Q_TRANSITION_MS", 5000)) / 1000.0
    decel = float(params.get("Q_TRANS_DECEL", 2.0))
    posz_p, velz_p = float(params.get("Q_P_D_POS_P", 1.0)), float(params.get("Q_P_D_VEL_P", 5.0))
    ptch_trim = math.radians(float(params.get("PTCH_TRIM_DEG", 0.0)))
    pitch_cruise = _cruise_trim_pitch(vehicle, v_cruise)
    pitch_target_fw = (ptch_trim - spec.incidence) if is_tailsit else ptch_trim

    u, vz, z = (0.0 if is_fwd else v_cruise), 0.0, 0.0
    tilt_ang = 0.0 if is_fwd else tilt_max
    fwd_thrust, hover_thrust = (0.0, weight) if is_fwd else (0.15 * weight, 0.0)
    in_q, timer, timer_active = is_fwd, 0.0, False
    pitch_err_peak = z_min = z_max = 0.0
    t, t_end, settle_t = 0.0, max(trans_s + 5.0, 12.0), None

    for _ in range(int(t_end / dt)):
        t += dt
        if is_fwd:
            if t > 0.15 and in_q:
                if kind == "quadplane":
                    fwd_thrust += (min(0.45 * weight, mass * 0.35 * G) - fwd_thrust) * dt / 0.25
                else:
                    tilt_ang = min(tilt_max, tilt_ang + rate_fwd * dt)
            timer_active = timer_active or (u >= v_assist and (kind == "quadplane" or tilt_ang >= 0.85 * tilt_max))
            timer += dt if timer_active else 0.0
            if in_q and timer_active and timer >= trans_s * 0.25 and u >= max(v_assist, 0.72 * v_cruise):
                in_q = False
        else:
            in_q = t > 0.05
            if in_q and ((not is_tailsit) or u <= max(v_assist, 1.05 * v_min)):
                tilt_ang = max(0.0, tilt_ang - rate_back * dt)
                fwd_thrust = max(0.0, fwd_thrust - weight * dt / 0.25)

        pitch_spec, nacelle_tilt, err_deg = _step_pitch(
            is_tailsit, kind, in_q, is_fwd, u, z, vz, v_cruise, v_min, v_assist, tilt_ang, pitch_target_fw, pitch_cruise
        )
        pitch_err_peak = max(pitch_err_peak, err_deg)
        r = _rot_pitch(pitch_spec)
        lift_up, drag_fwd = _aero_loads(vehicle, r, u, vz)

        req_lift = weight + mass * (-velz_p * (-posz_p * z - vz)) - lift_up
        # Spec frame: +x forward, -z up; tilted lift-rotor thrust unit vector in earth frame.
        thrust_dir_earth = r @ np.array([math.sin(nacelle_tilt), 0.0, -math.cos(nacelle_tilt)])
        up_per_n, fwd_per_n = -float(thrust_dir_earth[2]), float(thrust_dir_earth[0])

        if in_q or (u < v_assist and req_lift > 0.05 * weight):
            hover_cmd = np.clip(req_lift / max(up_per_n, 0.20), 0.02 * weight if not is_fwd else 0.0, max_thrust)
            hover_thrust += (float(hover_cmd) - hover_thrust) * min(1.0, dt / max(vehicle.min.tau_m, 0.02))
            t_vert = hover_thrust * up_per_n
            t_horiz = hover_thrust * fwd_per_n + (fwd_thrust if kind == "quadplane" and is_fwd else 0.0)
            if not is_fwd and u > 0.3:
                t_horiz = max(-mass * decel, min(t_horiz, 0.0))
        else:
            hover_thrust = max(0.0, hover_thrust * (1.0 - dt / 0.15))
            cruise_thrust = max(0.0, -drag_fwd + mass * 1.4 * (v_cruise - u))
            t_vert = hover_thrust * up_per_n + cruise_thrust * math.sin(max(pitch_spec, 0.0))
            t_horiz = hover_thrust * fwd_per_n + cruise_thrust

        u = max(0.0, u + ((t_horiz + drag_fwd) / mass) * dt)
        vz += ((weight - lift_up - t_vert) / mass) * dt
        z += vz * dt
        z_min, z_max = min(z_min, z), max(z_max, z)
        if settle_t is None and ((is_fwd and not in_q and u >= 0.92 * v_cruise and abs(vz) < 0.3) or (not is_fwd and u <= 0.6 and abs(vz) < 0.3)):
            settle_t = t

    return TransitionMetrics(direction, max(abs(z_min), abs(z_max)), max(0.0, z_max), max(0.0, -z_min), settle_t or t_end, pitch_err_peak)
