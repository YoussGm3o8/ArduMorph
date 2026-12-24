"""Fixed-wing aircraft and VTOL (QuadPlane, Tiltrotor, surface Tailsitter) tuning for ArduPlane 4.7."""

import math
from dataclasses import replace

import numpy as np

from . import aero, export, lua, slew, surrogate, transition, tune
from .frames import motor_channels
from .physics import ACC_MAX_RANGE, G, RHO, Vehicle, mass_properties
from .spec import SpecError, TuneError

# ArduPlane AP_FW_Controller scales AC_PID by (degrees(1) / 45) * (SCALING_SPEED / V)^2.
FW_SCALE = math.degrees(1.0) / 45.0  # 4 / pi
MIXING_GAIN = 0.5  # ArduPlane default elevon / V-tail ruddervator mixing scale
TRIM_LIMIT = 0.6  # largest share of the pitch travel that the trim may use: the rest is for control
BANK_LOAD = 1 / math.cos(math.radians(45.0))  # load factor in a level turn at ROLL_LIMIT_DEG (ArduPlane default 45 deg)
# Upper limits of rate P, I, D and angle P (1 / TCONST): the documented ranges of ArduPlane 4.7 AP_RollController and
# AP_PitchController (RATE_P <= 0.35, RATE_I <= 0.6, RATE_D <= 0.03, 2SRV_TCONST 0.4 to 1.0 s). With the multirotor bounds the
# tuner took RATE_I to 2.0 and TCONST to 0.33 s: an integrator corner near the crossover and an angle loop outside the
# documented range.
FW_MAX = (0.35, 0.6, 0.03)
FW_ANGLE_P = (1.0, 2.5)


def glauert_tau_f(chord_fraction: float) -> float:
    """Thin-airfoil Glauert flap effectiveness factor for trailing-edge chord fraction E in [0, 1]."""
    theta_f = math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * chord_fraction)))
    return (theta_f + math.sin(theta_f)) / math.pi


def glauert_cm_delta(chord_fraction: float, cl_alpha: float) -> float:
    """Thin-airfoil quarter-chord pitching-moment derivative dCm/ddelta scaled by finite-span cl_alpha."""
    theta_f = math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * chord_fraction)))
    return -0.5 * math.sin(theta_f) * (1.0 + math.cos(theta_f)) * (cl_alpha / (2.0 * math.pi))


def _fw_frame(spec) -> np.ndarray:
    """Rotation matrix R_fw (spec frame -> ArduPlane fixed-wing body frame, rows = [X_fw, Y_fw, Z_fw])."""
    is_tailsit = (spec.vtol is not None and spec.vtol.kind == "tailsitter") or (spec.vtol is None and bool(spec.rotors))
    if not is_tailsit:
        return np.eye(3)
    c, s = math.cos(spec.incidence), math.sin(spec.incidence)
    return np.array([[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]])


def _surface_effectiveness(vehicle: Vehicle, cg: np.ndarray, inertia: np.ndarray, airspeed: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Fixed-wing roll, pitch, yaw authority (rad/s^2 per unit command), active mask [3], and per-axis servo lag [3]."""
    spec = vehicle.spec
    r_fw = _fw_frame(spec)
    j = np.diag(r_fw @ inertia @ r_fw.T)
    ka, active = np.zeros(3), np.zeros(3, dtype=bool)
    tau_num = np.zeros(3)

    for s in spec.surfaces:
        w = spec.wings[s.wing]
        _, _, _, aspect, strip_pos, span_s, normal_s = aero.wing_geom(w)
        chord_len = w.area / w.span
        cl_alpha = 2 * math.pi * aspect / (2 + math.sqrt(4 + aspect**2))
        tau_f = glauert_tau_f(s.chord_fraction)
        cm_delta = glauert_cm_delta(s.chord_fraction, cl_alpha)
        q_strip = 0.5 * RHO * airspeed**2 * (w.area / aero.STRIPS)
        dm_lift = np.cross(strip_pos - cg, q_strip * (cl_alpha * tau_f * s.max_deflection) * normal_s)
        dm_qc = (q_strip * chord_len * (cm_delta * s.max_deflection)) * span_s
        mix = MIXING_GAIN if s.kind in ("elevon", "ruddervator") else 1.0
        dmoment = mix * ((dm_lift + dm_qc) @ r_fw.T)

        mask = aero.surface_weights(w, s.span_fraction, rudder=s.kind == "rudder")
        if s.kind in ("aileron", "elevon"):
            roll_m = float(np.sum(mask * np.abs(dmoment[:, 0])))
            if roll_m > 0:
                dk = roll_m / j[0]
                ka[0] += dk
                tau_num[0] += dk * s.tau_servo
                active[0] = True
        if s.kind in ("elevator", "elevon", "ruddervator"):
            pitch_m = abs(float(np.sum(mask * dmoment[:, 1])))
            if pitch_m > 0:
                dk = pitch_m / j[1]
                ka[1] += dk
                tau_num[1] += dk * s.tau_servo
                active[1] = True
        if s.kind in ("rudder", "ruddervator"):
            yaw_m = float(np.sum(mask * np.abs(dmoment[:, 2]))) if s.kind == "ruddervator" else abs(float(np.sum(mask * dmoment[:, 2])))
            if yaw_m > 0:
                dk = yaw_m / j[2]
                ka[2] += dk
                tau_num[2] += dk * s.tau_servo
                active[2] = True

    mean_tau = float(np.mean([s.tau_servo for s in spec.surfaces])) if spec.surfaces else 0.04
    tau_axis = np.where(ka > 0, tau_num / np.maximum(ka, 1e-12), mean_tau)
    return ka, active, tau_axis


def hover_wash(spec, t_hover: np.ndarray, cg: np.ndarray, j: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Authority (rad/s^2 per unit command) of the control surfaces in the propeller wash in a hover, about the hover roll, pitch and yaw axes, and
    the servo lag of each. The firmware gives the hover pitch, yaw and roll outputs to the elevator, the ailerons and the rudder
    (Tailsitter::output), scaled to the hover throttle, and the motors get the same outputs."""
    ka, lag = np.zeros(3), np.zeros(3)
    for s in spec.surfaces:
        strips = aero.wash_strips(spec, s)
        if not strips:
            continue
        w = spec.wings[s.wing]
        _, _, _, aspect, pos, span_s, normal_s = aero.wing_geom(w)
        cl_alpha = 2 * math.pi * aspect / (2 + math.sqrt(4 + aspect**2))
        cl, cm = cl_alpha * glauert_tau_f(s.chord_fraction), glauert_cm_delta(s.chord_fraction, cl_alpha)
        mask = aero.surface_weights(w, s.span_fraction, rudder=s.kind == "rudder")
        mix = MIXING_GAIN if s.kind in ("elevon", "ruddervator") else 1.0
        both, apart = np.zeros(3), np.zeros(3)  # the halves of the surface together, and against each other
        for k, i in strips:
            radius = 0.5 * (spec.rotors[i].prop_diameter or spec.prop_diameter)
            force = mix * s.max_deflection * mask[k] * t_hover[i] / (math.pi * radius**2) * w.area / aero.STRIPS
            moment = force * (cl * np.cross(pos[k] - cg, normal_s[k]) + cm * w.area / w.span * span_s[k])
            both += moment
            apart += moment if pos[k][1] >= 0 else -moment
        # one centered V-tail wing has a servo for each half; two V-tail panels are two surfaces, each with its servo
        vee = apart[0] if abs(w.position[1]) < 1e-3 else both[0]
        axes = {"aileron": (0.0, 0.0, apart[2]), "elevon": (0.0, both[1], apart[2]), "elevator": (0.0, both[1], 0.0),
                "rudder": (both[0], 0.0, 0.0), "ruddervator": (vee, both[1], 0.0)}[s.kind]
        add = np.abs(axes) / j
        ka, lag = ka + add, lag + add * s.tau_servo
    return ka, np.where(ka > 0, lag / np.maximum(ka, 1e-12), 0.0)


def _level_aoa(vehicle: Vehicle, cg: np.ndarray, mass: float, airspeed: float) -> float:
    """Fixed-wing pitch angle of attack (rad) where wing lift balances weight in level cruise."""
    spec = vehicle.spec
    r_fw = _fw_frame(spec)

    def lift_z(alpha):
        v_spec = r_fw.T @ (airspeed * np.array([math.cos(alpha), 0.0, math.sin(alpha)]))
        f_spec = aero.wings_loads(spec, cg, v_spec, np.zeros(3))[0]
        f = r_fw @ f_spec
        return -float(f[2]) * math.cos(alpha) + float(f[0]) * math.sin(alpha)  # vertical: the body is pitched by alpha

    # the lift falls after the stall: bisect on the attached side, up to the angle of the most lift
    last = max([20.0, *(math.degrees(w.stall - w.incidence + spec.incidence) + 2.0 for w in spec.wings)])  # a wing with a low aspect ratio stalls late
    grid = np.radians(np.arange(-15.0, min(last, 37.0) + 0.01, 0.5))
    lifts = [lift_z(a) for a in grid]
    k = int(np.argmax(lifts))
    if lifts[k] < mass * G * 0.5:
        raise SpecError(f"wings cannot generate enough lift at {airspeed:.1f} m/s for {mass:.2f} kg; increase aero.airspeed_min_ms or the wing area")
    lo, hi = float(grid[max(k - 1, 0)]), float(grid[min(k + 1, len(grid) - 1)])
    for _ in range(30):  # ternary search of the peak between the grid points
        m1, m2 = lo + (hi - lo) / 3, hi - (hi - lo) / 3
        lo, hi = (m1, hi) if lift_z(m1) < lift_z(m2) else (lo, m2)
    peak = 0.5 * (lo + hi)
    if lift_z(peak) < mass * G:  # too heavy for this speed: the angle of the most lift, not a stalled angle
        return peak
    lo, hi = math.radians(-15.0), peak
    for _ in range(36):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if lift_z(mid) < mass * G else (lo, mid)
    return 0.5 * (lo + hi)


def _aero_damping(vehicle: Vehicle, cg: np.ndarray, inertia: np.ndarray, airspeed: float, alpha: float) -> np.ndarray:
    """Natural aerodynamic rate damping [3] (1/s) in the fixed-wing body frame (roll, pitch, yaw)."""
    spec = vehicle.spec
    r_fw = _fw_frame(spec)
    j = np.diag(r_fw @ inertia @ r_fw.T)
    v_spec = r_fw.T @ (airspeed * np.array([math.cos(alpha), 0.0, math.sin(alpha)]))
    eps = 0.05
    damp = np.zeros(3)
    for ax in range(3):
        w_fw = np.zeros(3)
        w_fw[ax] = eps
        w_spec = r_fw.T @ w_fw
        dm_spec = aero.wings_loads(spec, cg, v_spec, w_spec)[1] - aero.wings_loads(spec, cg, v_spec, -w_spec)[1]
        damp[ax] = max(-float((r_fw @ dm_spec)[ax]) / (2 * eps * j[ax]), 0.0)
    return damp


def _aero_stiffness(vehicle: Vehicle, cg: np.ndarray, inertia: np.ndarray, airspeed: float, alpha: float) -> np.ndarray:
    """Natural aerodynamic restoring stiffness [3] (rad^2/s^2) in FW frame: [0, -M_alpha/Iyy, -N_beta/Izz]."""
    spec = vehicle.spec
    r_fw = _fw_frame(spec)
    j = np.diag(r_fw @ inertia @ r_fw.T)
    eps = math.radians(1.0)
    stiff = np.zeros(3)
    # Pitch stiffness -dM/dalpha / Iyy
    v_p = r_fw.T @ (airspeed * np.array([math.cos(alpha + eps), 0.0, math.sin(alpha + eps)]))
    v_m = r_fw.T @ (airspeed * np.array([math.cos(alpha - eps), 0.0, math.sin(alpha - eps)]))
    dm_a = aero.wings_loads(spec, cg, v_p, np.zeros(3))[1] - aero.wings_loads(spec, cg, v_m, np.zeros(3))[1]  # with the downwash, as the plant
    stiff_p = -float((r_fw @ dm_a)[1]) / (2 * eps * j[1])
    if stiff_p < -1e-6:
        raise SpecError(
            f"negative pitch static margin ({stiff_p:.2f} rad^2/s^2 at {airspeed:.1f} m/s): "
            "CG is behind the aerodynamic neutral point; move CG forward, shift wing/tail aft, or add wing sweep"
        )
    stiff[1] = max(stiff_p, 0.0)
    # Directional weathercock stiffness dN/dbeta / Izz (positive sideslip +v_y restores with +N_z)
    vb_p = r_fw.T @ (airspeed * np.array([math.cos(alpha) * math.cos(eps), math.sin(eps), math.sin(alpha) * math.cos(eps)]))
    vb_m = r_fw.T @ (airspeed * np.array([math.cos(alpha) * math.cos(eps), -math.sin(eps), math.sin(alpha) * math.cos(eps)]))
    dm_b = aero.wings_loads(spec, cg, vb_p, np.zeros(3))[1] - aero.wings_loads(spec, cg, vb_m, np.zeros(3))[1]
    stiff_y = float((r_fw @ dm_b)[2]) / (2 * eps * j[2])
    if any(abs(math.sin(w.dihedral)) > 0.2 for w in spec.wings) and stiff_y < -1e-6:
        raise SpecError(
            f"negative directional stability ({stiff_y:.2f} rad^2/s^2 at {airspeed:.1f} m/s): "
            "vertical or V-tail fin is ahead of CG"
        )
    stiff[2] = max(stiff_y, 0.0)
    return stiff


def _path_rate(vehicle: Vehicle, cg: np.ndarray, mass: float, airspeed: float, alpha: float) -> np.ndarray:
    """Rate [3] (1/s) at which the flight path follows the body: [0, L_alpha, -Y_beta] / (mass * airspeed)."""
    spec = vehicle.spec
    r_fw = _fw_frame(spec)
    eps = math.radians(1.0)

    def force(a, b):
        """Force of the wings across the airflow, (side, lift)."""
        v = np.array([math.cos(a) * math.cos(b), math.sin(b), math.sin(a) * math.cos(b)])
        f = r_fw @ aero.wings_loads(spec, cg, r_fw.T @ (airspeed * v), np.zeros(3))[0]
        return np.array([f[1], f[0] * math.sin(a) - f[2] * math.cos(a)])

    side = (force(alpha, -eps) - force(alpha, eps))[0]
    lift = (force(alpha + eps, 0.0) - force(alpha - eps, 0.0))[1]
    return np.maximum([0.0, lift, side], 0.0) / (2 * eps * mass * airspeed)


def _pitch_lift(spec, cg: np.ndarray, airspeed: float) -> float:
    """N, the lift that a full nose-up command of the pitch control surfaces adds (less than 0 for a surface behind the CG)."""
    r_fw, lift = _fw_frame(spec), 0.0
    for s in spec.surfaces:
        if s.kind not in ("elevator", "elevon", "ruddervator"):
            continue
        w = spec.wings[s.wing]
        _, _, _, aspect, pos, span_s, normal_s = aero.wing_geom(w)
        cl_alpha = 2 * math.pi * aspect / (2 + math.sqrt(4 + aspect**2))
        size = aero.surface_weights(w, s.span_fraction) * 0.5 * RHO * airspeed**2 * w.area / aero.STRIPS * s.max_deflection
        size = size * (MIXING_GAIN if s.kind != "elevator" else 1.0)
        force = (size * cl_alpha * glauert_tau_f(s.chord_fraction))[:, None] * normal_s
        couple = (size * glauert_cm_delta(s.chord_fraction, cl_alpha) * w.area / w.span)[:, None] * span_s
        moment = float(((np.cross(pos - cg, force) + couple) @ r_fw.T)[:, 1].sum())
        lift -= math.copysign(1.0, moment) * float((force @ r_fw.T)[:, 2].sum())
    return lift


def pitch_trim(vehicle: Vehicle, payload: float, airspeed: float, load: float = 1.0) -> float:
    """Share of the pitch control travel (0 to 1 and above) that holds the pitch moment of the wings in level flight
    (load 1) or in a level turn (load > 1). The deflected surface also changes the lift, and the wing makes up for it with its angle of
    attack: on a tailless vehicle this makes the trim larger. nan without a pitch control surface, inf if the wing stalls because of the
    lift that the deflected surface takes away."""
    spec = vehicle.spec
    mass, cg, inertia = mass_properties(spec, payload)
    r_fw = _fw_frame(spec)
    ka = _surface_effectiveness(vehicle, cg, inertia, airspeed)[0]
    if ka[1] <= 0:
        return float("nan")
    travel = ka[1] * float(np.diag(r_fw @ inertia @ r_fw.T)[1])  # N m, nose up
    lift, use = _pitch_lift(spec, cg, airspeed), 0.0
    for _ in range(20):
        try:
            alpha = _level_aoa(vehicle, cg, mass * load - lift * use / G, airspeed)
        except SpecError:
            if use == 0.0:
                raise
            return math.inf
        v_spec = r_fw.T @ (airspeed * np.array([math.cos(alpha), 0.0, math.sin(alpha)]))
        force, moment = (r_fw @ x for x in aero.wings_loads(spec, cg, v_spec, np.zeros(3)))
        up = -float(force[2]) * math.cos(alpha) + float(force[0]) * math.sin(alpha)
        if use and lift * use < 0 and up + lift * use < 0.98 * mass * load * G:  # _level_aoa gives the angle of the most lift
            return math.inf
        use, last = -float(moment[1]) / travel, use
        if abs(use - last) < 1e-3 or abs(use) > 2.0:
            break
    return abs(use)


def turn_trim(vehicle: Vehicle, airspeed: float) -> list[float]:
    """pitch_trim in a 45 deg turn at minimum and maximum mass: the payload can move the CG, so each of them can be the larger one."""
    return [pitch_trim(vehicle, payload, airspeed, BANK_LOAD) for payload in (0.0, vehicle.spec.mass_max - vehicle.spec.mass_min)]


def max_roll_rate(vehicle: Vehicle, airspeed: float) -> list[float]:
    """deg/s, the steady roll rate of a full roll command at minimum and maximum mass. inf without roll surfaces (the tune gives the error)."""
    out = []
    for payload in (0.0, vehicle.spec.mass_max - vehicle.spec.mass_min):
        mass, cg, inertia = mass_properties(vehicle.spec, payload)
        ka = _surface_effectiveness(vehicle, cg, inertia, airspeed)[0][0]
        damping = _aero_damping(vehicle, cg, inertia, airspeed, 0.0)[0]
        out.append(math.degrees(ka / max(damping, 1e-6)) if ka > 0 else math.inf)
    return out


def _airspeed_bounds(vehicle: Vehicle) -> tuple[float, float, float]:
    spec = vehicle.spec
    cruise = spec.cruise
    v_stall = aero.stall_speed(spec, vehicle.max.mass)
    if spec.airspeed_min is not None and spec.surfaces and spec.airspeed_min < 0.9 * v_stall:  # 10 %: the model error of the largest lift
        raise SpecError(f"aero.airspeed_min_ms = {spec.airspeed_min:g} is below the stall speed at maximum mass ({v_stall:.1f} m/s). "
                        "Set a higher value. If the wing has more lift, give its airfoil or cl_max")
    v_min = spec.airspeed_min if spec.airspeed_min is not None else min(max(1.2 * v_stall, 0.5 * cruise), 0.85 * cruise)
    if spec.airspeed_min is None and spec.surfaces:
        # a large pitch trim at low airspeed (a nose-heavy flying wing) leaves no travel for control in a turn: fly faster
        while v_min < 0.85 * cruise and max(turn_trim(vehicle, v_min)) > TRIM_LIMIT:
            v_min = min(v_min + 0.5, 0.85 * cruise)
        if v_min < 0.9 * v_stall:
            raise SpecError(f"aero.cruise_ms = {cruise:g} is too near the stall speed at maximum mass ({v_stall:.1f} m/s): AIRSPEED_MIN would be below the stall. "
                            "Set a higher value, or give the wing more area. If the wing has more lift, give its airfoil or cl_max")
    if spec.airspeed_max is not None:
        v_max = spec.airspeed_max
    else:
        v_max = max(1.35 * cruise, cruise + 4.0)
        v_level = aero.max_level_speed(vehicle)
        if v_level is not None:
            v_max = max(cruise + 1.0, min(v_max, 0.95 * v_level))
    return float(min(v_min, 100.0)), float(cruise), float(min(v_max, 200.0))  # the AIRSPEED_MIN and AIRSPEED_MAX ranges


def _make_rp_plant(vehicle: Vehicle, ka_rp, damp_rp, stiff_rp, path_rp, tau_rp, ff_rp, v: float, v_cruise: float) -> tune.Plant:
    scaler = v_cruise / v
    notch = float(np.clip(vehicle.min.hover_hz, 10.0, 495.0)) if vehicle.spec.rotors else 0.0
    # ArduPlane scales P/I/D by scaler^2 and FF linearly by scaler; inside Plant (where ka already includes scaler^2),
    # effective FF per unit plant input is ff_rp / scaler.
    return tune.Plant(
        ka=ka_rp * FW_SCALE * scaler**2, tau_m=np.asarray(tau_rp, float), tau_z=np.zeros(2),
        delay=np.full(2, tune.NOMINAL_DELAY), sat=np.full(2, 0.35), gyro_hz=np.full(2, vehicle.gyro_filter_hz),
        notch_hz=np.full(2, notch), fltt_hz=np.array([5.0, 5.0]), acc_max=np.minimum(0.5 * ka_rp, ACC_MAX_RANGE[:2]),
        flex_hz=np.full(2, 50.0), flex_gain=np.zeros(2), yaw=np.array([False, False]),
        damping=damp_rp, stiffness=stiff_rp, path_rate=path_rp, ff=np.asarray(ff_rp, float) / scaler,
    )


def loop(prediction, payload: float, airspeed: float) -> tuple[np.ndarray, np.ndarray]:
    """Frequency (Hz) and model open loop [2, M] of roll and pitch in forward flight with the exported gains."""
    vehicle, values = prediction.vehicle, prediction.values
    mass, cg, inertia = mass_properties(vehicle.spec, payload)
    alpha = _level_aoa(vehicle, cg, mass, airspeed)
    ka, _, tau = _surface_effectiveness(vehicle, cg, inertia, airspeed)
    aero_terms = (_aero_damping(vehicle, cg, inertia, airspeed, alpha), _aero_stiffness(vehicle, cg, inertia, airspeed, alpha),
                  _path_rate(vehicle, cg, mass, airspeed, alpha))
    plant = _make_rp_plant(vehicle, ka[:2], *(x[:2] for x in aero_terms), tau[:2], [values["RLL_RATE_FF"], values["PTCH_RATE_FF"]],
                           airspeed, _airspeed_bounds(vehicle)[1])
    tuned = prediction.tuned
    params = np.asarray(tuned["fixed_wing"][0])[:2]
    f, z, *_ = tune._grid(vehicle.dt)
    response = tune.sim.plant_response(tune.sim.discretize(plant, vehicle.dt), z)
    return f, tune.sim.loop_gain(plant, params, response, z, dt=vehicle.dt, angle_delay_steps=0)


def _robust_variants(make_fn, items: list, dt: float) -> tune.Plant:
    """Each plant, with soft flex, with stiff flex, with extra delay, with a slow servo, and with high authority and extra delay
    (the six rotorcraft cases of tune.robust_cases)."""
    out = []
    for item in items:
        b = make_fn(*item)
        full = lambda x: np.full(len(b), x)
        late = full(tune.NOMINAL_DELAY + max(dt, tune.EXTRA_DELAY))
        # the bending modes stay below the Nyquist frequency of the loop: above it, a 50 Hz loop does not see them
        soft, stiff = min(50.0, 0.4 / dt), min(100.0, 0.45 / dt)
        out += [b, b.replace(flex_gain=full(tune.sim.FLEX_GAIN), flex_hz=full(soft)), b.replace(flex_gain=full(tune.sim.FLEX_GAIN), flex_hz=full(stiff)),
                b.replace(delay=late), b.replace(tau_m=b.tau_m * tune.SLOW_MOTOR), b.replace(ka=b.ka * tune.HIGH_GAIN, delay=late)]
    return tune.Plant.cat(out)


def _tune_yaw_damper(vehicle: Vehicle, conds: list, v_cruise: float, z: np.ndarray) -> tuple[float, float, float]:
    """Select YAW2SRV_DAMP up to 0.5 for ArduPlane's rate-only yaw damper (ang_p = 0) across the envelope."""
    if not conds[1][6][2]:
        return 0.0, 180.0, 60.0
    dt = vehicle.dt
    notch = float(np.clip(vehicle.min.hover_hz, 10.0, 495.0)) if vehicle.spec.rotors else 0.0

    def make_yaw(ka_y, damp_y, stiff_y, path_y, tau_y, v):
        scaler = v_cruise / v
        return tune.Plant(
            ka=np.array([ka_y * FW_SCALE * scaler**2]), tau_m=np.array([tau_y]), tau_z=np.array([0.0]),
            delay=np.array([tune.NOMINAL_DELAY]), sat=np.array([1.0]), gyro_hz=np.array([vehicle.gyro_filter_hz]),
            notch_hz=np.array([notch]), fltt_hz=np.array([5.0]), acc_max=np.array([ACC_MAX_RANGE[2]]),
            flex_hz=np.array([50.0]), flex_gain=np.array([0.0]), yaw=np.array([True]),
            damping=np.array([damp_y]), stiffness=np.array([stiff_y]), path_rate=np.array([path_y]),
        )

    yaw_nom = make_yaw(conds[1][2][2], conds[1][3][2], conds[1][4][2], conds[1][5][2], conds[1][7][2], v_cruise)
    yaw_all = _robust_variants(make_yaw, [(ka[2], damp[2], stiff[2], path[2], tau[2], v) for _, v, ka, damp, stiff, path, _, tau, _ in conds], dt)
    resp_y = tune.sim.plant_response(tune.sim.discretize(yaw_all, dt), z)
    for cand in (0.5, 0.35, 0.25, 0.15, 0.05):
        pm_y, gm_y, st_y = tune.worst_margins(yaw_nom, np.array([[cand, 0.0, 0.0, 5.0, 0.0, 0.0]]), resp_y, dt=dt, angle_delay_steps=0)
        if bool(st_y[0]) and float(pm_y[0]) >= tune.PM_LIMIT and float(gm_y[0]) >= tune.GM_LIMIT:
            return cand, float(pm_y[0]), float(gm_y[0])
    return 0.0, 180.0, 60.0


def _tune_fixed_wing(vehicle: Vehicle, iters: int, first_flight: bool, progress=None):
    """Tune ArduPlane RLL_RATE_*, PTCH_RATE_*, TCONST, and YAW2SRV_DAMP across flight envelope."""
    spec, dt = vehicle.spec, vehicle.dt
    v_min, v_cruise, v_max = _airspeed_bounds(vehicle)
    # Check the integer speeds that the firmware actually flies (AP_Int16 AIRSPEED_MIN / AIRSPEED_MAX).
    v_min = max(1, min(math.ceil(v_min - 1e-6), round(v_cruise) - 1))  # rounded up (the cruise cap can hold it lower: physics.warnings)
    v_max = max(round(v_cruise) + 1, round(v_max))
    conds = []
    for label, payload in (("min", 0.0), ("max", spec.mass_max - spec.mass_min)):
        mass, cg, inertia = mass_properties(spec, payload)
        for v in (v_min, v_cruise, v_max):
            alpha = _level_aoa(vehicle, cg, mass, v)
            ka, active, tau_axis = _surface_effectiveness(vehicle, cg, inertia, v)
            damp = _aero_damping(vehicle, cg, inertia, v, alpha)
            stiff = _aero_stiffness(vehicle, cg, inertia, v, alpha)
            path = _path_rate(vehicle, cg, mass, v, alpha)
            conds.append((label, v, ka, damp, stiff, path, active, tau_axis, alpha))
    if not (conds[0][6][0] and conds[0][6][1]):
        raise SpecError("fixed-wing tuning needs roll (aileron/elevon) and pitch (elevator/elevon/ruddervator) control surfaces")

    _, _, ka_c, damp_c, stiff_c, path_c, _, tau_c, alpha_c = conds[1]
    # a steady pitch rate holds an angle of attack of rate / path_rate, and the surface also holds its stiffness moment
    steady = damp_c[:2] + stiff_c[:2] / np.maximum(path_c[:2], 1e-3) * (path_c[:2] > 0)
    ff_rp = np.clip((steady / ka_c[:2]) / FW_SCALE, 0.0, 3.0)
    nom = _make_rp_plant(vehicle, ka_c[:2], damp_c[:2], stiff_c[:2], path_c[:2], tau_c[:2], ff_rp, v_cruise, v_cruise)
    all_robust = _robust_variants(
        lambda ka_rp, damp_rp, stiff_rp, path_rp, tau_rp, v: _make_rp_plant(vehicle, ka_rp, damp_rp, stiff_rp, path_rp, tau_rp, ff_rp, v, v_cruise),
        [(ka[:2], damp[:2], stiff[:2], path[:2], tau[:2], v) for _, v, ka, damp, stiff, path, _, tau, _ in conds],
        dt,
    )
    _, z, z_fft, *_ = tune._grid(dt)
    q = tune.Problem(
        nom, tune.sim.plant_response(tune.sim.discretize(all_robust, dt), z), None,
        tune.sim.plant_response(tune.sim.discretize(nom, dt), z_fft),
        *tune.fft_signals(tune.scenarios(nom, dt), dt), dt=dt, robust_ff=all_robust.ff, angle_delay_steps=0,
    )

    lo, hi = tune.bounds(nom.yaw)
    hi[:, :3] = np.minimum(hi[:, :3], FW_MAX)
    lo[:, 5], hi[:, 5] = FW_ANGLE_P
    hi[:, 3] = np.minimum(hi[:, 3], 0.45 / dt)  # keep FLTD below Nyquist (especially at 50 Hz)
    init = np.clip(tune.initial_guess(nom, dt), lo, hi)
    result = tune.tune(nom, init=init, iters=iters, q=q, progress=progress, bounds_override=(lo, hi))
    ff_scaled = ff_rp
    from .predict import FIRST_FLIGHT_FACTORS, FULL_FACTORS

    for factor in FIRST_FLIGHT_FACTORS if first_flight else FULL_FACTORS:
        params = np.clip(result.params * np.array([factor, factor**2, 1.0, 1.0, 1.0, factor]), lo, hi)
        ff_scaled = ff_rp * factor
        if factor < 1.0:
            nom_f = nom.replace(ff=nom.ff * factor)
            q_f = replace(q, plant=nom_f, robust_ff=q.robust_ff * factor)
            checked = tune.check(nom_f, params, q=q_f)
        else:
            checked = tune.check(nom, params, q=q)
        if checked.ok.all():
            break
    if not checked.ok.all():
        raise TuneError(f"{spec.name}: the margin limits are not met in forward flight. Check tau_s and the size of the control surfaces. Use a faster servo or a larger surface "
                        f"(roll, pitch, yaw: phase {checked.pm.round(1)} deg, gain {checked.gm.round(1)} dB)")

    yaw_damp, yaw_pm, yaw_gm = _tune_yaw_damper(vehicle, conds, v_cruise, z)
    ptch_trim = math.degrees(alpha_c)
    fw_params = {
        "RLL_RATE_P": float(params[0, 0]), "RLL_RATE_I": float(params[0, 1]), "RLL_RATE_D": float(params[0, 2]),
        "RLL_RATE_FF": float(ff_scaled[0]),
        "RLL_RATE_FLTT": 5.0, "RLL_RATE_FLTE": float(params[0, 4]), "RLL_RATE_FLTD": float(params[0, 3]),
        "RLL2SRV_TCONST": float(1.0 / params[0, 5]),
        "PTCH_RATE_P": float(params[1, 0]), "PTCH_RATE_I": float(params[1, 1]), "PTCH_RATE_D": float(params[1, 2]),
        "PTCH_RATE_FF": float(ff_scaled[1]),
        "PTCH_RATE_FLTT": 5.0, "PTCH_RATE_FLTE": float(params[1, 4]), "PTCH_RATE_FLTD": float(params[1, 3]),
        "PTCH2SRV_TCONST": float(1.0 / params[1, 5]),
        "YAW2SRV_DAMP": yaw_damp, "YAW2SRV_RLL": 1.0, "YAW2SRV_INT": 0.0,
        # AIRSPEED_MIN and AIRSPEED_MAX are integers in the firmware (AP_Int16); AIRSPEED_CRUISE is a float
        "AIRSPEED_MIN": max(1, min(math.ceil(v_min - 1e-6), round(v_cruise) - 1)), "AIRSPEED_CRUISE": round(v_cruise, 1),
        "AIRSPEED_MAX": max(round(v_cruise) + 1, round(v_max)),
        "SCALING_SPEED": round(v_cruise, 1), "PTCH_TRIM_DEG": round(float(np.clip(ptch_trim, -10.0, 10.0)), 2),
    }
    if any(s.kind in ("elevon", "ruddervator") for s in spec.surfaces):
        fw_params["MIXING_GAIN"] = MIXING_GAIN
    fw_checks = {"fixed-wing envelope": (np.array([float(checked.pm[0]), float(checked.pm[1]), yaw_pm]),
                                         np.array([float(checked.gm[0]), float(checked.gm[1]), yaw_gm]))}
    return {k: export._round(v) for k, v in fw_params.items()}, fw_checks, params, result, factor, init


def _vtol_setup(vehicle: Vehicle, fw_values: dict) -> dict:
    spec = vehicle.spec
    v_min, v_cruise = fw_values["AIRSPEED_MIN"], fw_values["AIRSPEED_CRUISE"]
    trans = transition.transition_params(vehicle, v_min, v_cruise, fw_values["PTCH_TRIM_DEG"])
    if spec.vtol and spec.vtol.assist_speed:
        if spec.vtol.assist_speed >= v_min:
            raise SpecError(f"vtol.assist_speed_ms ({spec.vtol.assist_speed:g}) must be < AIRSPEED_MIN ({v_min:g}); "
                            "lower it or set aero.airspeed_min_ms")
        trans["Q_ASSIST_SPEED"] = spec.vtol.assist_speed
    vtol_kind = spec.vtol.kind if spec.vtol else "quadplane"
    setup = {"Q_ENABLE": 1} | trans
    if vtol_kind == "tiltrotor":
        vt = spec.vtol
        setup |= {"Q_TILT_ENABLE": 1, "Q_TILT_MASK": vt.tilt_mask, "Q_TILT_TYPE": vt.tilt_type, "Q_TILT_MAX": vt.tilt_max_deg}
        if vt.tilt_type == 2:
            yaw_ang = float(np.clip(vt.tilt_yaw_angle_deg if vt.tilt_yaw_angle_deg is not None else 30.0, 0.0, 30.0))
            setup["Q_TILT_YAW_ANGLE"] = export._round(yaw_ang)
        elif vt.tilt_type == 3:  # bicopter: the hover tilt range of the [tilt] servos
            setup["Q_TILT_YAW_ANGLE"] = export.bicopter_tilt_servo(spec)[0]
    elif vtol_kind == "tailsitter":
        view_deg = float(np.degrees(spec.incidence))
        ang = round(min(45.0, max(10.0, 0.7 * view_deg)))
        setup |= {"Q_TAILSIT_ENABLE": 1, "Q_TAILSIT_MOTMX": 0 if spec.frame_class == 10 else sum(1 << ch for ch in motor_channels(spec.frame_class, len(spec.rotors))),
                  "Q_TRIM_PITCH": export._round(view_deg - 90.0), "Q_TAILSIT_ANGLE": ang, "Q_TAILSIT_ANG_VT": ang, "Q_OPTIONS": 1 << 14}
        if spec.frame_class == 10 and spec.tilt is not None:
            setup["Q_TAILSIT_VHGAIN"] = 1.0  # the default 0.5 gives half of the tilt that physics._bicopter_case has
    else:
        setup |= {"Q_TAILSIT_ENABLE": 0, "Q_TILT_ENABLE": 0}
    setup["SCHED_LOOP_RATE"] = int(round(spec.controller.loop_hz))  # fast_rate is ArduCopter only (spec.py)
    return setup


def _report_rows(fw_params, fw_values: dict) -> tuple:
    """Roll and pitch rows, yaw damper, and rate FF of roll and pitch."""
    return fw_params, fw_values["YAW2SRV_DAMP"], (fw_values["RLL_RATE_FF"], fw_values["PTCH_RATE_FF"])


def _predict_pure_plane(vehicle: Vehicle, fw_values: dict, fw_checks: dict, fw_params, fw_result, factor: float, fw_start, first_flight: bool):
    from . import predict as pred_mod
    spec = vehicle.spec
    values = {"INS_GYRO_FILTER": int(vehicle.gyro_filter_hz), "SCHED_LOOP_RATE": int(round(spec.controller.loop_hz))} | fw_values
    tuned_arr = np.vstack([fw_params, np.array([[fw_values["YAW2SRV_DAMP"], 0.0, 0.0, 5.0, 5.0, 3.0]])])
    tuned = {"min": tuned_arr, "max": tuned_arr, "fixed_wing": _report_rows(fw_params, fw_values)}
    report = export.report(vehicle, tuned, fw_checks, False, fw_start, fw_result, factor=factor, first_flight=first_flight)
    return pred_mod.Prediction(vehicle, tuned, fw_checks, False, values, {}, {}, "", report, factor=factor)


def predict(vehicle: Vehicle, model: dict | None = None, iters: int = 300, first_flight: bool = False, progress=None):
    """Tune fixed-wing plane or combined QuadPlane / Tiltrotor / surface Tailsitter."""
    from . import predict as pred_mod
    spec = vehicle.spec
    half = (lambda k: lambda f: progress(0.5 * (k + f))) if progress and spec.rotors else (lambda k: progress)  # one bar for both tunes
    fw_values, fw_checks, fw_params, fw_result, factor, fw_start = _tune_fixed_wing(vehicle, iters, first_flight, half(0))
    if not spec.rotors:
        return _predict_pure_plane(vehicle, fw_values, fw_checks, fw_params, fw_result, factor, fw_start, first_flight)

    plant = surrogate.plants_of([vehicle])
    pair = surrogate.pairs(1)
    q, mid_plant = tune.problem(plant, pair, dt=vehicle.dt), tune.axis_plants(vehicle, vehicle.at_payload(0.5))
    mid_q = tune.problem(mid_plant, dt=vehicle.dt)
    start, maiden = tune.initial_guess(plant, vehicle.dt), False
    if spec.frame_class not in (7, 8, 9, 10) and not tune._yaw_d(plant).any():  # the surrogate has no yaw D
        try:
            start, outside = surrogate.predict(model or surrogate.load(), surrogate.invariants_of([vehicle]), plant)
            maiden = bool(outside.any())
        except FileNotFoundError:
            pass
    vtol_res = tune.tune(plant, init=start, iters=iters, pair=pair, q=q, progress=half(1))
    if not vtol_res.ok.all():
        fb = tune.tune(plant, iters=iters, pair=pair, q=q)
        if fb.ok.sum() > vtol_res.ok.sum() or (fb.ok.all() and fb.cost.sum() < vtol_res.cost.sum()):
            vtol_res = fb
    lo_b, _ = tune.bounds(plant.yaw, tune._yaw_d(plant))
    for v_factor in pred_mod.FIRST_FLIGHT_FACTORS if (maiden or first_flight) else pred_mod.FULL_FACTORS:
        v_params = np.maximum(vtol_res.params * np.array([v_factor, v_factor**2, 1.0, 1.0, 1.0, v_factor]), lo_b)
        vtol_checks, failed = pred_mod._checks(vehicle, plant, v_params, pair, q=q, mid_plant=mid_plant, mid_q=mid_q)
        if not failed:
            break
    if failed:
        raise TuneError(f"{spec.name}: the margin limits are not met in hover for {', '.join(failed)}. {pred_mod.SLOW}, or a smaller payload")

    low, high = export.scheduled(vehicle, vehicle.min, v_params[:3]), export.scheduled(vehicle, vehicle.max, v_params[3:])
    values = export.fixed(vehicle) | low | slew.smax(vehicle, v_params[:3], v_params[3:]) | fw_values | _vtol_setup(vehicle, fw_values)
    checks = vtol_checks | fw_checks
    script = lua.render(vehicle, low, high, pred_mod.GENTLE, plane=True)
    tuned = {"min": v_params[:3], "max": v_params[3:], "fixed_wing": _report_rows(fw_params, fw_values)}
    report = export.report(vehicle, tuned, checks, maiden, start, vtol_res, factor=min(factor, v_factor), first_flight=first_flight)
    return pred_mod.Prediction(vehicle, tuned, checks, maiden, values, low, high, script, report, factor=min(factor, v_factor))
