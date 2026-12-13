"""Fixed-wing aircraft and VTOL (QuadPlane, Tiltrotor, surface Tailsitter) tuning for ArduPlane 4.7."""

import math

import numpy as np

from . import aero, export, lua, surrogate, transition, tune
from .physics import ACC_MAX_RANGE, G, RHO, Vehicle, mass_properties
from .spec import SpecError, TuneError

# ArduPlane AP_FW_Controller scales AC_PID by (degrees(1) / 45) * (SCALING_SPEED / V)^2.
FW_SCALE = math.degrees(1.0) / 45.0  # 4 / pi


def _surface_effectiveness(vehicle: Vehicle, cg: np.ndarray, inertia: np.ndarray, airspeed: float) -> tuple[np.ndarray, np.ndarray]:
    """Roll, pitch, yaw control authority (rad/s^2 per unit command in [-1, 1]) and actuated axis mask [3]."""
    spec = vehicle.spec
    j = np.diag(inertia)
    ka, active = np.zeros(3), np.zeros(3, dtype=bool)
    y_frac = (np.arange(aero.STRIPS) + 0.5) / aero.STRIPS - 0.5
    abs_frac = np.abs(y_frac) * 2.0

    for s in spec.surfaces:
        w = spec.wings[s.wing]
        _, span_dir, normal = aero.wing_frame(w)
        aspect = w.span**2 / w.area
        cl_alpha = 2 * math.pi * aspect / (2 + math.sqrt(4 + aspect**2))
        theta_f = math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * s.chord_fraction)))
        tau_f = 1.0 - (theta_f - math.sin(theta_f)) / math.pi
        q_strip = 0.5 * RHO * airspeed**2 * (w.area / aero.STRIPS)
        strip_pos = w.position + np.outer(y_frac * w.span, span_dir)
        dmoment = np.cross(strip_pos - cg, q_strip * (cl_alpha * tau_f * s.max_deflection) * normal[None, :])

        span_coord = (y_frac + 0.5) if s.kind == "rudder" else abs_frac
        mask = (span_coord >= s.span_fraction[0]) & (span_coord <= s.span_fraction[1])
        if s.kind in ("aileron", "elevon"):
            roll_m = float(np.sum(np.abs(dmoment[mask, 0])))
            if roll_m > 0:
                ka[0] += roll_m / j[0]
                active[0] = True
        if s.kind in ("elevator", "elevon", "ruddervator"):
            pitch_m = abs(float(np.sum(dmoment[mask, 1])))
            if pitch_m > 0:
                ka[1] += pitch_m / j[1]
                active[1] = True
        if s.kind in ("rudder", "ruddervator"):
            yaw_m = abs(float(np.sum(dmoment[mask, 2])))
            if yaw_m > 0:
                ka[2] += yaw_m / j[2]
                active[2] = True
    return ka, active


def _level_aoa(vehicle: Vehicle, cg: np.ndarray, mass: float, airspeed: float) -> float:
    """Body pitch angle (rad) where wing lift balances weight in level flight."""
    spec = vehicle.spec

    def lift_z(theta):
        v = airspeed * np.array([math.cos(theta), 0.0, math.sin(theta)])
        return -float(sum(aero.wing_loads(w, cg, v, np.zeros(3), spec.cd0)[0][2] for w in spec.wings))

    lo, hi = math.radians(-15.0), math.radians(20.0)
    if lift_z(hi) < mass * G * 0.5:
        raise SpecError(f"wings cannot generate enough lift at {airspeed:.1f} m/s for {mass:.2f} kg; increase airspeed_min_ms or wing area")
    for _ in range(36):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if lift_z(mid) < mass * G else (lo, mid)
    return 0.5 * (lo + hi)


def _aero_damping(vehicle: Vehicle, cg: np.ndarray, inertia: np.ndarray, airspeed: float, theta: float) -> np.ndarray:
    """Natural aerodynamic rate damping [3] (1/s) about roll, pitch, yaw."""
    spec, j = vehicle.spec, np.diag(inertia)
    v = airspeed * np.array([math.cos(theta), 0.0, math.sin(theta)])
    eps = 0.05
    damp = np.zeros(3)
    for ax in range(3):
        w_vec = np.zeros(3)
        w_vec[ax] = eps
        dm = sum(aero.wing_loads(w, cg, v, w_vec, spec.cd0)[1][ax] - aero.wing_loads(w, cg, v, -w_vec, spec.cd0)[1][ax] for w in spec.wings)
        damp[ax] = max(-float(dm) / (2 * eps * j[ax]), 0.0)
    return damp


def _airspeed_bounds(vehicle: Vehicle) -> tuple[float, float, float]:
    spec = vehicle.spec
    cruise = spec.cruise
    total_area = sum(w.area for w in spec.wings if abs(math.cos(w.dihedral)) > 0.3) or spec.wings[0].area
    v_stall = math.sqrt(2 * vehicle.max.mass * G / (RHO * total_area * 1.2))
    v_min = spec.airspeed_min if spec.airspeed_min is not None else min(max(1.2 * v_stall, 0.5 * cruise), 0.85 * cruise)
    v_max = spec.airspeed_max if spec.airspeed_max is not None else max(1.35 * cruise, cruise + 4.0)
    return float(v_min), float(cruise), float(v_max)


def _make_rp_plant(vehicle: Vehicle, ka_rp, damp_rp, v: float, v_cruise: float) -> tune.Plant:
    tau_servo = float(np.mean([s.tau_servo for s in vehicle.spec.surfaces]))
    scaler = v_cruise / v
    return tune.Plant(
        ka=ka_rp * FW_SCALE * scaler**2, tau_m=np.full(2, tau_servo), tau_z=np.zeros(2),
        delay=np.full(2, tune.NOMINAL_DELAY), sat=np.ones(2), gyro_hz=np.full(2, vehicle.gyro_filter_hz),
        notch_hz=np.full(2, 100.0), fltt_hz=np.array([10.0, 10.0]), acc_max=np.minimum(0.5 * ka_rp, ACC_MAX_RANGE[:2]),
        flex_hz=np.full(2, 50.0), flex_gain=np.zeros(2), yaw=np.array([False, False]), damping=damp_rp,
    )


def _robust_variants(make_fn, items: list) -> tune.Plant:
    return tune.Plant.cat([
        var for item in items for var in (
            make_fn(*item),
            make_fn(*item).replace(flex_gain=np.full(len(make_fn(*item)), tune.sim.FLEX_GAIN)),
            make_fn(*item).replace(flex_gain=np.full(len(make_fn(*item)), tune.sim.FLEX_GAIN), flex_hz=np.full(len(make_fn(*item)), 100.0)),
            make_fn(*item).replace(delay=np.full(len(make_fn(*item)), tune.NOMINAL_DELAY + tune.EXTRA_DELAY)),
        )
    ])


def _tune_yaw_damper(vehicle: Vehicle, conds: list, v_cruise: float, z: np.ndarray) -> tuple[float, float, float]:
    """Select YAW2SRV_DAMP up to 0.5 that preserves >= 45 deg PM and >= 6 dB GM across the envelope."""
    if not conds[1][4][2]:
        return 0.0, 180.0, 60.0
    tau_servo = float(np.mean([s.tau_servo for s in vehicle.spec.surfaces]))
    dt = vehicle.dt

    def make_yaw(ka_y, damp_y, v):
        scaler = v_cruise / v
        return tune.Plant(
            ka=np.array([ka_y * FW_SCALE * scaler**2]), tau_m=np.array([tau_servo]), tau_z=np.array([0.0]),
            delay=np.array([tune.NOMINAL_DELAY]), sat=np.array([1.0]), gyro_hz=np.array([vehicle.gyro_filter_hz]),
            notch_hz=np.array([100.0]), fltt_hz=np.array([10.0]), acc_max=np.array([ACC_MAX_RANGE[2]]),
            flex_hz=np.array([50.0]), flex_gain=np.array([0.0]), yaw=np.array([True]), damping=np.array([damp_y]),
        )

    yaw_nom = make_yaw(conds[1][2][2], conds[1][3][2], v_cruise)
    yaw_all = _robust_variants(make_yaw, [(ka[2], damp[2], v) for _, v, ka, damp, _ in conds])
    resp_y = tune.sim.plant_response(tune.sim.discretize(yaw_all, dt), z)
    for cand in (0.5, 0.35, 0.25, 0.15, 0.05):
        pm_y, gm_y, st_y = tune.worst_margins(yaw_nom, np.array([[cand, 0.0, 0.0, 5.0, 0.0, 3.0]]), resp_y, dt=dt)
        if bool(st_y[0]) and float(pm_y[0]) >= tune.PM_LIMIT and float(gm_y[0]) >= tune.GM_LIMIT:
            return cand, float(pm_y[0]), float(gm_y[0])
    return 0.0, 180.0, 60.0


def _tune_fixed_wing(vehicle: Vehicle, iters: int, first_flight: bool, progress=None):
    """Tune ArduPlane RLL_RATE_*, PTCH_RATE_*, TCONST, and YAW2SRV_DAMP across flight envelope."""
    spec, dt = vehicle.spec, vehicle.dt
    v_min, v_cruise, v_max = _airspeed_bounds(vehicle)
    conds = []
    for label, payload in (("min", 0.0), ("max", spec.mass_max - spec.mass_min)):
        mass, cg, inertia = mass_properties(spec, payload)
        for v in (v_min, v_cruise, v_max):
            theta = _level_aoa(vehicle, cg, mass, v)
            conds.append((label, v, _surface_effectiveness(vehicle, cg, inertia, v)[0], _aero_damping(vehicle, cg, inertia, v, theta), _surface_effectiveness(vehicle, cg, inertia, v)[1]))
    if not (conds[0][4][0] and conds[0][4][1]):
        raise SpecError("fixed-wing tuning needs roll (aileron/elevon) and pitch (elevator/elevon/ruddervator) control surfaces")

    nom = _make_rp_plant(vehicle, conds[1][2][:2], conds[1][3][:2], v_cruise, v_cruise)
    all_robust = _robust_variants(lambda ka_rp, damp_rp, v: _make_rp_plant(vehicle, ka_rp, damp_rp, v, v_cruise), [(ka[:2], damp[:2], v) for _, v, ka, damp, _ in conds])
    _, z, z_fft, *_ = tune._grid(dt)
    q = tune.Problem(nom, tune.sim.plant_response(tune.sim.discretize(all_robust, dt), z), None,
                     tune.sim.plant_response(tune.sim.discretize(nom, dt), z_fft), *tune.fft_signals(tune.scenarios(nom, dt), dt), dt=dt)

    result = tune.tune(nom, init=tune.initial_guess(nom, dt), iters=iters, q=q, progress=progress)
    lo, hi = tune.bounds(nom.yaw)
    lo[:, 5], hi[:, 5] = 0.5, 10.0
    for factor in (0.70, 0.85, 1.0) if first_flight else (1.0,):
        params = np.clip(result.params * np.array([factor, factor**2, 1.0, 1.0, 1.0, factor]), lo, hi)
        checked = tune.check(nom, params, q=q)
        if checked.ok.all():
            break
    if not checked.ok.all():
        raise TuneError(f"{spec.name}: fixed-wing margin limits not met (PM {checked.pm.round(1)}, GM {checked.gm.round(1)})")

    _, _, ka_c, damp_c, _ = conds[1]
    yaw_damp, yaw_pm, yaw_gm = _tune_yaw_damper(vehicle, conds, v_cruise, z)
    theta_cruise_deg = math.degrees(_level_aoa(vehicle, vehicle.max.cg, vehicle.max.mass, v_cruise))
    is_tailsit = spec.vtol is not None and spec.vtol.kind == "tailsitter"
    ptch_trim = theta_cruise_deg + math.degrees(spec.incidence) if is_tailsit else theta_cruise_deg
    fw_params = {
        "RLL_RATE_P": float(params[0, 0]), "RLL_RATE_I": float(params[0, 1]), "RLL_RATE_D": float(params[0, 2]),
        "RLL_RATE_FF": float(np.clip((damp_c[0] / ka_c[0]) / FW_SCALE, 0.0, 3.0)),
        "RLL_RATE_FLTT": 10.0, "RLL_RATE_FLTE": float(params[0, 4]), "RLL_RATE_FLTD": float(params[0, 3]),
        "RLL2SRV_TCONST": float(np.clip(1.0 / params[0, 5], 0.1, 2.0)),
        "PTCH_RATE_P": float(params[1, 0]), "PTCH_RATE_I": float(params[1, 1]), "PTCH_RATE_D": float(params[1, 2]),
        "PTCH_RATE_FF": float(np.clip((damp_c[1] / ka_c[1]) / FW_SCALE, 0.0, 3.0)),
        "PTCH_RATE_FLTT": 10.0, "PTCH_RATE_FLTE": float(params[1, 4]), "PTCH_RATE_FLTD": float(params[1, 3]),
        "PTCH2SRV_TCONST": float(np.clip(1.0 / params[1, 5], 0.1, 2.0)),
        "YAW2SRV_DAMP": yaw_damp, "YAW2SRV_RLL": 1.0, "YAW2SRV_INT": 0.0,
        "AIRSPEED_MIN": round(v_min, 1), "AIRSPEED_CRUISE": round(v_cruise, 1), "AIRSPEED_MAX": round(v_max, 1),
        "SCALING_SPEED": round(v_cruise, 1), "PTCH_TRIM_DEG": round(float(np.clip(ptch_trim, -10.0, 10.0)), 2),
    }
    fw_checks = {"fixed-wing envelope": (np.array([float(checked.pm[0]), float(checked.pm[1]), yaw_pm]),
                                         np.array([float(checked.gm[0]), float(checked.gm[1]), yaw_gm]))}
    return {k: export._round(v) for k, v in fw_params.items()}, fw_checks, params, result, factor


def _vtol_setup(vehicle: Vehicle, fw_values: dict) -> dict:
    spec = vehicle.spec
    v_min, v_cruise = fw_values["AIRSPEED_MIN"], fw_values["AIRSPEED_CRUISE"]
    trans = transition.transition_params(vehicle, v_min, v_cruise, fw_values["PTCH_TRIM_DEG"])
    if spec.vtol and spec.vtol.assist_speed:
        trans["Q_ASSIST_SPEED"] = spec.vtol.assist_speed
    vtol_kind = spec.vtol.kind if spec.vtol else "quadplane"
    setup = {"Q_ENABLE": 1} | trans
    if vtol_kind == "tiltrotor":
        vt = spec.vtol
        setup |= {"Q_TILT_ENABLE": 1, "Q_TILT_MASK": vt.tilt_mask, "Q_TILT_TYPE": vt.tilt_type, "Q_TILT_MAX": vt.tilt_max_deg}
    elif vtol_kind == "tailsitter":
        view_deg = float(np.degrees(spec.incidence))
        ang = round(min(45.0, max(10.0, 0.7 * view_deg)))
        setup |= {"Q_TAILSIT_ENABLE": 1, "Q_TAILSIT_MOTMX": (1 << len(spec.rotors)) - 1,
                  "Q_TRIM_PITCH": export._round(view_deg - 90.0), "Q_TAILSIT_ANGLE": ang, "Q_TAILSIT_ANG_VT": ang, "Q_OPTIONS": 1 << 14}
    else:
        setup |= {"Q_TAILSIT_ENABLE": 0, "Q_TILT_ENABLE": 0}
    if not spec.controller.fast_rate:
        setup["SCHED_LOOP_RATE"] = int(round(spec.controller.loop_hz))
    return setup


def _predict_pure_plane(vehicle: Vehicle, fw_values: dict, fw_checks: dict, fw_params, fw_result, factor: float):
    from . import predict as pred_mod
    spec = vehicle.spec
    values = {"INS_GYRO_FILTER": int(vehicle.gyro_filter_hz), "SCR_ENABLE": 1, "SCR_HEAP_SIZE": 204800} | fw_values
    if spec.controller.fast_rate:
        div = max(1, min(10, round(spec.controller.gyro_rate_hz / spec.controller.loop_hz)))
        values |= {"FSTRATE_ENABLE": 1, "FSTRATE_DIV": div}
    else:
        values["SCHED_LOOP_RATE"] = int(round(spec.controller.loop_hz))
    tuned_arr = np.vstack([fw_params, np.array([[fw_values["YAW2SRV_DAMP"], 0.0, 0.0, 5.0, 5.0, 3.0]])])
    tuned = {"min": tuned_arr, "max": tuned_arr}
    script = f"-- Generated for {spec.name} (fixed-wing ArduPlane 4.7).\ngcs:send_text(6, \"ArduMorph fixed-wing tune loaded\")\n"
    report = export.report(vehicle, tuned, fw_checks, False, fw_params, fw_result, factor=factor)
    return pred_mod.Prediction(vehicle, tuned, fw_checks, False, values, {}, {}, script, report, factor=factor)


def predict(vehicle: Vehicle, model: dict | None = None, iters: int = 300, first_flight: bool = False, progress=None):
    """Tune fixed-wing plane or combined QuadPlane / Tiltrotor / surface Tailsitter."""
    from . import predict as pred_mod
    spec = vehicle.spec
    fw_values, fw_checks, fw_params, fw_result, factor = _tune_fixed_wing(vehicle, iters, first_flight, progress)
    if not spec.rotors:
        return _predict_pure_plane(vehicle, fw_values, fw_checks, fw_params, fw_result, factor)

    plant = surrogate.plants_of([vehicle])
    pair = surrogate.pairs(1)
    q, mid_plant = tune.problem(plant, pair, dt=vehicle.dt), tune.axis_plants(vehicle, vehicle.at_payload(0.5))
    mid_q = tune.problem(mid_plant, dt=vehicle.dt)
    start, maiden = tune.initial_guess(plant, vehicle.dt), False
    if spec.frame_class not in (7, 8, 9, 10):
        try:
            start, outside = surrogate.predict(model or surrogate.load(), surrogate.invariants_of([vehicle]), plant)
            maiden = bool(outside.any())
        except FileNotFoundError:
            pass
    vtol_res = tune.tune(plant, init=start, iters=iters, pair=pair, q=q, progress=progress)
    if not vtol_res.ok.all():
        fb = tune.tune(plant, iters=iters, pair=pair, q=q)
        if fb.ok.sum() > vtol_res.ok.sum() or (fb.ok.all() and fb.cost.sum() < vtol_res.cost.sum()):
            vtol_res = fb
    lo_b, _ = tune.bounds(plant.yaw, tune._yaw_d(plant))
    for v_factor in pred_mod.FIRST_FLIGHT_FACTORS if (maiden or first_flight) else (1.0,):
        v_params = np.maximum(vtol_res.params * np.array([v_factor, v_factor**2, 1.0, 1.0, 1.0, v_factor]), lo_b)
        vtol_checks, failed = pred_mod._checks(vehicle, plant, v_params, pair, q=q, mid_plant=mid_plant, mid_q=mid_q)
        if not failed:
            break
    if failed:
        raise TuneError(f"{spec.name}: VTOL margin limits not met for {', '.join(failed)}")

    low, high = export.scheduled(vehicle, vehicle.min, v_params[:3]), export.scheduled(vehicle, vehicle.max, v_params[3:])
    values = export.fixed(vehicle) | low | fw_values | _vtol_setup(vehicle, fw_values)
    checks = vtol_checks | fw_checks
    script = lua.render(vehicle, low, high, pred_mod.GENTLE, plane=True)
    tuned = {"min": v_params[:3], "max": v_params[3:]}
    report = export.report(vehicle, tuned, checks, maiden, start, vtol_res, factor=min(factor, v_factor))
    return pred_mod.Prediction(vehicle, tuned, checks, maiden, values, low, high, script, report, factor=min(factor, v_factor))
