"""Correct the specification with the log of one hover flight.

The pilot hovers without payload and moves the roll, pitch and yaw sticks quickly from side to side.
The log gives the hover throttle and the response of the body rate to the mixer command on each axis.
These become the calibration fields of the specification: prop.thrust_max_n, prop.torque_scale, motor.tau_s and mass.inertia_kgm2.
The gyro noise of the same log gives mass.bending_hz, when it shows the bending mode of the frame (noise.py).
"""

import copy
import math
from dataclasses import dataclass

import numpy as np

from . import logs, noise, sim, tune
from .physics import G, Vehicle, _thrust_vec, analyze, at_site, density_correction, effectiveness, free_rotor_tau
from .spec import Spec, parse_spec

BAND = (0.5, 8.0)  # Hz: the stick movement is in this band
FALLBACK_MIN_HZ = 1.0  # Hz: lower floor when falling back to RATE.RDes/PDes (avoids ALT_HOLD angle-loop gust feedback)
POINTS = 40
CYCLES = 12  # analysis window of a frequency
COHERENCE = 0.6
MIN_POINTS = 8  # frequencies with sufficient coherence on an axis
MIN_RATE_HZ = 90.0  # log rate
TAU_SCALES = np.geomspace(0.4, 2.5, 90)
INERTIA_SCALES = np.geomspace(0.4, 2.5, 181)
BATTERY_MIN_SAMPLES = 100  # BAT rows (10 s at 10 Hz) in the hover window
BATTERY_MIN_SWING = 0.1  # standard deviation of the current over its mean, and at least 0.5 A: a steady hover does not show the resistance
BATTERY_OHM = (0.5e-3, 0.5)  # plausible resistance of a whole pack
LIMIT = (0.5, 2.0)  # a measured value over the model value outside this range is an error in the specification or the log


class LogError(ValueError):
    pass


@dataclass
class Measured:
    hover: float  # throttle
    ka: np.ndarray  # measured authority over the model authority: roll, pitch, yaw
    tau: float  # measured thrust time constant over the model value
    warnings: tuple[str, ...] = ()
    battery_ohm: float | None = None  # internal resistance of the pack from BAT.Volt against BAT.Curr; None when the log does not show it
    bending_hz: float | None = None  # bending mode of the frame; None when the log does not show it


_PROP_OVERRIDE_KEYS = frozenset({
    "kv", "resistance_ohm", "no_load_current_a", "motor_mass_kg", "mass_kg",
    "stator_diameter_mm", "stator_height_mm", "diameter_in", "pitch_in",
    "blades", "prop_mass_kg", "thrust_max_n",
})


def _flight(log, use_att: bool = True, loop_hz: float = 400.0) -> tuple:
    """RATE messages in flight, hover throttle, and optional ATT desired roll/pitch angles."""
    messages = logs.read(log, ("RATE", "ATT", "BARO", "ARM"))
    if "RATE" not in messages:
        raise LogError("the log has no RATE messages. Use the .bin file from the SD card of the flight controller")
    rate = messages["RATE"]
    throttle, t = rate["AOut"], rate["t"]
    if not (throttle > 0.05).any():
        raise LogError("the log has no flight")
    # a log with more than one flight (a short hop, a landing, then the hover): use the longest run with the motors on
    on = np.concatenate([[False], throttle > 0.05, [False]])
    starts, ends = np.flatnonzero(on[1:] & ~on[:-1]), np.flatnonzero(~on[1:] & on[:-1])
    join = t[starts[1:]] - t[ends[:-1] - 1] < 2.0  # a short dip in flight (a fast descent) is not a landing
    starts, ends = starts[np.r_[True, ~join]], ends[np.r_[~join, True]]
    longest = int(np.argmax(t[ends - 1] - t[starts]))
    run = slice(int(starts[longest]), int(ends[longest]))
    rate = {name: x[run] for name, x in rate.items()}
    throttle, t = rate["AOut"], rate["t"]
    height = logs.height(messages)
    if height is not None:  # in ground contact the hover throttle and the response are not those of flight
        flies = np.interp(t, *height) > logs.AIRBORNE
        if flies.sum() * np.median(np.diff(t)) < 15:
            highest = float(np.interp(t, *height).max())
            raise LogError(f"{logs.ON_GROUND} for 15 seconds or more: the barometer shows {highest:.1f} m at most. Hover at 5 m or higher")
    # the 80th percentile is above a long armed idle. Full throttle is never the hover: a climb at full throttle (the SITL
    # helicopter climbs on full collective) must not move the estimate
    steady = throttle[(throttle > 0.05) & (throttle < 0.95)]
    hover_est = float(np.percentile(steady if len(steady) else throttle[throttle > 0.05], 80))
    airborne = np.flatnonzero(throttle > 0.6 * hover_est)
    keep = (t > t[airborne[0]] + 4) & (t < t[airborne[-1]] - 1)  # not the takeoff and the landing
    if keep.sum() < 2 or np.ptp(t[keep]) < 15:
        raise LogError("the flight is too short: hover for 30 seconds or more, and move the sticks")
    flight = {name: x[keep] for name, x in rate.items()}
    hertz = 1 / np.median(np.diff(flight["t"]))
    if hertz < min(MIN_RATE_HZ, 0.9 * loop_hz):  # a slow controller loop logs slowly
        raise LogError(f"the log has only {hertz:.0f} samples each second. Load the ArduMorph parameter file (LOG_BITMASK) and fly again")
    level = flight["AOut"] > 0.6 * hover_est
    if not level.any():
        raise LogError("the flight is too short: hover for 30 seconds or more, and move the sticks")
    att_des = None
    if use_att and "ATT" in messages:
        att = messages["ATT"]
        # Guard against tailsitters where ATT is in the fixed-wing frame (45-90 deg pitch in hover) while RATE is in hover frame.
        pitch_med = abs(float(np.median(np.interp(flight["t"], att["t"], att["Pitch"]))))
        if pitch_med < 15.0:
            tilt = np.interp(flight["t"], att["t"], np.hypot(att["Roll"], att["Pitch"]))
            level = level & (tilt <= max(5.0, np.percentile(tilt[level], 20)))
            att_dt = float(np.median(np.diff(att["t"]))) if len(att["t"]) >= 2 else 0.0
            if att_dt > 0.0 and (1.0 / att_dt) >= 25.0 and "DesRoll" in att and "DesPitch" in att:
                att_des = {k: np.interp(flight["t"], att["t"], att[k]) for k in ("DesRoll", "DesPitch")}
    return flight, float(np.median(flight["AOut"][level])), att_des


def _battery_resistance(log, start: float, end: float) -> float | None:
    """Ohm, the slope of -BAT.Volt over BAT.Curr in the hover window, or None when the data does not identify it. A quadratic time
    trend is removed from both first (the pack drains: the open-circuit voltage falls slowly), then the slope is fitted to the
    rest. BAT.Res of the firmware is not used: it is a filtered guess that depends on the current steps and has a cap from the
    first samples. Only the first battery instance."""
    bat = logs.read(log, ("BAT",)).get("BAT")
    if bat is None or not {"Inst", "Volt", "Curr"} <= bat.keys():
        return None
    take = (bat["Inst"] == bat["Inst"].min()) & (bat["t"] >= start) & (bat["t"] <= end)
    take &= np.isfinite(bat["Volt"]) & np.isfinite(bat["Curr"])  # Curr is NaN without a current sensor
    t, volt, amp = bat["t"][take], bat["Volt"][take].astype(float), bat["Curr"][take].astype(float)
    if len(t) < BATTERY_MIN_SAMPLES or np.ptp(t) <= 0:
        return None
    x = (t - t.mean()) / np.ptp(t)
    trend = np.column_stack([np.ones_like(x), x, x**2])
    detrend = lambda y: y - trend @ np.linalg.lstsq(trend, y, rcond=None)[0]
    di, dv = detrend(amp), detrend(volt)
    power = float(di @ di)
    if amp.mean() <= 0 or math.sqrt(power / len(t)) < max(BATTERY_MIN_SWING * amp.mean(), 0.5):
        return None
    resistance = -float(di @ dv) / power
    miss = dv + resistance * di
    error = math.sqrt(float(miss @ miss) / (len(t) - 4) / power)  # standard error of the slope
    if not BATTERY_OHM[0] < resistance < BATTERY_OHM[1] or error > 0.25 * resistance or resistance * amp.mean() > 0.3 * volt.mean():
        return None
    return resistance


def _logged_plant(vehicle: Vehicle, logged: dict, hover: float, rate_dt: float) -> tuple[sim.Plant, float, tuple[str, ...]]:
    """Build the hover plant using logged PARM loop rate/filter/notch values when present, plus mismatch warnings."""
    plant = tune.axis_plants(vehicle, vehicle.min)
    plant_dt = vehicle.dt
    warn: list[str] = []
    if logged.get("FSTRATE_ENABLE", 0.0) >= 1.0:
        # FSTRATE runs the inner rate PID faster than SCHED_LOOP_RATE (400 Hz): never overwrite plant_dt with SCHED_LOOP_RATE.
        log_hz = 1.0 / rate_dt
        spec_hz = vehicle.spec.controller.loop_hz
        if log_hz > 450.0:
            plant_dt = rate_dt
            if abs(log_hz - spec_hz) > max(20.0, 0.1 * spec_hz):
                warn.append(f"Log RATE ran at {log_hz:.0f} Hz under FSTRATE_ENABLE (spec assumes {spec_hz:.0f} Hz); using logged rate for identification.")
        elif not vehicle.spec.controller.fast_rate:
            warn.append("Log flew with FSTRATE_ENABLE >= 1 while spec has controller.fast_rate = false; check controller.loop_hz.")
    elif "SCHED_LOOP_RATE" in logged and 50.0 <= logged["SCHED_LOOP_RATE"] <= 1000.0:
        log_hz = float(logged["SCHED_LOOP_RATE"])
        plant_dt = 1.0 / log_hz
        spec_hz = vehicle.spec.controller.loop_hz
        if abs(log_hz - spec_hz) > max(5.0, 0.1 * spec_hz):
            warn.append(f"Log flew at SCHED_LOOP_RATE = {log_hz:.0f} Hz (spec assumes {spec_hz:.0f} Hz); using logged loop rate for identification.")
    if "INS_GYRO_FILTER" in logged and logged["INS_GYRO_FILTER"] > 0:
        log_gyro = float(logged["INS_GYRO_FILTER"])
        plant = plant.replace(gyro_hz=np.full(len(plant), log_gyro))
        if abs(log_gyro - vehicle.gyro_filter_hz) > max(5.0, 0.1 * vehicle.gyro_filter_hz):
            warn.append(f"Log flew with INS_GYRO_FILTER = {log_gyro:.0f} Hz (spec assumes {vehicle.gyro_filter_hz:.0f} Hz); using logged gyro filter.")
    if "INS_HNTCH_ENABLE" in logged:
        if logged["INS_HNTCH_ENABLE"] == 0:
            plant = plant.replace(notch_hz=np.zeros(len(plant)))
            warn.append("Log flew with INS_HNTCH_ENABLE = 0 (harmonic notch disabled); using un-notched plant model.")
        elif "INS_HNTCH_FREQ" in logged and logged["INS_HNTCH_FREQ"] > 0:
            mode = float(logged.get("INS_HNTCH_MODE", 1.0))
            if mode in (0.0, 1.0):  # Modes 2/3/4/5 (RPM/ESC/FFT) treat INS_HNTCH_FREQ as a tracking floor, not hover center
                log_nhz = float(logged["INS_HNTCH_FREQ"])
                if mode == 1.0:
                    ref = max(float(logged.get("INS_HNTCH_REF", hover)), 1e-3)
                    eff_nhz = log_nhz * math.sqrt(max(hover, 1e-3) / ref)
                else:
                    eff_nhz = log_nhz
                spec_nhz = float(plant.notch_hz[0])
                if spec_nhz > 0 and abs(eff_nhz - spec_nhz) > max(10.0, 0.25 * spec_nhz):
                    plant = plant.replace(notch_hz=np.full(len(plant), eff_nhz))
                    warn.append(f"Log harmonic notch ({eff_nhz:.0f} Hz in hover) differed from spec ({spec_nhz:.0f} Hz); using logged notch frequency.")
    return plant, plant_dt, tuple(warn)


def _response(target, command, rate, dt, freq):
    """Response of the body rate to the mixer command, and its coherence.

    The stick input (pilot angle target or rate target) is the reference of the cross spectra: gyro noise and wind then give no bias in the closed loop.
    The spectra are of the sample differences: the large slow motion then does not leak into the high frequencies.
    """
    target, command, rate = np.diff(target), np.diff(command), np.diff(rate)
    response, coherence = [], []
    for f in freq:
        n = min(int(CYCLES / f / dt), len(target) // 3)
        kernel = np.hanning(n) * np.exp(-2j * np.pi * f * dt * np.arange(n))
        kernel -= kernel.mean()
        x = [np.lib.stride_tricks.sliding_window_view(v, n)[:: max(n // 8, 1)] @ kernel for v in (target, command, rate)]
        active = np.abs(x[0]) > 0.2 * np.abs(x[0]).max()  # the sticks move at this frequency
        r, u, y = (v[active] for v in x)
        power = lambda a, b: abs(np.vdot(a, b)) ** 2 / max(np.vdot(a, a).real * np.vdot(b, b).real, 1e-30)
        response.append(np.vdot(r, y) / (np.vdot(r, u) or np.nan))
        coherence.append(min(power(r, u), power(r, y)) if active.sum() > 3 else 0.0)
    return np.array(response), np.array(coherence)


def _fits_motor_tau(spec: Spec) -> bool:
    """True when roll and pitch are driven by lift motors so motor.tau_s can be identified from roll/pitch."""
    return spec.heli is None and spec.frame_class not in (8, 9, 10)


def _yaw_from_motor_torque(vehicle: Vehicle) -> bool:
    """True when yaw authority comes mostly from differential motor reaction torque (prop.torque_scale)."""
    spec = vehicle.spec
    if spec.heli is not None or spec.frame_class in (7, 8, 10):
        return False
    if spec.vtol is not None and spec.vtol.kind == "tiltrotor" and spec.vtol.tilt_type == 2:
        return False
    # canted rotors (V-tail, A-tail, a custom frame): the yaw moment of the canted thrust is the larger part
    mixer = vehicle.factors[:, 2]
    total = effectiveness(spec, vehicle.prop, vehicle.min.cg, vehicle.derate, vehicle.props)[2] @ mixer
    reaction = sum(-r.spin * (p.k_q / p.k_t) * r.axis[2] * f for r, p, f in zip(spec.rotors, vehicle.props or [vehicle.prop] * len(spec.rotors), mixer))
    return float(reaction) > 0.5 * float(total)


def measure(vehicle: Vehicle, log) -> Measured:
    """Hover throttle, authority and thrust time constant of a vehicle without payload."""
    logged = logs.read_params(log)
    spec = vehicle.spec  # ATT is in the hover frame unless the vehicle is a tailsitter (it hovers nose up)
    tailsitter = (spec.vtol is not None and spec.vtol.kind == "tailsitter") or (bool(spec.wings) and spec.vtol is None and bool(spec.rotors))
    use_att = not tailsitter and logged.get("Q_TAILSIT_ENABLE", 0.0) == 0.0
    flight, hover, att_des = _flight(log, use_att=use_att, loop_hz=spec.controller.loop_hz)
    freq = np.geomspace(*BAND, POINTS)
    dt = float(np.median(np.diff(flight["t"])))
    grid = np.arange(flight["t"][0], flight["t"][-1], dt)
    at = lambda name: np.interp(grid, flight["t"], flight[name])

    plant, plant_dt, warn = _logged_plant(vehicle, logged, hover, dt)
    battery = None if vehicle.spec.heli is not None else _battery_resistance(log, flight["t"][0], flight["t"][-1])  # no pack model of a helicopter
    mode = None if vehicle.spec.heli is not None else noise.analyse(log)["mode"]  # the lines of a helicopter: main rotor, tail, gears
    fit_tau = _fits_motor_tau(vehicle.spec)
    # a helicopter rotor gives rate damping as well as authority, and both are moments over the inertia: below the flap
    # frequency the rate response is ka / damping and does not show the inertia. The fit scales the two together
    fit_inertia = plant.damping is not None and vehicle.spec.heli is not None
    if fit_inertia:
        scales = INERTIA_SCALES
        many = sim.Plant.cat([plant.replace(ka=plant.ka * s, damping=plant.damping * s) for s in scales])
    else:
        scales = TAU_SCALES if fit_tau else np.array([1.0])
        servo_yaw = not _yaw_from_motor_torque(vehicle) and vehicle.spec.heli is None  # a yaw servo keeps its own lag
        lag = lambda s: np.array([s, s, 1.0 if servo_yaw else s])
        many = sim.Plant.cat([plant.replace(tau_m=plant.tau_m * lag(s), tau_z=plant.tau_z * s) for s in scales])
    model = sim.plant_response(sim.discretize(many, plant_dt), np.exp(2j * np.pi * freq * plant_dt)).u_gyro.reshape(len(scales), 3, -1)
    ka, error = np.empty((len(scales), 3)), np.empty((len(scales), 3))
    att_keys = ("DesRoll", "DesPitch")
    for axis, (name, fields) in enumerate(logs._RATE.items()):
        target, rate, command = (at(f) for f in fields)
        band_mask = np.ones(len(freq), dtype=bool)
        if axis < 2:
            att_sig = np.interp(grid, flight["t"], att_des[att_keys[axis]]) if att_des is not None else None
            if att_sig is not None and float(np.std(att_sig)) > 1.0:
                target = att_sig  # exogenous pilot angle target avoids ALT_HOLD angle-loop gust feedback bias
            else:
                band_mask = freq >= FALLBACK_MIN_HZ
        response, coherence = _response(np.radians(target), command, np.radians(rate), dt, freq)
        good = band_mask & (coherence > COHERENCE) & np.isfinite(response)
        if good.sum() < MIN_POINTS:
            raise LogError(f"not sufficient {name} movement in the log. Move the {name} stick quickly from side to side, four times, and fly again")
        weight = coherence[good] / (1 - np.minimum(coherence[good], 0.99))
        weight /= weight.sum()
        ratio = np.log(response[good] / model[:, axis][:, good])  # real part: gain error, imaginary part: phase error
        gain = ratio.real @ weight
        ka[:, axis] = np.exp(gain)
        error[:, axis] = ((ratio.real - gain[:, None]) ** 2 + ratio.imag**2) @ weight
        if fit_inertia and axis < 2:  # the scale is the authority error: the gain and the phase must agree with it (the tail has no flap)
            fit = np.argmin((ratio.real**2 + ratio.imag**2) @ weight)
            ka[:, axis] = scales[fit] * np.exp(gain[fit])
    if fit_inertia:
        return Measured(hover, ka[int(np.argmin(np.abs(np.log(scales))))], 1.0, warn, battery)  # yaw: the gain error of the model as given
    best = int(np.argmin(error[:, :2].sum(1))) if fit_tau else 0  # roll and pitch: yaw has the torque of the rotor inertia
    return Measured(hover, ka[best], float(scales[best]), warn, battery, mode)


def calibrate(d: dict, log) -> tuple[dict, Measured]:
    """The specification dictionary d with the calibration fields from a log, and the measured values."""
    vehicle = analyze(parse_spec(d))
    if not vehicle.spec.rotors and vehicle.spec.heli is None:
        raise LogError("hover calibration requires lift rotors or a helicopter")
    m = measure(vehicle, log)
    out = copy.deepcopy(d)
    # a flight at [site]: the model of the vehicle in that air, with the density correction of the firmware. The fields are for sea level.
    air = at_site(vehicle)
    response = m.ka / (air.min.ka / vehicle.min.ka * density_correction(vehicle.spec))

    prop, spec = vehicle.prop, vehicle.spec
    fit_tau = _fits_motor_tau(spec)
    yaw_torque = _yaw_from_motor_torque(vehicle)
    checks: list[tuple[str, float]] = list(zip(("roll response", "pitch response", "yaw response"), response))
    if fit_tau:
        checks.append(("motor time constant", m.tau))

    # thrust: the hover throttle of the model must be the measured value (skipped for helicopters, which have no thrust_max_n)
    scale = None
    if spec.heli is None:
        up = effectiveness(spec, prop, vehicle.min.cg, vehicle.derate, vehicle.props)[3]
        scale = vehicle.min.mass * G / float(up @ _thrust_vec(air.prop, air.props, m.hover / air.min.correction * vehicle.factors[:, 3]))
        checks.insert(0, ("hover throttle", scale))

    for name, value in checks:
        if not LIMIT[0] <= value <= LIMIT[1]:
            raise LogError(f"the {name} in the log does not agree with the specification ({value:.2f} times the model). "
                           "Check the weight, the motor and the propeller, and use a log of a flight without payload")

    if scale is not None:
        out["prop"]["thrust_max_n"] = float(f"{scale * prop.k_t * prop.omega(1.0) ** 2:.4g}")
        if vehicle.props is not None:
            for i, mot in enumerate(out.get("motors", [])):
                if any(k in mot for k in _PROP_OVERRIDE_KEYS):
                    idx = int(mot["index"]) - 1 if "index" in mot else i
                    pr = vehicle.props[idx]
                    mot["thrust_max_n"] = float(f"{scale * pr.k_t * pr.omega(1.0) ** 2:.4g}")
    if fit_tau:
        own_tau = any(r.tau_motor is not None for r in spec.rotors)
        base_tau = free_rotor_tau(spec, prop, vehicle.props, vehicle.min.hover * vehicle.factors[:, 3]) if own_tau else vehicle.min.tau_m
        if base_tau is not None:  # motor.tau_s is the time constant of the rotors without their own tau_s
            out["motor"]["tau_s"] = float(f"{m.tau * base_tau:.4g}")
        for mot in out.get("motors", []):  # a per-motor time constant overrides motor.tau_s, so it takes the same scale
            if "tau_s" in mot:
                mot["tau_s"] = float(f"{m.tau * mot['tau_s']:.4g}")
    if m.battery_ohm is not None and spec.battery_resistance is None and spec.heli is None:  # a resistance that the user gave stays: the CLI reports both
        out["battery"]["resistance_mohm"] = float(f"{1e3 * m.battery_ohm:.3g}")
    if m.bending_hz is not None:
        out["mass"]["bending_hz"] = m.bending_hz
    case = analyze(parse_spec(out)).min
    target_ka = response * vehicle.min.ka
    s_xy = case.ka[:2] / target_ka[:2]
    ixx, iyy = (float(f"{x:.4g}") for x in case.inertia[:2] * s_xy)
    if yaw_torque:
        # roll and pitch authority errors go into Ixx and Iyy; Izz takes their geometric mean and the remaining yaw error goes into prop.torque_scale
        s_z = math.sqrt(float(s_xy[0] * s_xy[1]))
        torque_scale = spec.torque_scale * float(target_ka[2] / case.ka[2]) * s_z
        if not LIMIT[0] <= torque_scale <= LIMIT[1]:
            raise LogError(f"the propeller torque in the log does not agree with the specification ({torque_scale:.2f} times the model). "
                           "Check the weight, the motor and the propeller, and use a log of a flight without payload")
        out["prop"]["torque_scale"] = float(f"{torque_scale:.4g}")
        izz = float(f"{case.inertia[2] * s_z:.4g}")
        out["mass"]["inertia_kgm2"] = [ixx, iyy, izz]
        # changing k_q also shifts motor RPM and k_t: refine torque_scale once when k_q drives yaw, then correct Izz once
        ka2_before = float(case.ka[2] * case.inertia[2] / izz)
        case2 = analyze(parse_spec(out)).min
        if torque_scale != spec.torque_scale and math.log(case2.ka[2] / ka2_before) * math.log(torque_scale / spec.torque_scale) > 0:
            ts2 = torque_scale * float(target_ka[2] / case2.ka[2])
            if LIMIT[0] <= ts2 <= LIMIT[1]:
                out["prop"]["torque_scale"] = float(f"{ts2:.4g}")
                case2 = analyze(parse_spec(out)).min
        izz2 = float(case2.inertia[2] * case2.ka[2] / target_ka[2])
    else:
        # yaw is driven by vanes, tilt servos, yaw servo, or tail rotor: put yaw error into Izz and leave prop.torque_scale untouched
        izz2 = float(case.inertia[2] * case.ka[2] / target_ka[2])
    izz_final = float(f"{min(izz2, ixx + iyy):.4g}")
    if izz_final > ixx + iyy:
        izz_final = round(ixx + iyy, 12)
    out["mass"]["inertia_kgm2"] = [ixx, iyy, izz_final]
    analyze(parse_spec(out))  # the errors of the calibration fields
    return out, m
