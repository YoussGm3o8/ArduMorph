"""Correct the specification with the log of one hover flight.

The pilot hovers without payload and moves the roll, pitch and yaw sticks quickly from side to side.
The log gives the hover throttle and the response of the body rate to the mixer command on each axis.
These become the calibration fields of the specification: prop.thrust_max_n, prop.torque_scale, motor.tau_s and mass.inertia_kgm2.
The gyro noise of the same log can show the bending mode of the frame (noise.py). The user confirms it: the result does not contain it.
"""

import copy
import math
from dataclasses import dataclass, replace

import numpy as np

from . import aero, logs, noise, sim, tune
from .fixedwing import hover_wash
from .flight import side_limit
from .physics import SPIN_MAX, SPIN_MIN, Vehicle, _level_hover, _thrust_vec, analyze, at_site, density_correction, effectiveness, free_rotor_tau, pack_ends, rotor_omegas, site_loop_gain
from .spec import Spec, SpecError, parse_spec

BAND = (0.5, 8.0)  # Hz: the stick movement is in this band
FALLBACK_MIN_HZ = 1.0  # Hz: lower floor when falling back to RATE.RDes/PDes (avoids ALT_HOLD angle-loop gust feedback)
HOVER_AIRSPEED = np.array([0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0])  # m/s, wind or own motion in the hover: fitted with the motor lag of a vehicle with a wing
WINDY = 5.0  # m/s: a wind from another side then changes the fitted lag by up to a third
POINTS = 40
CYCLES = 12  # analysis window of a frequency
STICK_SHARE = 0.3  # share of the largest stick movement of an axis: above this, the stick moves
STICK_MARGIN = 2.0  # s: the response after a stick movement, and the start of the analysis windows
STICK_RATE = 6.0  # deg/s: a rate target with more movement than this has stick movement, not only wind
LAG_PRIOR = 0.1  # with a wing, almost equal fits have a small lag with a low airspeed or a large lag with a high one: this prefers the lag of the specification
COHERENCE = 0.6
CHANCE = 0.01  # probability that noise alone has the coherence of a frequency
MIN_POINTS = 8  # frequencies with sufficient coherence on an axis
MIN_RATE_HZ = 90.0  # log rate
MAX_LOST = 0.05  # share of the RATE rows of the hover
TAU_SCALES = np.geomspace(0.4, 2.5, 90)
INERTIA_SCALES = np.geomspace(0.4, 2.5, 181)
BATTERY_MIN_SAMPLES = 100  # BAT rows (10 s at 10 Hz) in the hover window
BATTERY_MIN_SWING = 0.1  # standard deviation of the current over its mean, and at least 0.5 A: a steady hover does not show the resistance
BATTERY_OHM = (0.5e-3, 0.5)  # plausible resistance of a whole pack
MISFIT = 0.3  # Measured.misfit: above this, wind or small stick movements hide the margins. In 105 SITL hovers, calm air gave 0.05 to 0.31 and gusts up to 0.68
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
    misfit: np.ndarray | None = None  # roll, pitch, yaw: weighted RMS of the log gain and the phase (rad) between the log and the model
    bending_hz: float | None = None  # peak that can be the bending mode of the frame, for the user to confirm; None when the log does not show one
    balance: np.ndarray | None = None  # m, forward and right: the CG in the hover minus the CG of the specification; None: not measured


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
    if not (throttle > noise.IDLE).any():
        raise LogError("the log has no flight")
    # a log with more than one flight (a short hop, a landing, then the hover): use the longest run with the motors on
    on = np.concatenate([[False], throttle > noise.IDLE, [False]])
    starts, ends = np.flatnonzero(on[1:] & ~on[:-1]), np.flatnonzero(~on[1:] & on[:-1])
    join = t[starts[1:]] - t[ends[:-1] - 1] < 2.0  # a short dip in flight (a fast descent) is not a landing
    starts, ends = starts[np.r_[True, ~join]], ends[np.r_[~join, True]]
    height = logs.height(messages)
    in_air = np.ones(len(t), bool) if height is None else np.interp(t, *height) > logs.AIRBORNE  # a long idle on the ground is not the flight
    counts = np.r_[0, np.cumsum(in_air)]
    longest = int(np.argmax(counts[ends] - counts[starts]))
    run = slice(int(starts[longest]), int(ends[longest]))
    rate = {name: x[run] for name, x in rate.items()}
    throttle, t = rate["AOut"], rate["t"]
    if height is not None:  # in ground contact the hover throttle and the response are not those of flight
        flies = np.interp(t, *height) > logs.AIRBORNE
        if flies.sum() * np.median(np.diff(t)) < 15:
            highest = float(np.interp(t, *height).max())
            raise LogError(f"{logs.ON_GROUND} for 15 seconds or more: the barometer shows {highest:.1f} m at most. Hover at 5 m or higher")
    # the 80th percentile is above a long armed idle. Full throttle is never the hover: a climb at full throttle (the SITL
    # helicopter climbs on full collective) must not move the estimate
    steady = throttle[(throttle > noise.IDLE) & (throttle < 0.95) & (flies if height is not None else True)]  # not a long armed idle
    hover_est = float(np.percentile(steady if len(steady) else throttle[throttle > noise.IDLE], 80))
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
    spec = vehicle.spec
    prefix = "Q_" if spec.wings else ""
    for key, want in ((f"{prefix}FRAME_CLASS", spec.frame_class or 17), (f"{prefix}FRAME_TYPE", spec.frame_type if spec.frame_class else None)):
        if want is not None and key in logged and logged[key] != want:
            warn.append(f"The log has {key} = {logged[key]:g} and the specification gives {want}: is this the log of this vehicle?")
    volts = "Q_M_BAT_VOLT_MAX" if spec.wings else "MOT_BAT_VOLT_MAX"
    if spec.heli is None and logged.get(volts, 0) > 0 and abs(logged[volts] / (spec.cells * spec.cell_v_max) - 1) > 0.03:
        warn.append(f"The log has {volts} = {logged[volts]:g} V and the specification gives {spec.cells * spec.cell_v_max:g} V: the thrust of the log is for its own voltage. Check battery.cells and battery.cell_v_max, or load the ArduMorph parameter file and fly the hover again")
    if spec.heli is None:
        if logged.get("BATT_MONITOR", 1) == 0 or logged.get(volts, 1) <= 0:
            warn.append(f"The voltage compensation was off in this flight (BATT_MONITOR or {volts} is 0): the measured thrust is that of the pack voltage of this flight, not of a full pack. "
                        "Set BATT_MONITOR, load the ArduMorph parameter file and fly the hover again")
        curve = volts.removesuffix("BAT_VOLT_MAX")
        for name, want in (("THST_EXPO", vehicle.prop.expo), ("SPIN_MIN", SPIN_MIN), ("SPIN_MAX", SPIN_MAX)):
            if abs(logged.get(curve + name, want) - want) > 0.05:
                warn.append(f"The log has {curve}{name} = {logged[curve + name]:.2f} and the model has {want:.2f}: with another thrust curve, the measured thrust and response are not correct. "
                            "Load the ArduMorph parameter file and fly the hover again")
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
    if "INS_GYRO_FILTER" in logged:
        log_gyro = float(logged["INS_GYRO_FILTER"]) or 1000.0  # 0: no filter
        plant = plant.replace(gyro_hz=np.full(len(plant), log_gyro))
        if abs(log_gyro - vehicle.gyro_filter_hz) > max(5.0, 0.1 * vehicle.gyro_filter_hz):
            warn.append(f"Log flew with INS_GYRO_FILTER = {logged['INS_GYRO_FILTER']:.0f} Hz (spec assumes {vehicle.gyro_filter_hz:.0f} Hz); using logged gyro filter.")
    if "INS_HNTCH_ENABLE" in logged:
        if logged["INS_HNTCH_ENABLE"] == 0:
            plant = plant.replace(notch_hz=np.zeros(len(plant)))
            warn.append("Log flew with INS_HNTCH_ENABLE = 0 (harmonic notch disabled); using un-notched plant model.")
        elif logged.get("INS_HNTCH_FREQ", 0) > 0:
            centres = noise._notches({}, {"INS_HNTCH_REF": hover} | logged, hover, None)[0]["centres"]
            if centres:  # Modes 2/3/4/5 (RPM/ESC/FFT) treat INS_HNTCH_FREQ as a tracking floor, not hover center
                eff_nhz = centres[0]
                spec_nhz = float(plant.notch_hz[0])
                if spec_nhz > 0 and abs(eff_nhz - spec_nhz) > max(10.0, 0.25 * spec_nhz):
                    plant = plant.replace(notch_hz=np.full(len(plant), eff_nhz))
                    warn.append(f"Log harmonic notch ({eff_nhz:.0f} Hz in hover) differed from spec ({spec_nhz:.0f} Hz); using logged notch frequency.")
    return plant, plant_dt, tuple(warn)


def _stick_time(target, dt) -> slice:
    """The part of the hover where the stick of one axis moves, with STICK_MARGIN before and after it. The rest of the log has only wind on
    this axis. When the target is that of the rate (the ATT messages are too slow for the pilot target), it has the answer of the angle
    controller to the wind: that is not the response of the vehicle."""
    moved = np.abs(target - np.median(target))
    on, margin = np.flatnonzero(moved >= STICK_SHARE * moved.max()), int(STICK_MARGIN / dt)
    return slice(max(on[0] - margin, 0), on[-1] + margin)


def _response(target, command, rate, dt, freq):
    """Response of the body rate to the mixer command, and its coherence (0: noise can give this coherence).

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
        # the windows overlap by 7/8: about 4 of them have the data of one independent window. With few of these, noise has a high coherence
        # too: 1 of 100 is above chance
        chance = CHANCE ** (1 / max(active.sum() / 4 - 1, 1e-3))
        both = min(power(r, u), power(r, y)) if active.sum() > 3 else 0.0
        coherence.append(both if both > 1 - chance else 0.0)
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
    if spec.surfaces and spec.vtol is not None and spec.vtol.kind == "tailsitter":  # the elevons in the propeller wash: the other part
        case = vehicle.min
        thrust = _thrust_vec(vehicle.prop, vehicle.props, case.demand) * vehicle.derate
        total *= float(case.ka[2] / (case.ka[2] - hover_wash(spec, thrust, case.cg, case.inertia)[0][2]))
    reaction = sum(-r.spin * (p.k_q / p.k_t) * r.axis[2] * f for r, p, f in zip(spec.rotors, vehicle.props or [vehicle.prop] * len(spec.rotors), mixer))
    return float(reaction) > 0.5 * float(total)


def _balance(vehicle: Vehicle, flight: dict, hover: float, script: dict | None) -> np.ndarray | None:
    """Measured.balance. In a level hover the moments about the CG are zero, so the CG is at the centre of the thrust: the outputs give it
    without the inertia or the weight. script: the AMRF messages. In 10 SITL hovers of 4 vehicles, the error to the side was 3 mm at most."""
    spec = vehicle.spec
    if spec.heli is not None or spec.frame_class in (7, 8, 9, 10) or any(r.axis[2] > -0.99 for r in spec.rotors):  # tilt servos, vanes, canted rotors
        return None
    outputs = [flight[fields[2]] for fields in logs._RATE.values()]
    if script is not None and "CgR" in script:  # the CG trim of the script is a steady command in the throttle factors (load_factors in ardumorph.lua)
        for axis, name in enumerate(("CgR", "CgP")):
            outputs[axis] = outputs[axis] + 2 * np.interp(flight["t"], script["t"], script[name]) * flight["AOut"]
    demand = vehicle.demand(np.array([np.median(x) for x in outputs]), hover)
    thrust = _thrust_vec(vehicle.prop, vehicle.props, demand) * vehicle.derate
    centre = thrust @ np.array([r.position for r in spec.rotors]) / thrust.sum()
    return (centre - vehicle.min.cg)[:2]


def _air_damping(vehicle: Vehicle, airspeed: float) -> np.ndarray:
    """1/s: the rate damping of roll and pitch in hover from the air on the rotors and the wings, at an airspeed from the front."""
    rotor = rotor_omegas(vehicle, vehicle.min.demand)
    turn = 0.1 * np.eye(3)  # rad/s, one axis in each row
    moment = lambda omega: aero.loads(vehicle, vehicle.min.cg, np.broadcast_to([airspeed, 0.0, 0.0], (3, 3)), omega, np.broadcast_to(rotor, (3, len(rotor))))[1]
    damping = np.diag(moment(-turn) - moment(turn)) / 0.2 / vehicle.min.inertia
    return np.array([max(damping[0], 0.0), max(damping[1], 0.0), 0.0])


def measure(vehicle: Vehicle, log) -> Measured:
    """Hover throttle, authority and thrust time constant of a vehicle without payload."""
    spec = vehicle.spec  # ATT is in the hover frame unless the vehicle is a tailsitter (it hovers nose up)
    tailsitter = (spec.vtol is not None and spec.vtol.kind == "tailsitter") or (bool(spec.wings) and spec.vtol is None and bool(spec.rotors))
    use_att = not tailsitter and logs.read_params(log).get("Q_TAILSIT_ENABLE", 0.0) == 0.0
    flight, hover, att_des = _flight(log, use_att=use_att, loop_hz=spec.controller.loop_hz)
    logged, _ = noise._flown(logs.read(log, ("PARM",)), flight["t"][0], flight["t"][-1])  # not a value that the user set after the landing
    freq = np.geomspace(*BAND, POINTS)
    dt = float(np.median(np.diff(flight["t"])))
    grid = np.arange(flight["t"][0], flight["t"][-1], dt)
    at = lambda name: np.interp(grid, flight["t"], flight[name])

    plant, plant_dt, warn = _logged_plant(vehicle, logged, hover, dt)
    if (lost := 1 - len(flight["t"]) / len(grid)) > MAX_LOST:
        warn = (*warn, f"the log lost {100 * lost:.0f}% of the RATE rows in the hover: the motor lag and the response are less accurate. Use a faster SD card, or a smaller LOG_BITMASK")
    battery = None if vehicle.spec.heli is not None else _battery_resistance(log, flight["t"][0], flight["t"][-1])  # no pack model of a helicopter
    mode = None if vehicle.spec.heli is not None else noise.analyse(log)["mode"]  # the lines of a helicopter: main rotor, tail, gears
    fit_tau = _fits_motor_tau(vehicle.spec)
    wing = bool(spec.wings) and not tailsitter and spec.heli is None  # the air on the wings damps roll and pitch in hover, and the model does not have it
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
        lagged = [plant.replace(tau_m=plant.tau_m * lag(s), tau_z=plant.tau_z * s) for s in scales]
        if wing:  # each lag with each airspeed: rows of the same lag are together
            air_damping = [_air_damping(vehicle, speed) for speed in HOVER_AIRSPEED]
            lagged = [p.replace(damping=k) for p in lagged for k in air_damping]
        many = sim.Plant.cat(lagged)
    model = sim.plant_response(sim.discretize(many, plant_dt), np.exp(2j * np.pi * freq * plant_dt)).u_gyro.reshape(len(many) // 3, 3, -1)
    ka, error = np.empty(model.shape[:2]), np.empty(model.shape[:2])
    att_keys = ("DesRoll", "DesPitch")
    for axis, (name, fields) in enumerate(logs._RATE.items()):
        target, rate, command = (at(f) for f in fields)
        band_mask, att_sig = np.ones(len(freq), dtype=bool), None
        if axis < 2:
            att_sig = np.interp(grid, flight["t"], att_des[att_keys[axis]]) if att_des is not None else None
            if att_sig is not None and float(np.std(att_sig)) > 1.0:
                target = att_sig  # exogenous pilot angle target avoids ALT_HOLD angle-loop gust feedback bias
            if wing or target is not att_sig:  # also with a wing: its side motion through the air acts below 1 Hz
                band_mask = freq >= FALLBACK_MIN_HZ
        for part in (_stick_time(target, dt), slice(None)):  # one large movement can hide the others from _stick_time: then the whole hover
            response, coherence = _response(np.radians(target[part]), command[part], np.radians(rate[part]), dt, freq)
            good = band_mask & (coherence > COHERENCE) & np.isfinite(response)
            if good.sum() >= MIN_POINTS:
                break
        if good.sum() < MIN_POINTS and axis == 2 and spec.heli is None:  # roll and pitch are still good: the yaw is not clear (calibrate)
            ka[:, axis], error[:, axis] = 1.0, np.inf
            continue
        if good.sum() < MIN_POINTS and np.std(target) > (1.0 if target is att_sig else STICK_RATE):  # the pilot moved the stick
            raise LogError(f"the {name} response is not clear in the log: the stick moved, but the wind hides the response, or the movement was too slow. "
                           f"Fly the hover again in less wind, and move the {name} stick quickly from side to side, four times")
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
    if fit_inertia and spec.heli.dual_separation:  # in SITL the fit read 1.42 for a correct specification: the collective has no flap, and the hubs do
        ka[:, 1] = 1.0
        warn = (*warn, "the pitch inertia of a tandem helicopter stays as in the specification: a hover does not show it. Give mass.inertia_kgm2 from CAD or from a swing test")
    if fit_inertia:
        return Measured(hover, ka[int(np.argmin(np.abs(np.log(scales))))], 1.0, warn, battery)  # yaw: the gain error of the model as given
    if wing:  # the best airspeed for each lag, the same for roll and pitch
        ka, error = (x.reshape(len(scales), len(HOVER_AIRSPEED), 3) for x in (ka, error))
        at = np.argmin(error[:, :, :2].sum(2), axis=1)
        ka, error = (x[np.arange(len(scales)), at] for x in (ka, error))
        prior = LAG_PRIOR * np.log(scales) ** 2
        if HOVER_AIRSPEED[at[int(np.argmin(error[:, :2].sum(1) + prior))]] >= WINDY:
            warn = (*warn, "the hover had a strong wind on the wing: the motor lag is less accurate. Fly the hover again in less wind")
    else:
        prior = 0.0
    best = int(np.argmin(error[:, :2].sum(1) + prior)) if fit_tau else 0  # roll and pitch: yaw has the torque of the rotor inertia
    return Measured(hover, ka[best], float(scales[best]), warn, battery, np.sqrt(error[best]), mode, _balance(vehicle, flight, hover, logs.read(log, ("AMRF",)).get("AMRF")))


EMPTY_THRUST = 1.2  # thrust to weight at full throttle on the empty pack, for a payload that calibrate suggests


def _fit_payload(d: dict, first: dict | None = None) -> str | None:
    """When the measured thrust does not lift mass.max_kg of d, set it to 0.97 of the largest value that works, and tell so.
    At the throttle limit of the firmware, the thrust of an empty pack is only the weight: the new value must leave EMPTY_THRUST.
    first: the specification before the calibration, when d can have a payload that an earlier call made smaller."""
    def problem(kg, empty=0.0):
        try:
            v = analyze(parse_spec(d | {"mass": d["mass"] | {"max_kg": kg}}))
        except SpecError as error:
            return str(error)
        return empty and v.spec.heli is None and pack_ends(v, v.max).twr_empty < empty

    given, low = (first or d)["mass"].get("max_kg", d["mass"]["min_kg"]), d["mass"]["min_kg"]
    error = problem(d["mass"].get("max_kg", low)) or ""
    if "mass.max_kg" not in error:
        return None
    high = given
    while high - low > 0.002 * given:
        mid = 0.5 * (low + high)
        low, high = (low, mid) if problem(mid, EMPTY_THRUST) else (mid, high)
    d["mass"]["max_kg"] = max(math.floor(0.97 * low * 100) / 100, d["mass"]["min_kg"])  # the torque that comes later moves the limit a little
    reason = f"the measured thrust is too low for the maximum weight of {given:g} kg"
    if "the CG is " in error:  # the payload is too far from the centre: at the centre, the motors can carry more
        reason = f"one motor cannot carry its share of the maximum weight of {given:g} kg: the CG is {error.split('the CG is ')[1].split('. ')[0]}. Move the battery or the payload to bring the CG to the middle of the motors"
    return (f"{reason}. The new specification has {d['mass']['max_kg']:g} kg: "
            f"the largest payload is {d['mass']['max_kg'] - d['mass']['min_kg']:.2f} kg")


def calibrate(d: dict, log) -> tuple[dict, Measured]:
    """The specification dictionary d with the calibration fields from a log, and the measured values."""
    vehicle = analyze(parse_spec(d))
    if not vehicle.spec.rotors and vehicle.spec.heli is None:
        raise LogError("hover calibration requires lift rotors or a helicopter")
    m = measure(vehicle, log)
    out = copy.deepcopy(d) | {"calibrated": True}
    # a flight at [site]: the model of the vehicle in that air, with the density correction of the firmware. The fields are for sea level.
    air = at_site(vehicle)
    response = m.ka / (air.min.ka / vehicle.min.ka * density_correction(vehicle.spec))

    yaw_unclear = m.misfit is not None and m.misfit[2] > MISFIT  # wind or a small stick movement hides the yaw response
    if yaw_unclear:
        response = np.array([*response[:2], 1.0])
        m = replace(m, warnings=(*m.warnings, "the yaw response of this log is not clear: the propeller torque stays as it was. To measure it, move the yaw stick fully from side to side, four times"))
    prop, spec = vehicle.prop, vehicle.spec
    bad = [name for name, x in zip(("roll", "pitch"), m.misfit) if x > MISFIT] if m.misfit is not None else []
    if bad:
        m = replace(m, warnings=(*m.warnings, f"the {' and '.join(bad)} response of this log is not clear: wind or small stick movements change the inertia and the motor lag that "
                                 "the calibration gives. Fly the hover again in less wind, and move the sticks more"))
    fit_tau = _fits_motor_tau(spec)
    yaw_torque = _yaw_from_motor_torque(vehicle)
    checks: list[tuple[str, float]] = list(zip(("roll response", "pitch response", "yaw response"), response))
    if fit_tau:
        checks.append(("motor time constant", m.tau))

    # thrust: the hover throttle of the model must be the measured value (skipped for helicopters, which have no thrust_max_n)
    scale = None
    if spec.heli is None:
        # the weight that the model holds level at this throttle, with the trim for the CG
        b, light, heavy = effectiveness(spec, air.prop, vehicle.min.cg, vehicle.derate, air.props), vehicle.min.mass / 8, vehicle.min.mass * 8
        for _ in range(30):  # bisection: at a low throttle the thrust curve does not go through zero
            held = math.sqrt(light * heavy)
            high = float(_level_hover(spec, air.prop, air.props, b, vehicle.factors, held)[0][3]) * air.min.correction > m.hover
            light, heavy = (light, held) if high else (held, heavy)
        scale = vehicle.min.mass / held
        checks.insert(0, ("hover throttle", scale))

    for name, value in checks:
        if not LIMIT[0] <= value <= LIMIT[1]:
            wind = "The response in this log is not clear, and wind can give the same difference: fly the hover again in less wind first. " if bad and name != "hover throttle" else ""
            raise LogError(f"the {name} in the log does not agree with the specification ({value:.2f} times the model). {wind}"
                           "Check the weight, the motor and the propeller, and use a log of a flight without payload")

    if scale is not None and not 0.85 <= scale <= 1.15:
        m = replace(m, warnings=(*m.warnings, f"the hover throttle was {m.hover:.2f} and the model gives {air.min.hover:.2f}: the calibration changes the thrust to {scale:.2f} times the model. "
                                 "A payload in this flight or a wrong mass.min_kg gives the same difference, and then the new gains are wrong. Was the payload off? Weigh the vehicle as it flew"))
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
        base_tau = free_rotor_tau(spec, prop, vehicle.props, vehicle.min.demand) if own_tau else vehicle.min.tau_m
        if base_tau is not None:  # motor.tau_s is the time constant of the rotors without their own tau_s
            out["motor"]["tau_s"] = float(f"{m.tau * base_tau:.4g}")
        for mot in out.get("motors", []):  # a per-motor time constant overrides motor.tau_s, so it takes the same scale
            if "tau_s" in mot:
                mot["tau_s"] = float(f"{m.tau * mot['tau_s']:.4g}")
    if m.battery_ohm is not None and spec.battery_resistance is None and spec.heli is None:  # a resistance that the user gave stays: the CLI reports both
        out["battery"]["resistance_mohm"] = float(f"{1e3 * m.battery_ohm:.3g}")
    limit = _fit_payload(out)
    case = analyze(parse_spec(out)).min
    target_ka = response * vehicle.min.ka
    s_xy = case.ka[:2] / target_ka[:2]
    ixx, iyy = (float(f"{x:.4g}") for x in case.inertia[:2] * s_xy)
    if yaw_unclear:  # Izz takes the errors of Ixx and Iyy
        izz2 = float(case.inertia[2] * math.sqrt(float(s_xy[0] * s_xy[1])))
    elif yaw_torque:
        # roll and pitch authority errors go into Ixx and Iyy; Izz takes their geometric mean and the remaining yaw error goes into prop.torque_scale
        s_z = math.sqrt(float(s_xy[0] * s_xy[1]))
        torque_scale = spec.torque_scale * float(target_ka[2] / case.ka[2]) * s_z
        if not LIMIT[0] <= torque_scale <= LIMIT[1]:
            raise LogError(f"the propeller torque in the log does not agree with the specification ({torque_scale:.2f} times the model). "
                           "Check the weight, the motor and the propeller, and use a log of a flight without payload")
        out["prop"]["torque_scale"] = float(f"{torque_scale:.4g}")
        limit = _fit_payload(out, d) or limit  # the torque changes the speed of the motors, so the thrust
        izz = float(f"{case.inertia[2] * s_z:.4g}")
        out["mass"]["inertia_kgm2"] = [ixx, iyy, izz]
        # changing k_q also shifts motor RPM and k_t: refine torque_scale once when k_q drives yaw, then correct Izz once
        ka2_before = float(case.ka[2] * case.inertia[2] / izz)
        case2 = analyze(parse_spec(out)).min
        if torque_scale != spec.torque_scale and math.log(case2.ka[2] / ka2_before) * math.log(torque_scale / spec.torque_scale) > 0:
            ts2 = torque_scale * float(target_ka[2] / case2.ka[2])
            if LIMIT[0] <= ts2 <= LIMIT[1]:
                out["prop"]["torque_scale"] = float(f"{ts2:.4g}")
                limit = _fit_payload(out, d) or limit
                case2 = analyze(parse_spec(out)).min
        izz2 = float(case2.inertia[2] * case2.ka[2] / target_ka[2])
    else:
        # yaw is driven by vanes, tilt servos, yaw servo, or tail rotor: put yaw error into Izz and leave prop.torque_scale untouched
        izz2 = float(case.inertia[2] * case.ka[2] / target_ka[2])
    izz_final = float(f"{min(izz2, ixx + iyy):.4g}")
    if izz_final > ixx + iyy:
        izz_final = round(ixx + iyy, 12)
    out["mass"]["inertia_kgm2"] = [ixx, iyy, izz_final]
    if limit:
        m = replace(m, warnings=(*m.warnings, limit))
    calibrated = analyze(parse_spec(out))  # the errors of the calibration fields
    if m.balance is not None:
        try:
            side = side_limit(calibrated)
        except SpecError:  # no level flight at the cruise airspeed: the tune gives this error
            side = None
        y = 1e3 * float(m.balance[1] + vehicle.min.cg[1])  # mm from the centre line: the specification can have its own CG error
        if side is not None and abs(y) > 0.5e3 * side:
            wrong, right = ("right", "left") if y > 0 else ("left", "right")
            m = replace(m, warnings=(*m.warnings, f"do not change to forward flight: the CG is {abs(y):.0f} mm to the {wrong} of the centre line. In cruise, only the "
                                     f"torque of the propellers controls the roll, and {1e3 * side:.0f} mm takes all of it: the vehicle can roll over. Move the "
                                     f"battery {abs(y) * vehicle.min.mass / vehicle.spec.battery_mass:.0f} mm to the {right}, and fly the hover again"))
    return out, m


def _flown_gains(log, logged: dict, prefix: str, start: float, end: float) -> tuple[np.ndarray, str]:
    """[3, 6] rate P, I, D, FLTD, FLTE and angle P of roll, pitch and yaw that flew from start to end (s), and their source. The PID messages give P, I
    and D to 0.1 %: ardumorph.lua and its guard change the gains in flight, and the parameters in the log do not show it."""
    pids = ("PIQR", "PIQP", "PIQY") if prefix == "Q_A_" else ("PIDR", "PIDP", "PIDY")
    messages = logs.read(log, (*pids, "AMRF", "PTUN"))
    if "PTUN" in messages:  # the tuning knob of the transmitter: the firmware changes a parameter and writes no PARM row
        knob = np.asarray(messages["PTUN"]["TunVal"], float)[messages["PTUN"]["t"] <= end]
        if len(knob) and np.ptp(knob) > 0.02 * np.abs(knob).max():
            raise LogError("the tuning knob of the transmitter changed a parameter in this flight")
    try:
        out = np.array([[logged[f"{prefix}RAT_{axis}_{k}"] for k in ("P", "I", "D", "FLTD", "FLTE")] + [logged[f"{prefix}ANG_{axis}_P"]] for axis in ("RLL", "PIT", "YAW")])
    except KeyError as missing:
        raise LogError(f"the log has no parameter {missing.args[0]}") from None
    if not any(name in messages for name in pids) and "AMRF" not in messages:
        return out, "parameters"  # no script changed them
    source = "flight"
    for row, word, name in zip(out, logs.AXES, pids):
        here = (messages[name]["t"] >= start) & (messages[name]["t"] <= end) if name in messages else np.zeros(1, bool)
        if here.sum() < 200 or np.ptp(messages[name]["t"][here]) < 0.9 * (end - start):
            raise LogError(f"the log has no PID messages of {word} for the whole hover: fly with the LOG_BITMASK of the exported file")
        pid = messages[name]
        t, error, p, i, d = (np.asarray(pid[k], float)[here] for k in ("t", "Err", "P", "I", "D"))
        limiter = np.asarray(pid["Dmod"], float)[here] if "Dmod" in pid else np.ones(len(t))  # of the slew rate: on P and D, not on I (AC_PID::update_all)
        dt = float(np.median(np.diff(t)))
        each_step = logged.get("FSTRATE_ENABLE", 0.0) < 1 and abs(dt * logged.get("SCHED_LOOP_RATE", 1 / dt) - 1) < 0.1  # else the rows do not show the steps of I and D
        steady = (np.abs(np.diff(t) - dt) < 0.2 * dt) & (np.diff(i) != 0)  # a lost sample changes the step of I, and the firmware holds I at a saturated output
        step = np.maximum(np.diff(t, prepend=t[0] - dt), 0.5 * dt)  # longer where rows are lost
        share, slope, filtered = step / (step + (1 / (2 * math.pi * row[3]) if row[3] > 0 else 0.0)), np.diff(error, prepend=error[0]) / step, np.zeros(len(error))
        for n in range(1, len(error)):
            filtered[n] = filtered[n - 1] + share[n] * (slope[n] - filtered[n - 1])
        half = len(t) // 2
        given = row[0]
        for k, x, y in ((0, error * limiter, p), (1, error[1:][steady] * dt, np.diff(i)[steady]), (2, (filtered * limiter)[half // 4:], d[half // 4:]))[: 3 if each_step else 1]:
            if row[k] > 0 and len(x) >= 20:  # fewer: I was at its limit, and the gain is the one of the parameters
                fit = lambda x, y: float(x @ y / max(x @ x, 1e-30))
                m = len(x) // 2
                if abs(math.log(max(fit(x[:m], y[:m]), 1e-9) / max(fit(x[m:], y[m:]), 1e-9))) > 0.05:
                    raise LogError(f"the gains of {word} changed in this flight")
                row[k] = fit(x, y)
        if not each_step and given > 0:
            row[1:3] *= row[0] / given  # the script and the guard change P, I and D about equally
            source = "P only"
    return out, source


def flown(d: dict, m: Measured, log) -> list[dict]:
    """The stability margins of the gains that flew in a hover log, without a chirp: [{"axis", "pm": [low, high], "gm": [low, high], "verdict", "source"}].
    d and m: from calibrate() with this log.

    high: the model that the log corrected. low: this model with the errors that a hover log does not show (tune.robust_cases: a
    frame that bends near the frequency of the model or at twice this frequency, 5 ms more delay of the ESC), 0 if one of them is unstable.
    verdict: "good", "near" (only low is under a limit), "high" or "low" (other rate gains, all multiplied by the same factor,
    meet the limits: the gains are too high or too low), "wrong": a margin is too low, and one factor does not correct it, or
    "unknown": the log does not agree with the model well enough (MISFIT). source of the gains: "flight" (PID messages), "P only" (the log is slower than the
    rate loop: I and D are those of the parameters) or "parameters"."""
    vehicle = analyze(parse_spec(d))
    if vehicle.spec.heli is not None:
        raise LogError("the gains of a helicopter need a chirp")
    flight, _, _ = _flight(log, use_att=False, loop_hz=vehicle.spec.controller.loop_hz)
    t = flight["t"]
    logged, changed = noise._flown(logs.read(log, ("PARM",)), t[0], t[-1], (*noise.FILTERS, "ATC_RAT_", "ATC_ANG_", "Q_A_RAT_", "Q_A_ANG_"))
    if changed:
        raise LogError("the parameters of the controller changed in this flight")
    prefix = "Q_A_" if "Q_A_RAT_RLL_P" in logged else "ATC_"
    gains, source = _flown_gains(log, logged, prefix, t[0], t[-1])
    plant, dt, _ = _logged_plant(vehicle, logged, m.hover, float(np.median(np.diff(t))))
    target = [logged.get(f"{prefix}RAT_{axis}_FLTT", 0.0) for axis in ("RLL", "PIT", "YAW")]
    plant = plant.replace(ka=plant.ka * site_loop_gain(vehicle), fltt_hz=np.array(target, float) if min(target) > 0 else plant.fltt_hz,
                          flex_hz=np.full(3, m.bending_hz) if m.bending_hz else plant.flex_hz)
    z = tune._grid(dt)[1]
    respond = lambda p: sim.plant_response(sim.discretize(p, dt), z)
    response = respond(plant)

    def best(params):
        pm, gm, stable = tune.margins(sim.loop_gain(plant, params, response, z, dt))
        return pm * stable, gm * stable

    share = lambda pm, gm: np.minimum(pm / tune.PM_LIMIT, gm / tune.GM_LIMIT)
    (pm, gm), worst = best(gains), tune.worst_margins(plant, gains, respond(tune.robust_cases(plant, dt)), dt=dt)
    low_pm, low_gm = np.minimum(worst[0] * worst[2], pm), np.minimum(worst[1] * worst[2], gm)
    factors = np.geomspace(0.1, 10, 41)
    shares = np.array([share(*best(gains * np.array([k, k, k, 1.0, 1.0, 1.0]))) for k in factors])
    out = []
    for i, axis in enumerate(logs.AXES):
        if m.misfit is not None and m.misfit[i] > MISFIT and share(pm, gm)[i] > 0.3:  # an axis with almost no margin is not good in any case
            verdict = "unknown"
        elif share(pm, gm)[i] < 1:
            verdict = "wrong" if shares[:, i].max() < 1 else "high" if factors[shares[:, i].argmax()] < 1 else "low"
        else:
            verdict = "good" if share(low_pm, low_gm)[i] >= 1 else "near"
        out.append({"axis": axis, "pm": [float(low_pm[i]), float(pm[i])], "gm": [float(low_gm[i]), float(gm[i])], "verdict": verdict, "source": source})
    return out
