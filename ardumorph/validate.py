"""SITL validation: one standard test flight per vehicle, measurements and baselines."""

import json
import math
from pathlib import Path

import numpy as np

from . import baselines, coupled, export, fixedwing, flight, logs, lua, quicktune, sim, sitl, tune
from .predict import GENTLE, Prediction


HOVER = 30.0  # s of steady hover before the chirps of each mass: the attitude error in the gust


def test_flight(vehicle, values: dict, script: str | None, run_dir, crossover_hz, instance=0, speedup=8.0, plane=None, rough=None) -> dict:
    """Fly with the payload: steady hover, chirps and doublets. Drop the payload. Fly the same again.

    crossover_hz: expected crossover of roll, pitch, yaw; it sets the chirp band. rough: sitl.Rough, a plant with noise and model errors.
    Returns the log path and the time marks (seconds since boot).
    """
    marks = {}

    def segment(name):
        case = vehicle.max if name == "max" else vehicle.min
        start = s.sim_time
        s.pump(HOVER)
        marks[f"hover_{name}"] = (start, s.sim_time)
        for axis, fc in enumerate(crossover_hz):
            f_start, f_stop, seconds = chirp_band(fc)
            start = s.sim_time
            s.sysid(axis, chirp_magnitude(values, case, axis), f_start, f_stop, seconds)
            marks[f"chirp_{name}_{logs.AXES[axis]}"] = (start, s.sim_time, f_start, f_stop)
            if s.lowest < 0.5:  # the firmware does not hold the altitude in a chirp
                raise RuntimeError(f"the vehicle was on the ground in the {logs.AXES[axis]} chirp")
        start = s.sim_time
        s.doublets()
        marks[f"doublet_{name}"] = (start, s.sim_time)
        if s.lowest < 0.5:
            raise RuntimeError("the vehicle was on the ground in the doublets or after the payload drop")

    with sitl.Sitl(vehicle, run_dir, values, script, instance=instance, speedup=speedup, plane=plane, rough=rough) as s:
        if script:
            s.pump(3)
            s.set_params({"AMRF_OSC": 1e6})  # a chirp is an oscillation on purpose: the guard must not cut the gains
        s.takeoff(30)  # m: a vehicle with a low thrust to weight sinks up to 10 m in a yaw chirp
        s.pump(15)  # the mass schedule settles
        segment("max")
        s.pump(4)  # steady hover before the drop
        drop_payload(s, marks)
        segment("min")
        s.land()
        flight = {"log": str(s.log_path()), "marks": marks, "texts": s.texts}
    (Path(run_dir) / "flight.json").write_text(json.dumps(flight, indent=1))
    return flight


def drop_payload(s: sitl.Sitl, marks: dict):
    """Drop the payload, mark the time and the climb in the 6 s after it, then wait for the mass schedule."""
    marks["drop"] = s.sim_time
    start = peak = s.alt
    s.airframe.set_payload(0.0)
    for _ in range(24):
        s.pump(0.25)
        peak = max(peak, s.alt)
    marks["drop_climb_m"] = float(peak - start)
    s.pump(14)


CHIRP_TIME = 60.0  # s


def chirp_band(fc: float):
    """Start and stop frequency (Hz) and duration (s) of a chirp for a loop with its crossover near fc (Hz).

    The analysis band starts at 1.5 times the start. The lowest gain margin can be on the low side, at 0.3 fc or less: a start at
    0.2 fc read 17 dB for 9.8 dB. With 0.1 fc, the gust hides one axis in four.
    """
    f_start = max(0.2, 0.15 * fc)
    return f_start, min(100.0, 12 * fc), CHIRP_TIME


def chirp_magnitude(values: dict, case, axis: int) -> float:
    """SID_MAGNITUDE of a mixer chirp: 30 % of the hover authority, and a lean angle below about 17 deg at low frequency.

    On yaw, 15 % is the limit above half throttle: near full thrust a yaw chirp lowers the lift. With 30 %, hexa15 at maximum
    mass came to the ground from 10 m. With 15 % on roll, a known loop of hexa15 read up to 3.9 deg off (tests/test_validate.py).
    A constant mixer offset m gives a lean angle of about m / (rate P * angle P) rad before the integrator acts.
    """
    name = export.AXES[axis]
    share = 0.3 if axis < 2 else min(0.3, 0.15 * max(1.0, (1 - case.hover) / case.hover))
    return min(share * float(case.sat[axis]), 0.3 * values[f"ATC_RAT_{name}_P"] * values[f"ATC_ANG_{name}_P"])


MIN_VALID = 0.95  # fraction of the chirp band with coherent bins. Calm SITL flights have all; a gust above the chirp leaves 0.8


def chirp_margins(data, band) -> tuple[float, float]:
    """Phase and gain margin of one chirp, or NaN (not measured) when noise hides part of the band.

    The lowest crossing of the bins that are left reads the margin low: a gust in the yaw of a coaxial frame gave
    21 deg against 65 deg with the same gains in calm air, and 59 deg with four times the chirp.
    """
    loop = logs.open_loop(data, band)[1]
    if np.isfinite(loop).mean() < MIN_VALID:
        return math.nan, math.nan
    try:
        return logs.margins(loop)
    except logs.NoCrossover:  # crossover below the 0.2 Hz chirp floor: the result shows this axis as not measured
        return math.nan, math.nan


def attitude_error(log, window) -> list:
    """RMS attitude error (deg) of roll, pitch and yaw in a time window of a Copter log."""
    att = logs.read(log, ["ATT"])["ATT"]
    w = (att["t"] >= window[0]) & (att["t"] <= window[1])
    errors = [att["Des" + name][w] - att[name][w] for name in ("Roll", "Pitch", "Yaw")]
    return [float(np.sqrt(np.mean(((e + 180) % 360 - 180) ** 2))) for e in errors]  # the yaw wraps at 360 deg


def measure(flight: dict) -> dict:
    """Attitude error in the hover, margins from the chirps, tracking from the doublets, recovery from the payload drop."""
    log, marks = flight["log"], flight["marks"]
    out = {"drop_climb_m": marks["drop_climb_m"]}
    for case in ("max", "min"):
        out[f"attitude_{case}"] = attitude_error(log, marks[f"hover_{case}"])
        for axis in logs.AXES:
            start, end, f_start, f_stop = marks[f"chirp_{case}_{axis}"]
            pm, gm = chirp_margins(logs.axis_data(log, axis, (start, end)), (f_start, f_stop))
            out[f"pm_{case}_{axis}"], out[f"gm_{case}_{axis}"] = pm, gm
        for axis in logs.AXES[:2]:
            track = logs.tracking(logs.axis_data(log, axis, marks[f"doublet_{case}"]))
            out[f"rate_error_{case}_{axis}"] = track["rate_error_rms_deg_s"] / track["rate_target_rms_deg_s"]
    drop = marks["drop"]
    around = [logs.axis_data(log, axis, (drop - 3, drop + 8)) for axis in logs.AXES]
    out["drop_settle_s"] = max(logs.settle_time(d, drop) for d in around)
    out["drop_rate_error_peak_deg_s"] = max(float(np.degrees(np.abs(d.rate_target - d.rate)[d.t > drop].max())) for d in around)
    adapter = logs.read(log, ["AMRF"]).get("AMRF")
    if adapter is not None:
        after = adapter["t"] > marks["drop"]
        done = adapter["t"][after][adapter["Lam"][after] < 0.1]
        out["lambda_before_drop"] = float(adapter["Lam"][~after][-1])
        out["lambda_settle_s"] = float(done[0] - marks["drop"]) if len(done) else math.inf
    return out


def crossover(vehicle, rate_p) -> list:
    """Rough crossover (Hz) of roll, pitch, yaw at maximum mass: rate P times authority."""
    return [float(p * ka) / (2 * math.pi) for p, ka in zip(rate_p, vehicle.max.ka)]


MODES = ("ardumorph", "fixed", "amc", "quicktune", "quicktune_min", "autotune", "autotune_min", "qt_at", "qt_at_min")


def run(prediction: Prediction, run_dir, mode="ardumorph", instance=0, plane=None, rough=None, flown=None) -> dict:
    """Fly one vehicle. plane: on ArduPlane as a motor-only QuadPlane tailsitter; the default is ArduPlane for a vehicle with a wing.

    mode: ardumorph (scheduled, with the Lua adapter), fixed (middle-mass set, adapter off),
    amc (ArduCopter defaults with the Methodic Configurator prop-size rules), quicktune and autotune (amc, then an in-flight tuner of the firmware at maximum mass; _min: at minimum mass).
    rough: sitl.Rough, a plant with noise and model errors (not for a motors-only tailsitter).
    flown: the vehicle that flies, when it is not the one of the prediction. A tune from a calibrated specification must fly on the vehicle
    of the first specification: rough adds its errors to that one.
    """
    vehicle = prediction.vehicle
    if vehicle.spec.wings:
        if mode != "ardumorph":
            raise ValueError("a vehicle with a wing flies in the ardumorph mode only: the baselines are ArduCopter parameter sets")
        if plane is not None:
            raise ValueError("a vehicle with a wing flies on ArduPlane: plane is not available")
        if prediction.speed is None:
            return measure_plane(prediction, plane_flight(prediction, run_dir, instance, rough=rough, flown=flown))
        if rough is not None or flown is not None:
            raise ValueError("a motors-only tailsitter flies this test with its own model only: rough and flown are not available")
        return measure_wing(prediction, wing_flight(prediction, run_dir, instance))
    values, script, rate_p = parameter_set(prediction, mode, run_dir, instance, plane, rough)
    flight = test_flight(flown or vehicle, values, script, Path(run_dir), crossover(vehicle, rate_p), instance, plane=plane, rough=rough)
    out = measure(flight)
    if mode == "ardumorph" and flown is None:
        out |= replica_error(prediction, flight)
    return out


def parameter_set(prediction: Prediction, mode: str, run_dir, instance=0, plane=None, rough=None):
    """Parameters and script that fly in a mode of `run`, and the rate P of roll, pitch, yaw at maximum mass."""
    if mode not in MODES:
        raise ValueError(f"mode must be one of {MODES}")
    vehicle = prediction.vehicle
    values = dict(prediction.values)
    script = prediction.script
    if plane is not None and plane != bool(vehicle.spec.wings):  # a firmware that is not the default of this vehicle
        script = lua.render(vehicle, prediction.low, prediction.high, GENTLE, plane=plane)
    rate_p = prediction.tuned["max"][:, 0]
    if mode != "ardumorph":
        mid = export.scheduled(vehicle, vehicle.at_payload(0.5), 0.5 * (prediction.tuned["min"] + prediction.tuned["max"]))
        values |= mid if mode == "fixed" else baselines.amc(vehicle)
        if mode.startswith(("quicktune", "autotune", "qt_at")):
            values["INS_HNTCH_ENABLE"] = 1  # the Methodic Configurator sets the notch before the in-flight tune: here it has the ArduMorph values
            # qt_at: the Methodic Configurator sequence, QuickTune and then AutoTune from the QuickTune gains
            tuners = {"quicktune": [quicktune.quicktune], "autotune": [quicktune.autotune],
                      "qt_at": [quicktune.quicktune, quicktune.autotune]}[mode.removesuffix("_min")]
            for i, tuner in enumerate(tuners):
                values |= tuner(vehicle, values, Path(run_dir) / f"tune{i or ''}", instance, 0.0 if mode.endswith("_min") else None, rough)
        rate_p = [values[f"ATC_RAT_{axis}_P"] for axis in export.AXES]  # the chirp band follows the gains that fly
        # a custom frame needs the mixer part of the script in every mode
        script = lua.mixer_only(script) if vehicle.spec.frame_class is None else None
    if script is None:
        values.pop("SCR_ENABLE"), values.pop("SCR_HEAP_SIZE")
    return values, script, rate_p


SITL_DELAY = 0.0005  # s: the plant applies a command about half a physics frame after the controller computed it


def replica_error(prediction: Prediction, flight: dict) -> dict:
    """The firmware against sim.py with the same gains.

    Frequency: largest difference near crossover between the measured open-loop response and sim.loop_gain (dB and deg).
    Time: the rate loop of sim.rollout driven by the logged rate target of the doublets; RMS difference of the gyro rate
    as a fraction of the RMS rate.
    """
    vehicle = prediction.vehicle
    dt = vehicle.dt  # the rate loop of the firmware; with controller.fast_rate the log is slower (SCHED_LOOP_RATE)
    worst_step, errors = 0.0, []
    for case, mass_case in (("max", vehicle.max), ("min", vehicle.min)):
        plant = tune.axis_plants(vehicle, mass_case, delay=SITL_DELAY)
        flown = "min" if vehicle.spec.heli is not None else case  # the adapter holds a helicopter at lambda = 0: minimum-mass gains
        for axis, name in enumerate(logs.AXES[:2]):
            data = logs.axis_data(flight["log"], name, flight["marks"][f"doublet_{case}"])
            grid = np.arange(data.t[0], data.t[-1] + 0.5 * dt, dt)  # the log of a slower rate is held on the steps of the loop
            slow = abs(np.median(np.diff(data.t)) - dt) > 0.05 * dt
            target = (np.interp(grid, data.t, data.rate_target) if slow else data.rate_target)[None]
            zero = np.zeros_like(target)
            params = prediction.tuned[flown][axis:axis + 1].copy()
            params[:, 5] = 1e-6  # no angle loop: the logged rate target already holds its output
            one = plant[axis:axis + 1]
            gyro = sim.rollout(one, sim.discretize(one, dt), params, zero, target, zero, zero, dt=dt)[3][0]
            gyro = np.interp(data.t, grid, gyro) if slow else gyro
            worst_step = max(worst_step, float(np.sqrt(np.mean((gyro - data.rate) ** 2)) / np.sqrt(np.mean(data.rate**2))))
        for axis, name in enumerate(logs.AXES):
            start, end, f_start, f_stop = flight["marks"][f"chirp_{case}_{name}"]
            freq, measured = logs.open_loop(logs.axis_data(flight["log"], name, (start, end)), (f_start, f_stop))
            z = np.exp(2j * math.pi * freq * dt)
            one = plant[axis:axis + 1]
            model = sim.loop_gain(one, prediction.tuned[flown][axis:axis + 1], sim.plant_response(sim.discretize(one, dt), z), z, dt)[0]
            near = (np.abs(model) > 0.5) & (np.abs(model) < 2)  # within 6 dB of crossover
            errors.append((measured / model)[near & np.isfinite(measured)])
    ratio = np.concatenate(errors)
    worst_db, worst_deg = (float(np.abs(x).max()) if len(ratio) else math.nan for x in (20 * np.log10(np.abs(ratio)), np.degrees(np.angle(ratio))))
    return {"replica_gain_error_db": worst_db, "replica_phase_error_deg": worst_deg, "replica_step_error": worst_step}


# --- vehicles with a wing ---------------------------------------------------

CHIRP_RATE = math.radians(20.0)  # rad/s: largest body rate of a chirp at airspeed
STALL_CHIRP = 0.25  # factor on CHIRP_RATE for a pitch chirp at the schedule point just above the stall. A larger motion moves the wing
# into the stall: the same loop measured 16, 39 and 45 deg of phase margin at peak rates of 65, 26 and 7 deg/s
# (pilot vehicle wing70_quad6.2, maximum mass).
TILT_TOLERANCE = math.radians(1.5)  # a schedule point is flown if the tilt is this near to its trim tilt
ALTITUDE = 60.0  # m
TRANSITION_TIME = 30.0  # s recorded after the mode change of a transition test


def _wing_cases(prediction):
    """Mass cases in flight order: name, index in SpeedPoint, physics.MassCase, payload (kg), schedule points to fly."""
    vehicle, speed = prediction.vehicle, prediction.speed
    above = prediction.above_stall if prediction.above_stall is not None else len(speed) // 2
    span = vehicle.spec.mass_max - vehicle.spec.mass_min
    return [("max", 1, vehicle.max, span, sorted({0, above})), ("min", 0, vehicle.min, 0.0, sorted({0, above, len(speed) - 1}))]


def _flown_tilt(prediction, trim) -> float:
    """The tilt (rad) at which wing_flight flies a schedule point. QHOVER stops at ATC_ANGLE_MAX, below the cruise tilt of an upright wing."""
    return min(-trim.pitch, math.radians(prediction.values["ATC_ANGLE_MAX"] - 1.0))


def _point_model(prediction, case, trim, gains):
    """Coupled plant at a trim with gains [3, 6]: the plants, the plant of each loop with the other loops closed, the loop gains on tune.Z."""
    plant = coupled.point_plants(prediction.vehicle, case, trim)
    pos_p = float(prediction.values.get("Q_P_D_POS_P", flight.POS_P))
    vel_p = float(prediction.values.get("Q_P_D_VEL_P", flight.VEL_P))
    dt = prediction.vehicle.dt  # the loop rate of the firmware
    z = tune._grid(dt)[1]
    hold = [flight.altitude_hold(prediction.vehicle, trim, pos_p=pos_p, vel_p=vel_p)]
    eff = coupled.effective(coupled.coupled(plant, hold, z, dt=dt), plant, gains, z, dt=dt)
    return plant, eff, sim.loop_gain(plant, gains, eff, z, dt=dt)


def wing_flight(prediction: Prediction, run_dir, instance=0, speedup=8.0) -> dict:
    """Fly a vehicle with a wing in QHOVER with the adapter: hover and one airspeed with the payload, the payload drop in hover,
    then hover and two airspeeds without the payload. A SYSID mixer chirp on each axis at each point.

    A schedule point is flown at its trim tilt: the pitch stick moves until the vehicle has this tilt, or 1 deg less than the
    largest tilt of QHOVER. The margins of the model are for the airspeed that the vehicle had.
    """
    vehicle, speed = prediction.vehicle, prediction.speed
    cases = _wing_cases(prediction)
    points, chirps, transits, marks = [], [], [], {}
    with sitl.Sitl(vehicle, run_dir, prediction.values, prediction.script, instance=instance, speedup=speedup) as s:
        a = s.airframe
        tilt = lambda: -math.asin(max(-1.0, min(1.0, 2 * (a.quat[0] * a.quat[2] - a.quat[3] * a.quat[1]))))
        ground_speed = lambda: float(np.linalg.norm(a.vel[:2]))
        s.pump(3)
        s.set_params({"AMRF_OSC": 1e6})  # a chirp is an oscillation on purpose: the guard must not cut the gains
        s.takeoff(ALTITUDE)
        s.pump(15)  # the mass schedule settles in hover
        for name, m, case, payload, indexes in cases:
            if name == "min" and cases[0][3] > 0:
                s.on_tick = None
                s.rc[1] = 1500
                s.pump(until=lambda: ground_speed() < 2.5, timeout=90)  # QHOVER does not hold the position: one vehicle had a steady speed of 1.6 m/s in hover
                s.pump(8)
                drop_payload(s, marks)
            for k in indexes:
                trim = speed[k].trims[m]
                target = _flown_tilt(prediction, trim)
                state = {"stick": float(s.rc[1])}

                def hold():
                    state["stick"] = float(np.clip(state["stick"] - 0.2 * math.degrees(target - tilt()), 1000, 1500))
                    s.rc[1] = int(state["stick"])

                s.on_tick = hold if k else None
                s.rc[1] = s.rc[1] if k else 1500
                start = s.sim_time
                s.pump(15)
                transits.append({"mass": name, "point": k, "window": (start, s.sim_time)})
                point = {"mass": name, "point": k, "target_airspeed": float(trim.airspeed), "target_tilt_deg": float(math.degrees(target)),
                         "airspeed": ground_speed(), "tilt_deg": math.degrees(tilt()), "reached": bool(abs(target - tilt()) <= TILT_TOLERANCE)}
                points.append(point)
                if not point["reached"]:
                    continue
                gains_at = speed[k].high if m else speed[k].low
                plant, eff, loop = _point_model(prediction, case, trim, speed[k].params[m])
                for axis, axis_name in enumerate(export.AXES):
                    p_gain, ang_p = gains_at[f"ATC_RAT_{axis_name}_P"], gains_at[f"ATC_ANG_{axis_name}_P"]
                    fc = p_gain * float(plant.ka[axis]) / (2 * math.pi)
                    f_start, f_stop, seconds = chirp_band(fc)
                    magnitude = min(0.15 * float(plant.sat[axis]), 0.15 * p_gain * ang_p)
                    if k:  # at airspeed: a chirp that keeps the body rate below CHIRP_RATE in the model
                        rate = CHIRP_RATE * (STALL_CHIRP if axis == 1 and k == prediction.above_stall else 1.0)
                        magnitude = min(magnitude, rate / float(np.abs(eff.u_gyro[axis] / (1 + loop[axis])).max()))
                    start = s.sim_time
                    s.sysid(axis, magnitude, f_start, f_stop, seconds)
                    chirps.append({"mass": name, "point": k, "axis": logs.AXES[axis], "window": (start, s.sim_time), "chirp": (f_start, f_stop),
                                   "magnitude": float(magnitude), "airspeed": 0.5 * (point["airspeed"] + ground_speed()), "tilt_deg": math.degrees(tilt())})
        s.on_tick = None
        s.rc[1] = 1500
        s.pump(until=lambda: ground_speed() < 2.5, timeout=90)
        s.pump(5)
        transitions = fly_transitions(s, prediction)
        s.pump(8)
        crashed = s.lowest < 2.0
        s.land()
        flown = {"log": str(s.log_path()), "crashed": crashed, "points": points, "chirps": chirps, "transits": transits, "marks": marks,
                 "transitions": transitions, "texts": s.texts}
    (Path(run_dir) / "flight.json").write_text(json.dumps(flown, indent=1))
    return flown


def fly_transitions(s, prediction: Prediction) -> list:
    """QHOVER to FBWB and back, with the sticks centred, as a pilot flies them. FBWB holds the altitude (TECS) and flies the airspeed of
    the throttle stick (centre: AIRSPEED_CRUISE = the cruise airspeed of the specification). QHOVER holds the altitude.
    The altitude is plant truth, against the altitude at the mode change."""
    a = s.airframe  # the airspeed limits are the exported AIRSPEED_MIN, AIRSPEED_CRUISE and AIRSPEED_MAX
    s.rc[1] = s.rc[2] = 1500
    out = []
    for mode in ("FBWB", "QHOVER"):
        start, messages, track = s.alt, len(s.texts), []
        s.on_tick = lambda: track.append((s.sim_time, s.alt, float(np.linalg.norm(a.vel))))
        s.mode(mode)
        s.pump(TRANSITION_TIME)
        s.on_tick = None
        t, alt, speed = np.array(track).T
        out.append({"to": mode, "alt_start_m": float(start), "loss_m": float(start - alt.min()), "gain_m": float(alt.max() - start),
                    "change_end_m": float(alt[-1] - start), "time_lowest_s": float(t[alt.argmin()] - t[0]), "speed_end_ms": float(speed[-1]),
                    "messages": [m for m in s.texts[messages:] if "ransition" in m]})
    return out


def measure_wing(prediction: Prediction, flown: dict) -> dict:
    """Margins of each chirp of wing_flight, with what explains them: the model margin at the flown airspeed,
    the airspeed and mass factor of the script, the peak body rate and the lost log rows."""
    vehicle, speed, log = prediction.vehicle, prediction.speed, flown["log"]
    spec = vehicle.spec
    by_name = {name: (m, case, payload) for name, m, case, payload, _ in _wing_cases(prediction)}
    adapter = logs.read(log, ["AMRF"])["AMRF"]
    sensors = [p.sensor for p in speed]
    chirps = []
    for c in flown["chirps"]:
        m, case, payload = by_name[c["mass"]]
        axis, k = logs.AXES.index(c["axis"]), c["point"]
        data = logs.axis_data(log, c["axis"], c["window"])
        dt = np.diff(data.t)
        row = {key: c[key] for key in ("mass", "point", "axis", "airspeed", "tilt_deg", "magnitude")}
        row["lost_rows"] = float((dt[dt > 1.5 * np.median(dt)] - np.median(dt)).sum() / (c["window"][1] - c["window"][0]))
        row["rate_peak_deg_s"] = float(np.degrees(np.abs(data.rate).max()))
        row["pm"], row["gm"] = chirp_margins(data, c["chirp"])
        w = (adapter["t"] > c["window"][0]) & (adapter["t"] < c["window"][1])
        row["script_mass_factor"], row["script_airspeed"] = float(adapter["Lam"][w].mean()), float(adapter["Spd"][w].mean())
        # the gains that the script used: its interpolation on airspeed and mass
        lam = row["script_mass_factor"]
        x = row["script_airspeed"] / math.sqrt(1 + lam * (spec.mass_max / spec.mass_min - 1))
        j = int(np.clip(np.searchsorted(sensors, x) - 1, 0, len(sensors) - 2))
        f = float(np.clip((x - sensors[j]) / (sensors[j + 1] - sensors[j]), 0, 1))
        at = lambda q: (1 - f) * speed[j].params[q] + f * speed[j + 1].params[q]
        gains = (1 - lam) * at(0) + lam * at(1)
        trim = flight.trim(vehicle, c["airspeed"], payload, speed[k].trims[m])
        loop = _point_model(prediction, case, trim, gains)[2][axis]
        row["model_pm"], row["model_gm"] = (float(v[0]) for v in tune.margins(loop[None])[:2])
        name = ("hover" if k == 0 else f"{speed[k].trims[m].airspeed:.1f} m/s") + (", maximum mass" if m else ", minimum mass")
        row["design_pm"], row["design_gm"] = (float(v[axis]) for v in prediction.checks[name])
        chirps.append(row)
    measured = {key: [c[key] for c in chirps if c[key] == c[key]] for key in ("pm", "gm")}
    # the change of airspeed to a point: a point above the stall is on the other side of the stall from hover
    rate = logs.read(log, ["RATE"])["RATE"]
    for p, transit in zip(flown["points"], flown.get("transits", [])):
        w = (rate["t"] >= transit["window"][0]) & (rate["t"] <= transit["window"][1])
        p["transit_rate_peak_deg_s"] = float(max(np.abs(rate[key][w]).max() for key in ("R", "P", "Y"))) if w.any() else math.nan
    out = {"chirps": chirps, "points": flown["points"],
           "points_not_reached": sum(not p["reached"] for p in flown["points"]),
           "crashed": flown.get("crashed", False),
           "axes_not_measured": sum(c["pm"] != c["pm"] or c["gm"] != c["gm"] for c in chirps),
           "pm_min": min(measured["pm"], default=math.nan), "gm_min": min(measured["gm"], default=math.nan)}
    if "drop_climb_m" in flown["marks"]:
        out["drop_climb_m"] = flown["marks"]["drop_climb_m"]
    out["transitions"] = flown.get("transitions", [])
    return out


SURFACE_CHIRP = (0.1, 20.0, 3.0, 120.0)  # start and stop frequency (Hz), amplitude (deg) and time (s) on the control surfaces


def cruise_chirps(s, vehicle) -> list:
    """Chirps on the roll and pitch surface commands in CRUISE (SID_AXIS 22 and 23). CRUISE holds the altitude and the airspeed."""
    s.rc[1] = s.rc[2] = 1500
    s.mode("CRUISE")
    s.pump(20.0)
    start, stop, magnitude, seconds = SURFACE_CHIRP
    stop = min(stop, 0.4 / vehicle.dt)
    out = []
    for axis in (0, 1):
        begin, track = s.sim_time, []
        s.on_tick = lambda: track.append(float(np.linalg.norm(s.airframe.vel)))
        s.sysid(axis, magnitude, start, stop, seconds, surfaces=True)
        s.on_tick = None
        out.append({"axis": logs.AXES[axis], "window": (begin, s.sim_time), "chirp": (start, stop), "airspeed": float(np.mean(track))})
        s.pump(5.0)
    return out


def hover_chirps(s, prediction: Prediction) -> list:
    """A chirp on the roll, pitch and yaw outputs in QHOVER, at the mass that flies. The control surfaces of a tailsitter move with these outputs too."""
    heavy = s.payload > 0.5 * (prediction.vehicle.spec.mass_max - prediction.vehicle.spec.mass_min)
    case, gains = (prediction.vehicle.max, prediction.high) if heavy else (prediction.vehicle.min, prediction.low)
    out = []
    for axis, name in enumerate(export.AXES):
        f_start, f_stop, seconds = chirp_band(gains[f"ATC_RAT_{name}_P"] * float(case.ka[axis]) / (2 * math.pi))
        begin = s.sim_time
        s.sysid(axis, chirp_magnitude(gains, case, axis), f_start, f_stop, seconds)
        out.append({"axis": logs.AXES[axis], "window": (begin, s.sim_time), "chirp": (f_start, f_stop)})
    return out


def plane_flight(prediction: Prediction, run_dir, instance=0, speedup=8.0, transitions: bool = True, payload: float | None = None, rough=None,
                 flown=None) -> dict:
    """Fly a fixed-wing plane, flying wing, QuadPlane, tiltrotor, or control-surface tailsitter on ArduPlane. rough, flown: as in run."""
    vehicle = flown or prediction.vehicle
    marks, trans, chirps, hover = {}, [], [], []
    crashed = False
    cruise_alt = cruise_speed = 0.0
    with sitl.Sitl(vehicle, run_dir, prediction.values, prediction.script or None, payload=payload, instance=instance, speedup=speedup, rough=rough) as s:
        if prediction.script:
            s.pump(3)
            s.set_params({"AMRF_OSC": 1e6})
        if s.is_pure_plane:
            s.takeoff(40.0)
            s.pump(6.0)
            start = s.sim_time
            s.doublets(step=250, seconds=2.0)
            marks["doublet_cruise"] = (start, s.sim_time)
            s.pump(4.0)
            crashed = s.lowest < 2.0  # also when it touched the ground and climbed again
            cruise_alt = float(s.alt)
            cruise_speed = float(np.linalg.norm(s.airframe.vel))
            if not crashed:
                chirps = cruise_chirps(s, vehicle)
                crashed = s.lowest < 2.0
        else:
            s.takeoff(ALTITUDE)
            s.pump(8.0)
            start = s.sim_time
            s.doublets(step=200, seconds=1.5)
            marks["doublet_hover"] = (start, s.sim_time)
            s.pump(15.0)  # with the 8 s above, the mass schedule settles
            hover = hover_chirps(s, prediction)
            s.pump(4.0)
            crashed = s.lowest < 2.0
            if transitions and not crashed:
                s.rc[1] = s.rc[2] = 1500
                for mode in ("FBWB", "QHOVER"):
                    alt0, msg0, track = s.alt, len(s.texts), []
                    s.on_tick = lambda: track.append((s.sim_time, s.alt, float(np.linalg.norm(s.airframe.vel))))
                    s.mode(mode)
                    s.pump(TRANSITION_TIME)
                    s.on_tick = None
                    t, alt, spd = np.array(track).T
                    trans.append({
                        "to": mode, "alt_start_m": float(alt0), "loss_m": float(alt0 - alt.min()),
                        "gain_m": float(alt.max() - alt0), "change_end_m": float(alt[-1] - alt0),
                        "time_lowest_s": float(t[alt.argmin()] - t[0]), "speed_end_ms": float(spd[-1]),
                        "messages": [m for m in s.texts[msg0:] if "ransition" in m],
                    })
                    if mode == "FBWB":
                        cruise_alt = float(s.alt)
                        cruise_speed = float(np.linalg.norm(s.airframe.vel))
                        if s.alt >= 5.0:
                            start = s.sim_time
                            s.doublets(step=250, seconds=2.0)
                            marks["doublet_cruise"] = (start, s.sim_time)
                            s.pump(3.0)
                            chirps = cruise_chirps(s, vehicle)
                crashed = s.lowest < 2.0
        s.land()
        flown = {
            "log": str(s.log_path()), "marks": marks, "transitions": trans, "chirps": chirps, "hover_chirps": hover,
            "payload_kg": s.payload, "crashed": bool(crashed), "cruise_alt_m": cruise_alt, "cruise_speed_ms": cruise_speed, "texts": s.texts,
        }
    (Path(run_dir) / "flight.json").write_text(json.dumps(flown, indent=1))
    return flown


def measure_plane(prediction: Prediction, flown: dict) -> dict:
    """Attitude tracking RMS (deg), forward-flight margins and transition metrics from plane_flight."""
    att = logs.read(flown["log"], ["ATT"]).get("ATT")
    out = {
        "crashed": flown["crashed"],
        "payload_kg": flown["payload_kg"],  # the margins and the transitions are those of this payload only
        "cruise_alt_m": flown["cruise_alt_m"],
        "cruise_speed_ms": flown["cruise_speed_ms"],
        "transitions": flown.get("transitions", []),
    }
    if att is not None and len(att["t"]) > 0:
        for seg in ("hover", "cruise"):
            key = f"doublet_{seg}"
            if key in flown["marks"]:
                t0, t1 = flown["marks"][key]
                w = (att["t"] >= t0) & (att["t"] <= t1)
                if w.any():
                    out[f"roll_err_rms_{seg}_deg"] = float(np.sqrt(np.mean((att["DesRoll"][w] - att["Roll"][w]) ** 2)))
                    out[f"pitch_err_rms_{seg}_deg"] = float(np.sqrt(np.mean((att["DesPitch"][w] - att["Pitch"][w]) ** 2)))
    for c in flown.get("hover_chirps", []):
        out[f"hover_pm_{c['axis']}"], out[f"hover_gm_{c['axis']}"] = chirp_margins(logs.axis_data(flown["log"], c["axis"], c["window"]), c["chirp"])
    for c in flown.get("chirps", []):
        i = logs.AXES.index(c["axis"])
        margins = chirp_margins(logs.surface_data(flown["log"], c["axis"], c["window"]), c["chirp"])
        model = fixedwing.loop(prediction, flown["payload_kg"], c["airspeed"])[1][i]
        out[f"cruise_pm_{c['axis']}"], out[f"cruise_gm_{c['axis']}"] = margins
        out[f"cruise_model_pm_{c['axis']}"], out[f"cruise_model_gm_{c['axis']}"] = (float(v[0]) for v in tune.margins(model[None])[:2])
    return out
