"""SITL validation: one standard test flight per vehicle, measurements and baselines."""

import json
import math
from pathlib import Path

import numpy as np
import torch

from . import baselines, export, logs, lua, quicktune, sim, sitl, tune
from .predict import GENTLE, Prediction


def test_flight(vehicle, values: dict, script: str | None, run_dir, crossover_hz, instance=0, speedup=8.0, adapter=False, plane=None) -> dict:
    """Fly with the payload: chirps and doublets. Drop the payload. Fly chirps and doublets again.

    crossover_hz: expected crossover of roll, pitch, yaw; it sets the chirp band.
    Returns the log path and the time marks (seconds since boot).
    """
    marks = {}

    def segment(name):
        case = vehicle.max if name == "max" else vehicle.min
        for axis, fc in enumerate(crossover_hz):
            f_start, f_stop = max(0.2, 0.15 * fc), min(100.0, 12 * fc)
            seconds = float(np.clip(12 / f_start, 20, 40))
            start = s.sim_time
            s.sysid(axis, chirp_magnitude(values, case, axis), f_start, f_stop, seconds)
            marks[f"chirp_{name}_{logs.AXES[axis]}"] = (start, s.sim_time, f_start, f_stop)
        start = s.sim_time
        s.doublets()
        marks[f"doublet_{name}"] = (start, s.sim_time)

    with sitl.Sitl(vehicle, run_dir, values, script, instance=instance, speedup=speedup, plane=plane) as s:
        if adapter:
            s.pump(3)
            s.set_params({"AMRF_OSC": 1e6})  # a chirp is an oscillation on purpose: the guard must not cut the gains
        s.takeoff(10)
        s.pump(15)  # the mass schedule settles
        segment("max")
        s.pump(4)  # steady hover before the drop
        marks["drop"] = s.sim_time
        start = peak = s.alt
        s.airframe.set_payload(0.0)
        for _ in range(24):
            s.pump(0.25)
            peak = max(peak, s.alt)
        marks["drop_climb_m"] = peak - start
        s.pump(14)
        segment("min")
        s.land()
        flight = {"log": str(s.log_path()), "marks": marks, "texts": s.texts}
    (Path(run_dir) / "flight.json").write_text(json.dumps(flight, indent=1))
    return flight


def chirp_magnitude(values: dict, case, axis: int) -> float:
    """SID_MAGNITUDE of a mixer chirp: 15 % of the hover authority, and a lean angle below about 9 deg at low frequency.

    A constant mixer offset m gives a lean angle of about m / (rate P * angle P) rad before the integrator acts.
    """
    name = export.AXES[axis]
    return min(0.15 * float(case.sat[axis]), 0.15 * values[f"ATC_RAT_{name}_P"] * values[f"ATC_ANG_{name}_P"])


def measure(flight: dict) -> dict:
    """Margins from the chirps, tracking from the doublets, recovery from the payload drop."""
    log, marks = flight["log"], flight["marks"]
    out = {"drop_climb_m": marks["drop_climb_m"]}
    for case in ("max", "min"):
        for axis in logs.AXES:
            start, end, f_start, f_stop = marks[f"chirp_{case}_{axis}"]
            data = logs.axis_data(log, axis, (start, end))
            try:
                pm, gm = logs.margins(logs.open_loop(data, (f_start, f_stop))[1])
            except logs.NoCrossover:  # crossover below the 0.2 Hz chirp floor: the result shows this axis as not measured
                pm = gm = math.nan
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


MODES = ("ardumorph", "fixed", "amc", "quicktune")


def run(prediction: Prediction, run_dir, mode="ardumorph", instance=0, plane=None) -> dict:
    """Fly one vehicle. plane: on ArduPlane as a motor-only QuadPlane tailsitter; the default is ArduPlane for a vehicle with a wing.

    mode: ardumorph (scheduled, with the Lua adapter), fixed (middle-mass set, adapter off),
    amc (ArduCopter defaults with the Methodic Configurator prop-size rules), quicktune (amc, then the firmware quicktune applet).
    """
    vehicle = prediction.vehicle
    values, script, rate_p = parameter_set(prediction, mode, run_dir, instance, plane)
    flight = test_flight(vehicle, values, script, Path(run_dir), crossover(vehicle, rate_p), instance, adapter=mode == "ardumorph", plane=plane)
    out = measure(flight)
    if mode == "ardumorph":
        out |= replica_error(prediction, flight)
    return out


def parameter_set(prediction: Prediction, mode: str, run_dir, instance=0, plane=None):
    """Parameters and script that fly in a mode of `run`, and the rate P of roll, pitch, yaw at maximum mass."""
    if mode not in MODES:
        raise ValueError(f"mode must be one of {MODES}")
    vehicle = prediction.vehicle
    values = dict(prediction.values)
    script = prediction.script
    if plane is not None and plane != (vehicle.spec.wing is not None):  # a firmware that is not the default of this vehicle
        script = lua.render(vehicle, prediction.low, prediction.high, GENTLE, plane=plane)
    rate_p = prediction.tuned["max"][:, 0]
    if mode != "ardumorph":
        mid = export.scheduled(vehicle, vehicle.at_payload(0.5), 0.5 * (prediction.tuned["min"] + prediction.tuned["max"]))
        values |= mid if mode == "fixed" else baselines.amc(vehicle)
        if mode == "quicktune":
            values |= quicktune.quicktune(vehicle, values, Path(run_dir) / "tune", instance)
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
    worst_db = worst_deg = worst_step = 0.0
    for case, mass_case in (("max", vehicle.max), ("min", vehicle.min)):
        plant = tune.axis_plants(vehicle, mass_case, delay=SITL_DELAY)
        for axis, name in enumerate(logs.AXES[:2]):
            data = logs.axis_data(flight["log"], name, flight["marks"][f"doublet_{case}"])
            target = torch.tensor(data.rate_target, dtype=torch.float32)[None]
            zero = torch.zeros_like(target)
            params = prediction.tuned[case][axis:axis + 1].clone()
            params[:, 5] = 1e-6  # no angle loop: the logged rate target already holds its output
            one = plant[axis:axis + 1]
            gyro = sim.rollout(one, sim.discretize(one), params, zero, target, zero, zero)[3][0].numpy()
            worst_step = max(worst_step, float(np.sqrt(np.mean((gyro - data.rate) ** 2)) / np.sqrt(np.mean(data.rate**2))))
        for axis, name in enumerate(logs.AXES):
            start, end, f_start, f_stop = flight["marks"][f"chirp_{case}_{name}"]
            freq, measured = logs.open_loop(logs.axis_data(flight["log"], name, (start, end)), (f_start, f_stop))
            z = torch.exp(1j * 2 * math.pi * torch.tensor(freq) * sim.DT).to(torch.complex128)
            one = plant[axis:axis + 1]
            model = sim.loop_gain(one, prediction.tuned[case][axis:axis + 1], sim.plant_response(sim.discretize(one), z), z)[0].numpy()
            near = (np.abs(model) > 0.5) & (np.abs(model) < 2)  # within 6 dB of crossover
            worst_db = max(worst_db, float(np.abs(20 * np.log10(np.abs(measured[near] / model[near]))).max()))
            worst_deg = max(worst_deg, float(np.abs(np.degrees(np.angle(measured[near] / model[near]))).max()))
    return {"replica_gain_error_db": worst_db, "replica_phase_error_deg": worst_deg, "replica_step_error": worst_step}


def adapter_flight(prediction: Prediction, run_dir, instance=0, speedup=8.0) -> dict:
    """Exercise the oscillation guard and the feel dial of the Lua adapter."""
    vehicle = prediction.vehicle
    values = prediction.values | {"RC8_OPTION": 300}
    out = {}
    with sitl.Sitl(vehicle, run_dir, values, prediction.script, payload=0.0, instance=instance, speedup=speedup) as s:
        s.rc[7] = 2000  # dial at the tuned end
        s.takeoff(10)
        s.pump(5)
        tuned = {n: s.get_param(n) for n in ("ATC_ANG_RLL_P", "ATC_ACC_R_MAX", "ATC_INPUT_TC", "ATC_RAT_RLL_P")}
        s.rc[7] = 1000  # gentle end
        s.pump(5)
        out["dial_angle_p"] = s.get_param("ATC_ANG_RLL_P") / tuned["ATC_ANG_RLL_P"]
        out["dial_accel"] = s.get_param("ATC_ACC_R_MAX") / tuned["ATC_ACC_R_MAX"]
        out["dial_input_tc"] = s.get_param("ATC_INPUT_TC") / tuned["ATC_INPUT_TC"]
        s.rc[7] = 2000
        s.pump(5)

        # a plant that is not the modelled one: 10 times less inertia, so 10 times the loop gain (20 dB)
        rates = []
        s.on_tick = lambda: rates.append(float(np.degrees(np.linalg.norm(s.airframe.omega))))
        s.airframe.inertia = s.airframe.inertia / 10
        s.airframe.inertia_inv = s.airframe.inertia_inv * 10
        for pwm in (1600, 1500):  # a small stick step starts the oscillation
            s.rc[0] = pwm
            s.pump(0.5)
        s.pump(12)
        out["guard_events"] = sum("oscillation" in t for t in s.texts)
        out["guard_rate_peak_deg_s"] = max(rates)
        out["guard_rate_end_deg_s"] = max(rates[-40:])  # last 2 s
        out["guard_roll_p_factor"] = s.get_param("ATC_RAT_RLL_P") / tuned["ATC_RAT_RLL_P"]
        s.land()
    return out


