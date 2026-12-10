"""Correct the specification with the log of one hover flight.

The pilot hovers without payload and moves the roll, pitch and yaw sticks quickly from side to side.
The log gives the hover throttle and the response of the body rate to the mixer command on each axis.
These become the calibration fields of the specification: prop.thrust_max_n, motor.tau_s and mass.inertia_kgm2.
"""

import copy
from dataclasses import dataclass

import numpy as np

from . import logs, sim, tune
from .physics import G, Vehicle, analyze, effectiveness
from .spec import parse_spec

BAND = (0.5, 8.0)  # Hz: the stick movement is in this band
POINTS = 40
CYCLES = 12  # analysis window of a frequency
COHERENCE = 0.6
MIN_POINTS = 8  # frequencies with sufficient coherence on an axis
MIN_RATE_HZ = 90.0  # log rate
TAU_SCALES = np.geomspace(0.4, 2.5, 90)
LIMIT = (0.5, 2.0)  # a measured value over the model value outside this range is an error in the specification or the log


class LogError(ValueError):
    pass


@dataclass
class Measured:
    hover: float  # throttle
    ka: np.ndarray  # measured authority over the model authority: roll, pitch, yaw
    tau: float  # measured thrust time constant over the model value


def _flight(log) -> tuple:
    """RATE messages in flight, and the hover throttle."""
    messages = logs.read(log, ("RATE", "ATT"))
    if "RATE" not in messages:
        raise LogError("the log has no RATE messages. Use the .bin file from the SD card of the flight controller")
    rate = messages["RATE"]
    throttle, t = rate["AOut"], rate["t"]
    if not (throttle > 0.05).any():
        raise LogError("the log has no flight")
    hover_est = float(np.percentile(throttle[throttle > 0.05], 80))
    airborne = np.flatnonzero(throttle > 0.6 * hover_est)
    keep = (t > t[airborne[0]] + 4) & (t < t[airborne[-1]] - 1)  # not the takeoff and the landing
    if keep.sum() < 2 or np.ptp(t[keep]) < 15:
        raise LogError("the flight is too short: hover for 30 seconds or more, and move the sticks")
    flight = {name: x[keep] for name, x in rate.items()}
    hertz = 1 / np.median(np.diff(flight["t"]))
    if hertz < MIN_RATE_HZ:
        raise LogError(f"the log has only {hertz:.0f} samples each second. Load the ArduMorph parameter file (LOG_BITMASK) and fly again")
    level = flight["AOut"] > 0.6 * hover_est
    if not level.any():
        raise LogError("the flight is too short: hover for 30 seconds or more, and move the sticks")
    if "ATT" in messages:
        att = messages["ATT"]
        tilt = np.interp(flight["t"], att["t"], np.hypot(att["Roll"], att["Pitch"]))
        level = level & (tilt < max(5.0, np.percentile(tilt[level], 20)))
    return flight, float(np.median(flight["AOut"][level]))


def _response(target, command, rate, dt, freq):
    """Response of the body rate to the mixer command, and its coherence.

    The stick input (rate target) is the reference of the cross spectra: gyro noise and wind then give no bias in the closed loop.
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


def measure(vehicle: Vehicle, log) -> Measured:
    """Hover throttle, authority and thrust time constant of a vehicle without payload."""
    flight, hover = _flight(log)
    freq = np.geomspace(*BAND, POINTS)
    dt = float(np.median(np.diff(flight["t"])))
    grid = np.arange(flight["t"][0], flight["t"][-1], dt)
    at = lambda name: np.interp(grid, flight["t"], flight[name])

    plant = tune.axis_plants(vehicle, vehicle.min)
    many = sim.Plant.cat([plant.replace(tau_m=plant.tau_m * s, tau_z=plant.tau_z * s) for s in TAU_SCALES])
    model = sim.plant_response(sim.discretize(many), np.exp(2j * np.pi * freq * sim.DT)).u_gyro.reshape(len(TAU_SCALES), 3, -1)
    ka, error = np.empty((len(TAU_SCALES), 3)), np.empty((len(TAU_SCALES), 3))
    for axis, (name, fields) in enumerate(logs._RATE.items()):
        target, rate, command = (at(f) for f in fields)
        response, coherence = _response(np.radians(target), command, np.radians(rate), dt, freq)
        good = (coherence > COHERENCE) & np.isfinite(response)
        if good.sum() < MIN_POINTS:
            raise LogError(f"not sufficient {name} movement in the log. Move the {name} stick quickly from side to side, four times, and fly again")
        weight = coherence[good] / (1 - np.minimum(coherence[good], 0.99))
        weight /= weight.sum()
        ratio = np.log(response[good] / model[:, axis][:, good])  # real part: gain error, imaginary part: phase error
        gain = ratio.real @ weight
        ka[:, axis] = np.exp(gain)
        error[:, axis] = ((ratio.real - gain[:, None]) ** 2 + ratio.imag**2) @ weight
    best = int(np.argmin(error[:, :2].sum(1)))  # roll and pitch: yaw has the torque of the rotor inertia
    return Measured(hover, ka[best], float(TAU_SCALES[best]))


def calibrate(d: dict, log) -> tuple[dict, Measured]:
    """The specification dictionary d with the calibration fields from a log, and the measured values."""
    vehicle = analyze(parse_spec(d))
    if vehicle.spec.wings:
        raise LogError("the calibration is not available for a vehicle with a wing")
    m = measure(vehicle, log)
    out = copy.deepcopy(d)

    # thrust: the hover throttle of the model must be the measured value
    prop, spec = vehicle.prop, vehicle.spec
    up = effectiveness(spec, prop, vehicle.min.cg, vehicle.derate)[3]
    scale = vehicle.min.mass * G / float(up @ prop.thrust(m.hover * vehicle.factors[:, 3]))
    for name, value in (("hover throttle", scale), *zip(("roll response", "pitch response", "yaw response"), m.ka), ("motor time constant", m.tau)):
        if not LIMIT[0] <= value <= LIMIT[1]:
            raise LogError(f"the {name} in the log does not agree with the specification ({value:.2f} times the model). "
                           "Check the weight, the motor and the propeller, and use a log of a flight without payload")
    out["prop"]["thrust_max_n"] = float(f"{scale * prop.k_t * prop.omega(1.0) ** 2:.4g}")
    out["motor"]["tau_s"] = float(f"{m.tau * vehicle.min.tau_m:.4g}")
    case = analyze(parse_spec(out)).min
    # the authority errors that remain go into the inertia
    out["mass"]["inertia_kgm2"] = [float(f"{x:.4g}") for x in case.inertia * case.ka / (m.ka * vehicle.min.ka)]
    analyze(parse_spec(out))  # the errors of the calibration fields
    return out, m
