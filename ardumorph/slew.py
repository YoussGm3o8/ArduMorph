"""The firmware slew limiter (libraries/Filter/SlewLimiter.cpp) and ATC_RAT_x_SMAX.

The firmware measures the slew rate of the P + D output of the rate controller. It reduces P and D (Dmod) when that rate stays above SMAX.
SMAX is the slew rate of the tuned loop in hard flying, times SMAX_MARGIN: Dmod stays 1 in normal and aggressive flying and drops
only when an oscillation grows. The integrator and the feedforward are not in the firmware measure. Here the whole command is the
measure: a little more than the firmware sees, so SMAX is a little high.
"""

import math

import numpy as np

from . import sim, tune

WINDOW = 0.3  # s, hold of the peak slew rate (WINDOW_MS)
TAU = 1.0  # s, decay of the peak slew rate (srtau)
CUTOFF_HZ = 25.0  # low-pass on the derivative
SMAX_MARGIN = 2.5
SMAX_RANGE = (10.0, 200.0)  # 1/s: the firmware range ends at 200; a lower limit would drop Dmod on noise and gusts
ANGLE_DEMAND = math.radians(30.0)  # full stick: ATC_ANGLE_MAX default
SECONDS = 3.0


def slew_rate(u, dt: float = sim.DT):
    """The slew-rate estimate of SlewLimiter::modifier (_output_slew_rate) for a signal u [B, T]. Returns [B, T]."""
    alpha = dt / (dt + 1 / (2 * math.pi * CUTOFF_HZ))
    decay = min(dt, TAU) / TAU
    attack = min(2 * decay, 1.0)
    hold = round(WINDOW / dt)
    b, steps = u.shape
    last, filtered, out = u[:, 0], np.zeros(b), np.empty((b, steps))
    peak = np.zeros((2, b))  # positive, negative
    age = np.zeros((2, b))  # steps since the peak
    estimate = np.zeros(b)
    for k in range(steps):
        filtered = filtered + alpha * ((u[:, k] - last) / dt - filtered)
        last = u[:, k]
        for i, rate in enumerate((filtered, -filtered)):
            new = rate > peak[i]
            peak[i] = np.where(new, rate, np.where(age[i] > hold, peak[i] * (1 - decay), peak[i]))
            age[i] = np.where(new, 0, age[i] + 1)
        raw = 0.5 * (peak[0] + peak[1])
        estimate = np.minimum((1 - attack) * estimate + attack * raw, raw)
        out[:, k] = estimate
    return out


def hard_flying(p, params, dt: float = sim.DT, seed: int = 0):
    """Highest slew rate [B] of the command (1/s) in a full-stick reversal with a gust and gyro noise. params: [B, 6]."""
    steps = int(SECONDS / dt)
    t = np.arange(steps) * dt
    demand = ANGLE_DEMAND * np.where(t < 1.0, 1.0, -1.0) * (t > 0.05)
    shaped_angle, shaped_rate = sim.shape(p, np.broadcast_to(demand, (len(p), steps)), dt)
    gust = (tune.GUST * p.sat * p.ka)[:, None] * ((t > 1.5) & (t < 2.0))
    noise = np.random.default_rng(seed).normal(0.0, tune.GYRO_NOISE, (len(p), steps))
    command = sim.rollout(p, sim.discretize(p, dt), params, shaped_angle, shaped_rate, gust, noise, dt)[2]
    return slew_rate(command, dt).max(1)


def smax(vehicle, tuned_min, tuned_max, faster=1.0) -> dict:
    """ATC_RAT_x_SMAX of the three axes. tuned_min, tuned_max: [3, 6] rate P, I, D, FLTD, FLTE, angle P at the two mass cases, in hover.
    faster: [3], the highest rate gains of an airspeed schedule over those of the hover. The firmware has one limit for all airspeeds."""
    plants = tune.Plant.cat([tune.axis_plants(vehicle, c) for c in (vehicle.min, vehicle.max)])
    rate = hard_flying(plants, np.concatenate([tuned_min, tuned_max]), vehicle.dt)
    worst = np.maximum(rate[:3], rate[3:]) * faster  # one value for both masses
    return {f"ATC_RAT_{axis}_SMAX": float(f"{np.clip(SMAX_MARGIN * x, *SMAX_RANGE):.4g}") for axis, x in zip(("RLL", "PIT", "YAW"), worst)}
