"""The position and altitude loops of ArduCopter 4.7 around the tuned attitude loop: their margins with the firmware gains.

The firmware shapes each lean target (ATC_INPUT_TC, with feedforward), so these loops are slow against the attitude loop and the
firmware gains fit most vehicles. A vehicle with very slow motors gets lower horizontal speed gains.
"""

import math

import numpy as np

from . import tune
from .physics import G, MassCase, Vehicle

# AC_PosControl.cpp, ArduCopter 4.7: the firmware defaults, and the filters and delays that this check uses
NE_POS_P, NE_VEL = 1.0, (2.0, 1.0, 0.25)  # PSC_NE_POS_P; PSC_NE_VEL_P, I, D
D_POS_P, D_VEL_P = 1.0, 5.0
VEL_HZ, ACC_HZ = 5.0, 20.0  # Hz, the filters of the speed and the acceleration errors
OUTPUT_DELAY, ESTIMATOR_DELAY = 0.012, 0.02  # s: loop and ESC; EKF speed
FACTORS = (1.0, 0.85, 0.7, 0.5, 0.35)
W = np.geomspace(0.05, 60, 2000)  # rad/s


def _margins(loop) -> tuple[float, float]:
    """Phase margin (deg) and gain margin (dB) of a loop that starts above gain 1."""
    size, phase = np.abs(loop), np.unwrap(np.angle(loop))
    down = np.flatnonzero((size[:-1] > 1) & (size[1:] <= 1))
    half = np.flatnonzero((phase[:-1] > -math.pi) & (phase[1:] <= -math.pi))
    return (min((180 + math.degrees(phase[k]) for k in down), default=180.0), min((-20 * math.log10(size[k]) for k in half), default=60.0))


def margins(vehicle: Vehicle, case: MassCase, values: dict, factor: float = 1.0) -> dict:
    """{loop name: (deg, dB)} at a mass case. values: the exported parameters of this case. factor: on the horizontal speed gains."""
    s, lag = 1j * W, lambda hz: 1 / (1 + 1j * W / (2 * math.pi * hz))
    # the lean follows its shaped target; the rate loop is second order, from the slower of roll and pitch
    bandwidth = min(values["ATC_RAT_RLL_P"] * case.ka[0], values["ATC_RAT_PIT_P"] * case.ka[1], 2 / case.tau_m)
    lean = np.exp(-s * OUTPUT_DELAY) / (1 + s * values.get("ATC_INPUT_TC", 0.15)) / (1 + s / bandwidth + s * s * case.tau_m / bandwidth)
    p, i, d = (factor * x for x in NE_VEL)
    speed = (p + i / s + d * s * lag(VEL_HZ)) * lag(VEL_HZ) * lean / s * np.exp(-s * ESTIMATOR_DELAY)
    acceleration = (values["PSC_D_ACC_P"] + values["PSC_D_ACC_I"] / s) * lag(ACC_HZ) * G / case.hover / (1 + s * case.tau_m) * np.exp(-s * OUTPUT_DELAY)
    climb = D_VEL_P * lag(VEL_HZ) * acceleration / (1 + acceleration) / s
    return {"horizontal speed": _margins(speed), "horizontal position": _margins(NE_POS_P * speed / (1 + speed) / s),
            "vertical speed": _margins(climb), "altitude": _margins(D_POS_P * climb / (1 + climb) / s)}


def gains(vehicle: Vehicle, low: dict, high: dict) -> tuple[dict, dict]:
    """({parameter: value} to export, {loop: lowest margins of the two mass cases}). No parameter when the firmware gains meet the limits."""
    for factor in FACTORS:
        both = [margins(vehicle, case, values, factor) for case, values in ((vehicle.min, low), (vehicle.max, high))]
        lowest = {name: tuple(min(b[name][k] for b in both) for k in (0, 1)) for name in both[0]}
        if all(pm >= tune.PM_LIMIT and gm >= tune.GM_LIMIT for name, (pm, gm) in lowest.items() if name.startswith("horizontal")):
            break
    names = ("PSC_NE_VEL_P", "PSC_NE_VEL_I", "PSC_NE_VEL_D")
    return ({} if factor == 1 else {name: float(f"{factor * x:.3g}") for name, x in zip(names, NE_VEL)}), lowest
