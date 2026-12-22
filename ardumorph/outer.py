"""The position and altitude loops of ArduCopter 4.7 around the tuned attitude loop: their margins with the firmware gains.

A check only: the parameter file keeps the firmware gains. Lower PSC_NE_VEL_* with the same PSC_NE_POS_P take margin from the position loop.
"""

import math

import numpy as np

from .flight import POS_P as D_POS_P, THROTTLE_FILTER_HZ, VEL_P as D_VEL_P
from .physics import G, MassCase, Vehicle

# AC_PosControl.cpp, ArduCopter 4.7: the firmware defaults, and the filters and delays that this check uses
NE_POS_P, NE_VEL = 1.0, (2.0, 1.0, 0.25)  # PSC_NE_POS_P; PSC_NE_VEL_P, I, D
VEL_HZ, ACC_HZ = 5.0, 20.0  # Hz, the filters of the speed and the acceleration errors
OUTPUT_DELAY, ESTIMATOR_DELAY = 0.012, 0.02  # s: loop and ESC; EKF speed
W = np.geomspace(0.05, 60, 2000)  # rad/s


def _margins(loop) -> tuple[float, float]:
    """Phase margin (deg) and gain margin (dB) of a loop that starts above gain 1."""
    size, phase = np.abs(loop), np.unwrap(np.angle(loop))
    down = np.flatnonzero((size[:-1] > 1) & (size[1:] <= 1))
    half = np.flatnonzero((phase[:-1] > -math.pi) & (phase[1:] <= -math.pi))
    return (min((180 + math.degrees(phase[k]) for k in down), default=180.0), min((-20 * math.log10(size[k]) for k in half), default=60.0))


def margins(case: MassCase, values: dict) -> dict:
    """{loop name: (deg, dB)} at a mass case. values: the exported parameters of this case."""
    s, lag = 1j * W, lambda hz: 1 / (1 + 1j * W / (2 * math.pi * hz))
    # the lean follows its shaped target; the rate loop is second order, from the slower of roll and pitch
    bandwidth = min(values["ATC_RAT_RLL_P"] * case.ka[0], values["ATC_RAT_PIT_P"] * case.ka[1], 2 / case.tau_m)
    lean = np.exp(-s * OUTPUT_DELAY) / (1 + s * values.get("ATC_INPUT_TC", 0.15)) / (1 + s / bandwidth + s * s * case.tau_m / bandwidth)
    p, i, d = NE_VEL
    speed = (p + i / s + d * s * lag(VEL_HZ)) * lag(VEL_HZ) * lean / s * np.exp(-s * ESTIMATOR_DELAY)
    acceleration = (values["PSC_D_ACC_P"] + values["PSC_D_ACC_I"] / s) * lag(ACC_HZ) * lag(THROTTLE_FILTER_HZ)
    acceleration = acceleration * G / case.hover / (1 + s * case.tau_m) * np.exp(-s * OUTPUT_DELAY)
    climb = D_VEL_P * lag(VEL_HZ) * acceleration / (1 + acceleration) / s
    return {"horizontal speed": _margins(speed), "horizontal position": _margins(NE_POS_P * speed / (1 + speed) / s),
            "vertical speed": _margins(climb), "altitude": _margins(D_POS_P * climb / (1 + climb) / s)}


def lowest(vehicle: Vehicle, low: dict, high: dict) -> dict:
    """{loop name: (deg, dB)}, the lower of the two mass cases. low, high: the exported parameters at minimum and maximum mass."""
    a, b = margins(vehicle.min, low), margins(vehicle.max, high)
    return {name: tuple(map(min, a[name], b[name])) for name in a}
