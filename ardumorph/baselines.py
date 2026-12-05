"""Baseline 1: ArduCopter defaults with the Methodic Configurator prop-size rules.

The formulas are from configuration_steps_ArduCopter.json of ArduPilot Methodic Configurator (GPL-3.0-or-later).
"""

import math

from .physics import Vehicle


def amc(vehicle: Vehicle) -> dict:
    """Parameters that replace the ArduMorph tune. Gains stay at the ArduCopter 4.7 defaults."""
    d = vehicle.spec.prop_diameter / 0.0254  # inches
    gyro = max(20, round(289.22 * d**-0.838))
    accel_rp = max(10000, round(-2.613267 * d**3 + 343.39216 * d**2 - 15083.7121 * d + 235771, -2)) / 100
    accel_y = max(8000, round(-900 * d + 36000, -2)) / 100
    hover = 0.2
    out = {
        "INS_GYRO_FILTER": gyro,
        "MOT_THST_EXPO": min(0.8, round(0.15686 * math.log(d) + 0.23693, 2)),
        "MOT_THST_HOVER": hover,
        "MOT_HOVER_LEARN": 2,
        "PSC_D_ACC_P": 0.1 * hover,
        "PSC_D_ACC_I": 0.2 * hover,
        "ATC_ACC_R_MAX": accel_rp, "ATC_ACC_P_MAX": accel_rp, "ATC_ACC_Y_MAX": accel_y,
        "ATC_ANG_RLL_P": 4.5, "ATC_ANG_PIT_P": 4.5, "ATC_ANG_YAW_P": round(0.5 * accel_y * 100 / 3000, 1),
        "INS_HNTCH_ENABLE": 0,  # the notch is a later step of the Methodic Configurator procedure
    }
    for axis, (p, i, d_gain) in (("RLL", (0.135, 0.135, 0.0036)), ("PIT", (0.135, 0.135, 0.0036)), ("YAW", (0.18, 0.018, 0.0))):
        out |= {f"ATC_RAT_{axis}_P": p, f"ATC_RAT_{axis}_I": i, f"ATC_RAT_{axis}_D": d_gain,
                f"ATC_RAT_{axis}_FLTT": gyro / 2, f"ATC_RAT_{axis}_FLTD": gyro / 2 if axis != "YAW" else 20.0,
                f"ATC_RAT_{axis}_FLTE": 2.0 if axis == "YAW" else 0.0}
    return out
