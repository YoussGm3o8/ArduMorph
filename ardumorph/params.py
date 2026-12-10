"""ArduCopter 4.7 parameters that ArduMorph writes: name -> (low, high) limits of the exported value."""

RANGES = {
    "ATC_INPUT_TC": (0.0, 1.0),
    "ATC_ANGLE_MAX": (10.0, 80.0),  # deg; exported for a vehicle with a wing: the largest forward tilt in Q modes
    "ATC_ACC_R_MAX": (0.0, 1800.0),  # deg/s^2
    "ATC_ACC_P_MAX": (0.0, 1800.0),
    "ATC_ACC_Y_MAX": (0.0, 720.0),
    "INS_GYRO_FILTER": (0.0, 256.0),  # Hz
    "INS_HNTCH_ENABLE": (0, 1),
    "INS_HNTCH_MODE": (0, 5),
    "INS_HNTCH_FREQ": (10.0, 495.0),  # Hz
    "INS_HNTCH_BW": (5.0, 250.0),
    "INS_HNTCH_ATT": (5.0, 50.0),  # dB
    "INS_HNTCH_REF": (0.0, 1.0),
    "INS_HNTCH_HMNCS": (0, 65535),
    "MOT_THST_EXPO": (-1.0, 1.0),
    "MOT_THST_HOVER": (0.125, 0.6875),
    "MOT_HOVER_LEARN": (0, 2),
    "MOT_SPIN_MIN": (0.0, 0.25),
    "MOT_SPIN_MAX": (0.9, 1.0),
    "MOT_BAT_VOLT_MAX": (3.0, 63.0),  # 1 to 14 cells; the documented range ends at 53 V
    "MOT_BAT_VOLT_MIN": (2.0, 63.0),
    "PSC_D_ACC_P": (0.010, 0.250),
    "PSC_D_ACC_I": (0.000, 0.500),
    "FRAME_CLASS": (0, 17),
    "FRAME_TYPE": (0, 19),
    "LOG_BITMASK": (0, 4194303),
    "SCR_ENABLE": (0, 1),
    "SCR_HEAP_SIZE": (1024, 1048576),
}
for _axis, _yaw in (("RLL", False), ("PIT", False), ("YAW", True)):
    RANGES |= {
        # lower limits of P and I are below the documented minimum (0.1 / 0.01): see tune.BOUNDS_*
        f"ATC_RAT_{_axis}_P": (0.002, 2.50) if _yaw else (0.002, 0.50),
        f"ATC_RAT_{_axis}_I": (0.002, 1.0) if _yaw else (0.002, 2.0),
        f"ATC_RAT_{_axis}_D": (0.0, 0.02) if _yaw else (0.0, 0.05),
        f"ATC_RAT_{_axis}_FLTT": (1.0, 50.0) if _yaw else (5.0, 100.0),  # Hz
        f"ATC_RAT_{_axis}_FLTE": (0.0, 20.0) if _yaw else (0.0, 100.0),
        f"ATC_RAT_{_axis}_FLTD": (5.0, 50.0) if _yaw else (5.0, 100.0),
        f"ATC_ANG_{_axis}_P": (3.0, 12.0),
    }

# ArduPlane 4.7 QuadPlane names of the same parameters
_PLANE = (("ATC_", "Q_A_"), ("MOT_", "Q_M_"), ("PSC_", "Q_P_"), ("FRAME_", "Q_FRAME_"))


def plane(values: dict) -> dict:
    """The parameters with their ArduPlane QuadPlane names. Units and ranges are the same in 4.7."""
    def name(copter):
        for old, new in _PLANE:
            if copter.startswith(old):
                return new + copter[len(old):]
        return copter

    return {name(k): v for k, v in values.items()}


def check(values: dict):
    """Raise if a name is not in the table or a value is outside the firmware range."""
    for name, value in values.items():
        if name not in RANGES:
            raise KeyError(f"{name} is not an ArduMorph parameter")
        lo, hi = RANGES[name]
        if not lo <= value <= hi:
            raise ValueError(f"{name} = {value:g} is outside the firmware range {lo:g} to {hi:g}")
