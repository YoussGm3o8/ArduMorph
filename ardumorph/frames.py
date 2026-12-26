"""Standard ArduPilot 4.7 matrix and non-matrix frame definitions and motor layout builder."""

import math

from .errors import SpecError


def _polar(entries, lower=(), top_scale=1.0):
    """Build frame table rows (roll_fac, pitch_fac, yaw_fac, pos_x, pos_y, is_lower, scale) from (angle_deg, yaw_fac)."""
    out = []
    for i, (ang, yaw) in enumerate(entries):
        a = math.radians(ang)
        s = 1.0 if i in lower else top_scale
        out.append((math.cos(a + math.pi / 2) * s, math.cos(a) * s, yaw * s, math.cos(a), math.sin(a), i in lower, s))
    return out


def _raw(entries, lower=(), top_scale=1.0):
    """Build frame table rows from raw (roll_fac, pitch_fac, yaw_fac)."""
    scale = max(math.hypot(pf, -rf) for rf, pf, _ in entries) or 1.0
    out = []
    for i, (rf, pf, yaw) in enumerate(entries):
        s = 1.0 if i in lower else top_scale
        out.append((rf * s, pf * s, yaw * s, pf / scale, -rf / scale, i in lower, s))
    return out


# ArduPilot 4.7.3 AP_MotorsMatrix tables: (FRAME_CLASS, FRAME_TYPE) -> [(roll_fac, pitch_fac, yaw_fac, pos_x, pos_y, is_lower, scale)]
STANDARD_FRAMES = {
    # Quad (class 1)
    (1, 0): _polar([(90, 1), (-90, 1), (0, -1), (180, -1)]),  # PLUS
    (1, 1): _polar([(45, 1), (-135, 1), (-45, -1), (135, -1)]),  # X
    (1, 2): _polar([(45, 0.7981), (-135, 1.0), (-45, -0.7981), (135, -1.0)]),  # V
    (1, 3): _polar([(45, -1), (-135, -1), (-45, 1), (135, 1)]),  # H
    (1, 4): _raw([(-0.8660254, 0.5, 0.0), (0.0, -0.9396926, -1.0), (0.8660254, 0.5, 0.0), (0.0, -0.9396926, 1.0)]),  # VTAIL
    (1, 5): _raw([(-0.8660254, 0.5, 0.0), (0.0, -0.9396926, 1.0), (0.8660254, 0.5, 0.0), (0.0, -0.9396926, -1.0)]),  # ATAIL
    (1, 6): _polar([(90, -1), (-90, -1), (0, 1), (180, 1)]),  # PLUSREV
    (1, 12): _polar([(135, -1), (45, 1), (-135, 1), (-45, -1)]),  # BF_X
    (1, 13): _polar([(45, 1), (-45, -1), (-135, 1), (135, -1)]),  # DJI_X
    (1, 14): _polar([(45, 1), (135, -1), (-135, 1), (-45, -1)]),  # CW_X
    (1, 18): _polar([(135, 1), (45, -1), (-135, -1), (-45, 1)]),  # BF_X_REV
    (1, 19): _raw([(-1.0, 1.0, 1.0), (0.0, -1.0, -1.0), (0.0, -1.0, 1.0), (1.0, 1.0, -1.0)], lower=(2,)),  # Y4
    # Hexa (class 2)
    (2, 0): _polar([(0, -1), (180, 1), (-120, -1), (60, 1), (-60, 1), (120, -1)]),  # PLUS
    (2, 1): _polar([(90, -1), (-90, 1), (-30, -1), (150, 1), (30, 1), (-150, -1)]),  # X
    (2, 3): _raw([(-1.0, 0.0, -1.0), (1.0, 0.0, 1.0), (1.0, 1.0, -1.0), (-1.0, -1.0, 1.0), (-1.0, 1.0, 1.0), (1.0, -1.0, -1.0)]),  # H
    (2, 13): _polar([(30, 1), (-30, -1), (-90, 1), (-150, -1), (150, 1), (90, -1)]),  # DJI_X
    (2, 14): _polar([(30, 1), (90, -1), (150, 1), (-150, -1), (-90, 1), (-30, -1)]),  # CW_X
    # Octa (class 3)
    (3, 0): _polar([(0, -1), (180, -1), (45, 1), (135, 1), (-45, 1), (-135, 1), (-90, -1), (90, -1)]),  # PLUS
    (3, 1): _polar([(22.5, -1), (-157.5, -1), (67.5, 1), (157.5, 1), (-22.5, 1), (-112.5, 1), (-67.5, -1), (112.5, -1)]),  # X
    (3, 2): _raw([(0.83, 0.34, -1), (-0.67, -0.32, -1), (0.67, -0.32, 1), (-0.50, -1.00, 1), (1.00, 1.00, 1), (-0.83, 0.34, 1), (-1.00, 1.00, -1), (0.50, -1.00, -1)]),  # V
    (3, 3): _raw([(-1.0, 1.0, -1), (1.0, -1.0, -1), (-1.0, 0.333, 1), (-1.0, -1.0, 1), (1.0, 1.0, 1), (1.0, -0.333, 1), (1.0, 0.333, -1), (-1.0, -0.333, -1)]),  # H
    (3, 13): _polar([(22.5, 1), (-22.5, -1), (-67.5, 1), (-112.5, -1), (-157.5, 1), (157.5, -1), (112.5, 1), (67.5, -1)]),  # DJI_X
    (3, 14): _polar([(22.5, 1), (67.5, -1), (112.5, 1), (157.5, -1), (-157.5, 1), (-112.5, -1), (-67.5, 1), (-22.5, -1)]),  # CW_X
    (3, 15): _raw([(0.333, -1.0, -1), (-0.333, 1.0, -1), (1.0, -1.0, 1), (0.333, 1.0, 1), (-0.333, -1.0, 1), (-1.0, 1.0, 1), (-1.0, -1.0, -1), (1.0, 1.0, -1)]),  # I
    # OctaQuad (class 4)
    (4, 0): _polar([(0, 1), (-90, -1), (180, 1), (90, -1), (-90, 1), (0, -1), (90, 1), (180, -1)], lower=(4, 5, 6, 7)),  # PLUS
    (4, 1): _polar([(45, 1), (-45, -1), (-135, 1), (135, -1), (-45, 1), (45, -1), (135, 1), (-135, -1)], lower=(4, 5, 6, 7)),  # X
    (4, 2): _polar([(45, 0.7981), (-45, -0.7981), (-135, 1.0), (135, -1.0), (-45, 0.7981), (45, -0.7981), (135, 1.0), (-135, -1.0)], lower=(4, 5, 6, 7)),  # V
    (4, 3): _polar([(45, -1), (-45, 1), (-135, -1), (135, 1), (-45, -1), (45, 1), (135, -1), (-135, 1)], lower=(4, 5, 6, 7)),  # H
    (4, 12): _polar([(135, -1), (45, 1), (-135, 1), (-45, -1), (135, 1), (45, -1), (-135, -1), (-45, 1)], lower=(4, 5, 6, 7)),  # BF_X
    (4, 14): _polar([(45, 1), (45, -1), (135, -1), (135, 1), (-135, 1), (-135, -1), (-45, -1), (-45, 1)], lower=(1, 3, 5, 7)),  # CW_X
    (4, 18): _polar([(135, 1), (45, -1), (-135, -1), (-45, 1), (135, -1), (45, 1), (-135, 1), (-45, -1)], lower=(4, 5, 6, 7)),  # BF_X_REV
    (4, 20): _polar([(45, 1), (-45, -1), (-135, 1), (135, -1), (-45, -1), (45, 1), (135, -1), (-135, 1)], lower=(4, 5, 6, 7), top_scale=0.9),  # X_COR
    (4, 21): _polar([(45, 1), (45, 1), (135, -1), (135, -1), (-135, 1), (-135, 1), (-45, -1), (-45, -1)], lower=(1, 3, 5, 7), top_scale=0.9),  # CW_X_COR
    # Y6 (class 5)
    (5, 0): _raw([(-1.0, 0.666, 1.0), (1.0, 0.666, -1.0), (1.0, 0.666, 1.0), (0.0, -1.333, -1.0), (-1.0, 0.666, -1.0), (0.0, -1.333, 1.0)], lower=(0, 2, 3)),  # Y6A
    (5, 10): _raw([(-1.0, 0.5, -1.0), (-1.0, 0.5, 1.0), (0.0, -1.0, -1.0), (0.0, -1.0, 1.0), (1.0, 0.5, -1.0), (1.0, 0.5, 1.0)], lower=(1, 3, 5)),  # Y6B
    (5, 11): _raw([(0.0, -1.0, 1.0), (-1.0, 0.5, 1.0), (1.0, 0.5, 1.0), (0.0, -1.0, -1.0), (-1.0, 0.5, -1.0), (1.0, 0.5, -1.0)], lower=(3, 4, 5)),  # Y6F
    # DodecaHexa (class 12)
    (12, 0): _polar([(0, 1), (0, -1), (60, -1), (60, 1), (120, 1), (120, -1), (180, -1), (180, 1), (-120, 1), (-120, -1), (-60, -1), (-60, 1)], lower=(1, 3, 5, 7, 9, 11)),
    (12, 1): _polar([(30, 1), (30, -1), (90, -1), (90, 1), (150, 1), (150, -1), (-150, -1), (-150, 1), (-90, 1), (-90, -1), (-30, -1), (-30, 1)], lower=(1, 3, 5, 7, 9, 11)),
    # Deca (class 14)
    (14, 0): _polar([(0, 1), (36, -1), (72, 1), (108, -1), (144, 1), (180, -1), (-144, 1), (-108, -1), (-72, 1), (-36, -1)]),
    (14, 1): _polar([(18, 1), (54, -1), (90, 1), (126, -1), (162, 1), (-162, -1), (-126, 1), (-90, -1), (-54, 1), (-18, -1)]),
}

NON_MATRIX_FRAMES = {6, 7, 8, 9, 10, 11, 13}  # Heli, Tri, Single, Coax, Bicopter/Tailsitter, HeliDual, HeliQuad


def frame_motors(frame: dict, prop_diameter: float, num, positive) -> list:
    """Build the `[[motors]]` list for a standard ArduPilot frame given `frame.size_m`."""
    cls, typ = frame.get("class"), frame.get("type", 0)
    key = (cls, typ)
    radius = positive(num(frame, "size_m", "frame"), "frame.size_m") / 2
    z_coax = 0.25 * prop_diameter + 0.03
    if cls == 7:
        if typ not in (0, 6):
            raise SpecError(f"frame class/type {key} is not supported")
        spins = ("cw", "ccw", "ccw") if typ == 6 else ("ccw", "cw", "ccw")
        angs = (math.radians(120), math.radians(-120), 0.0) if typ == 6 else (math.radians(60), math.radians(-60), math.pi)
        return [{"position_m": [radius * math.cos(a), radius * math.sin(a), 0.0], "spin": s} for a, s in zip(angs, spins)]
    if cls == 8:
        return [{"position_m": [0.0, 0.0, 0.0], "spin": "ccw"}]
    if cls == 9:
        return [{"position_m": [0.0, 0.0, 0.0], "spin": "ccw"}, {"position_m": [0.0, 0.0, z_coax], "spin": "cw"}]
    if cls == 10:
        return [{"position_m": [0.0, radius, 0.0], "spin": "ccw"}, {"position_m": [0.0, -radius, 0.0], "spin": "cw"}]
    if key not in STANDARD_FRAMES:
        raise SpecError(f"frame class/type {key} is not supported; remove [frame] to use the scripting mixer")
    motors = []
    for i, (_, _, yaw, px, py, lower, _) in enumerate(STANDARD_FRAMES[key]):
        z = z_coax if lower else 0.0
        spin = ("ccw" if i == 0 else "cw") if key in ((1, 4), (1, 5)) and i in (0, 2) else ("ccw" if yaw > 0 else "cw")
        entry = {"position_m": [radius * px, radius * py, z], "spin": spin}
        if key in ((1, 4), (1, 5)) and i in (1, 3):
            sign = 1.0 if (i == 1) == (key == (1, 4)) else -1.0
            entry["position_m"] = [-0.94 * radius, (-0.34 if i == 1 else 0.34) * radius, 0.0]
            entry["axis"] = [0.0, sign * math.sin(math.radians(40)), -math.cos(math.radians(40))]
        motors.append(entry)
    return motors


def motor_channels(frame_class: int | None, n_rotors: int) -> list[int]:
    """0-based ArduPilot MOT_N channel indices for each rotor in spec order.

    AP_MotorsTri (FRAME_CLASS = 7) maps its 3 motors to MOT_1 (0), MOT_2 (1), and MOT_4 (3),
    skipping MOT_3 (2) which is reserved for the tail yaw servo.
    """
    if frame_class == 7 and n_rotors == 3:
        return [0, 1, 3]
    return list(range(n_rotors))


def motor_test_letters(frame_class: int | None, frame_type: int | None, positions: list[tuple[float, float]]) -> list[str]:
    """Mission Planner Motor Test letters (A, B, ...) for each rotor in spec order."""
    n = len(positions)
    if n == 0:
        return []
    channels = motor_channels(frame_class, n)
    # the _output_test_seq of the backends that also test their servos: the letters between are servos
    if frame_class == 7 and n == 3:  # AP_MotorsTri: right, left, tail. Type 6 has the single motor in front
        return ["C", "D", "A"] if frame_type == 6 else ["A", "D", "B"]
    if frame_class == 10 and n == 2:  # AP_MotorsTailsitter: right, left
        return ["A", "C"]
    if frame_class in (8, 9):  # AP_MotorsSingle, AP_MotorsCoax: A to D are the vanes
        return ["E", "F"][:n]
    if frame_class is not None and (frame_class, frame_type) in STANDARD_FRAMES:
        # AP_MotorsMatrix orders motor-test letters clockwise from front (+X) in FRD, upper rotor before lower on coaxial arms.
        table = STANDARD_FRAMES[(frame_class, frame_type)]
        tau = 2 * math.pi

        def _cw_key(i: int):
            ang = math.atan2(positions[i][1], positions[i][0]) % tau
            return (0.0 if ang > tau - 1e-6 else round(ang, 6), int(table[i][5]), channels[i])

        order = sorted(range(n), key=_cw_key)
        letters = [""] * n
        for rank, idx in enumerate(order):
            letters[idx] = chr(ord("A") + rank)
        return letters
    return [chr(ord("A") + ch) for ch in channels]

