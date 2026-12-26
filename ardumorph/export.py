"""Write the results: ArduCopter parameter file, onboard Lua script, report."""

import math
from pathlib import Path

import numpy as np

from . import aero, params as table, tune
from .frames import motor_channels
from .physics import G, HOVER_MAX, HOVER_MIN, LEAN_THROTTLE, RHO, USABLE, battery_capacity, bicopter_tilts, battery_resistance, hover_minutes, pack_ends, SPIN_MAX, SPIN_MIN, MassCase, Vehicle, accel_limits, at_site, hover_frequencies, site_loop_gain, vertical_gains, warnings, _thrust_vec
from .spec import SpecError
from .sim import INPUT_TC

AXES = ("RLL", "PIT", "YAW")
ACC = ("R", "P", "Y")
LOG_BITMASK = 180223  # ArduCopter default + fast attitude + PID: `ardumorph calibrate` and `analyze` can read the log
PLANE_LOG_BITMASK = 65535 | (1 << 20)  # ArduPlane all + Fullrate Attitude / QuadPlane PID for VTOL hover calibration
BANK_RATE_LOW = 30.0  # deg/s: below this, the report tells the user that the vehicle banks slowly


def _firmware_hover_ff(spec) -> bool:
    """True if ArduPlane's Tailsitter::setup sets Q_A_RAT_PIT_FF and Q_A_RAT_YAW_FF to 0.2 (frame class 10 with the tailsitter on)."""
    return bool(spec.wings) and spec.frame_class == 10 and not (spec.vtol is not None and spec.vtol.kind == "tiltrotor")


def scheduled(vehicle: Vehicle, case: MassCase, tuned) -> dict:
    """Parameters that depend on mass. tuned: [3, 6] rate P, I, D, FLTD, FLTE, angle P for roll, pitch, yaw."""
    out = {}
    acc = np.degrees(accel_limits(case))
    for i, (axis, acc_name) in enumerate(zip(AXES, ACC)):
        p, i_gain, d, fltd, flte, ang_p = (float(x) for x in tuned[i])
        if d == 0:  # yaw has no D term; the filter stays at a valid value
            fltd = vehicle.target_filter_hz()[i]
        out |= {
            f"ATC_RAT_{axis}_P": p, f"ATC_RAT_{axis}_I": i_gain, f"ATC_RAT_{axis}_D": d,
            f"ATC_RAT_{axis}_FLTD": fltd, f"ATC_RAT_{axis}_FLTE": flte,
            f"ATC_ANG_{axis}_P": ang_p, f"ATC_ACC_{acc_name}_MAX": float(acc[i]),
        }
        if case.ff is not None:
            out[f"ATC_RAT_{axis}_FF"] = float(case.ff[i])
        elif axis in ("PIT", "YAW") and _firmware_hover_ff(vehicle.spec):
            out[f"ATC_RAT_{axis}_FF"] = 0.0  # the tune models no hover FF; the firmware would set 0.2
    if vehicle.spec.heli is None:
        out |= dict(zip(("MOT_THST_HOVER", "PSC_D_ACC_P", "PSC_D_ACC_I"), vertical_gains(case.hover)))
    else:
        _, psc_p, psc_i = vertical_gains(case.hover)
        out |= {"PSC_D_ACC_P": psc_p, "PSC_D_ACC_I": psc_i}
    return {k: _round(v) for k, v in out.items()}


def notch(vehicle: Vehicle, esc_telemetry: bool) -> dict:
    """Harmonic notch on the rotor frequency.

    Governed helicopters hold constant head RPM: use MODE 0 (fixed frequency). MODE 3 follows the ESC, which gives the speed of the motor, not of the head.
    Multirotors: MODE 3 follows ESC RPM (FREQ = 0.5 * hover_hz); MODE 1 scales FREQ with sqrt(throttle / REF).
    """
    lo = vehicle.min
    is_heli = vehicle.spec.heli is not None
    blades = vehicle.spec.heli.blades if is_heli else vehicle.spec.prop_blades
    if is_heli:
        mode = 0
        hz = min(max(lo.hover_hz, 10.0), 495.0)
        bw = min(max(hz / 2, 5.0), 250.0)
        ref = 1.0
    elif not esc_telemetry and vehicle.props is not None and len(vehicle.spec.rotors) > 1:
        mode = 1
        hzs = hover_frequencies(vehicle)
        hz_lo, hz_hi = float(hzs.min()), float(hzs.max())
        hz = min(max(0.5 * (hz_lo + hz_hi), 10.0), 495.0)  # the stopband reaches the slowest and the fastest rotor
        bw = min(max(0.5 * hz_lo + (hz_hi - hz_lo), hz / 2, 5.0), 250.0, 1.5 * hz)  # ArduPilot sets Q = 0 when hz <= bw / 2
        ref = _round(lo.hover)
    else:
        mode = 3 if esc_telemetry else 1
        hz = min(max(0.5 * lo.hover_hz if esc_telemetry else lo.hover_hz, 10.0), 495.0)
        bw = min(max(hz / 2, 5.0), 250.0)
        ref = 1.0 if esc_telemetry else _round(lo.hover)
    return {
        "INS_HNTCH_ENABLE": 1,
        "INS_HNTCH_MODE": mode,
        "INS_HNTCH_FREQ": _round(hz),
        "INS_HNTCH_BW": _round(bw),
        "INS_HNTCH_ATT": 40,
        "INS_HNTCH_REF": ref,
        "INS_HNTCH_HMNCS": 1 | 1 << (blades - 1),  # rotation frequency and blade-pass frequency
        "INS_HNTCH_OPTS": 0,  # one notch on the mean rotor speed. An old option, such as a notch for each motor, adds delay that the model does not have
    }


def fixed(vehicle: Vehicle) -> dict:
    """Parameters that do not change in flight."""
    spec = vehicle.spec
    wing_schedule = bool(spec.wings) and not spec.surfaces and spec.vtol is None  # the script of a motor-only tailsitter has the gains of each airspeed
    out = {f"ATC_RAT_{axis}_FLTT": hz for axis, hz in zip(AXES, vehicle.target_filter_hz())}
    out |= notch(vehicle, spec.esc_telemetry)
    out |= {
        "ATC_INPUT_TC": INPUT_TC,
        "INS_GYRO_FILTER": int(vehicle.gyro_filter_hz),
        "SCR_ENABLE": 1,
        "SCR_HEAP_SIZE": 172032 if wing_schedule else 139264,  # the script needs 134 KB and 107 KB in SITL (64 bit), less on a flight controller (32 bit)
    }
    if spec.heli is None:
        out |= {
            "MOT_THST_EXPO": vehicle.prop.expo,
            "MOT_HOVER_LEARN": 2 if spec.mass_max == spec.mass_min and not wing_schedule else 0,
            "MOT_SPIN_MIN": SPIN_MIN,
            "MOT_SPIN_MAX": SPIN_MAX,
            "MOT_BAT_VOLT_MAX": spec.cells * spec.cell_v_max,
            "MOT_BAT_VOLT_MIN": spec.cells * spec.cell_v_min,
        }
    if spec.frame_class is not None:
        out |= {"FRAME_CLASS": spec.frame_class, "FRAME_TYPE": spec.frame_type}
    else:
        out |= {"FRAME_CLASS": 17}  # dynamic scripting matrix: ardumorph.lua is the mixer
    if spec.frame_class == 7 and not (spec.vtol and spec.vtol.kind == "tiltrotor" and spec.vtol.tilt_type == 2):
        out["MOT_YAW_SV_ANGLE"] = _round(math.degrees(spec.yaw_servo.max_deflection) if spec.yaw_servo else 30.0)
    if spec.controller.fast_rate:
        div = max(1, min(10, round(spec.controller.gyro_rate_hz / spec.controller.loop_hz)))
        out |= {"FSTRATE_ENABLE": 1, "FSTRATE_DIV": div}
    else:  # always: an earlier tune can have another rate, and ArduPlane defaults to 300 Hz with Q_ENABLE
        out["SCHED_LOOP_RATE"] = int(round(spec.controller.loop_hz))
    if spec.heli is not None and spec.heli.dual_separation:
        out["ATC_HOVR_ROL_TRM"] = 0  # the firmware default is 3 deg of roll against the thrust of a tail rotor
    if not spec.wings:
        out["LOG_BITMASK"] = LOG_BITMASK
    elif spec.rotors:
        out["LOG_BITMASK"] = PLANE_LOG_BITMASK
    return {k: _round(v) for k, v in out.items()}


def tilt_function(rotor, tilted) -> int:
    """SERVOx_FUNCTION of the tilt servo of a vectored (tilt_type 2) rotor: the rules of servo_functions. tilted: all
    tilting rotors (FRD positions)."""
    has_front_lr = any(r.position[0] >= 0 and abs(r.position[1]) > 1e-3 for r in tilted)
    has_rear_lr = any(r.position[0] < 0 and abs(r.position[1]) > 1e-3 for r in tilted)
    if abs(rotor.position[1]) <= 1e-3:
        return 45  # TiltMotorRear
    if has_front_lr and has_rear_lr and rotor.position[0] < 0:
        return 46 if rotor.position[1] < 0 else 47  # TiltMotorRearLeft, TiltMotorRearRight
    return 75 if rotor.position[1] < 0 else 76  # TiltMotorLeft, TiltMotorRight


def bicopter_tilt_servo(spec) -> tuple[float, int]:
    """(Q_TILT_YAW_ANGLE in deg, SERVOx_TRIM in us) of the tilt servos 75/76 of a bicopter tiltrotor (Q_TILT_TYPE = 3).
    ArduPlane (tiltrotor.cpp, bicopter_output) sends full forward (90 deg) to SERVOx_MIN and scales the forward hover tilt
    by Q_TILT_YAW_ANGLE / 90, so the servo must tilt back by Q_TILT_YAW_ANGLE at SERVOx_MAX. A linear servo over 1000 to
    2000 us is vertical at the trim."""
    yaw_deg = round(math.degrees(spec.tilt.max_deflection), 1)
    return yaw_deg, int(round(1000 + 1000 * 90.0 / (90.0 + yaw_deg)))


def _motor_servo_function(ch: int) -> int:
    """ArduPilot SERVOx_FUNCTION number for a 0-based motor channel index (MOT_1=33..MOT_8=40, MOT_9=82..12=85, MOT_13=160..)."""
    if ch < 8:
        return 33 + ch
    if ch < 12:
        return 82 + ch - 8
    return 160 + ch - 12


# SERVOx_FUNCTION of each control surface kind: aileron, elevator, rudder, elevon (left, right), V-tail (left, right)
_SURFACE_SERVOS = {"aileron": {1: 4}, "elevator": {2: 19}, "rudder": {4: 21}, "elevon": {1: 77, 2: 78}, "ruddervator": {2: 79, 4: 80}}


def servo_functions(spec) -> dict[str, int]:
    """Canonical SERVOx_FUNCTION mapping for SITL and firmware setup, derived from spec frame, VTOL, and surfaces.
    Two kinds of surface can have the same usual channel, for example elevons and ailerons. Then the first one in the
    specification keeps it, and the other one gets the first free channel after the motors and the tilt servos have theirs."""
    if spec.wings and (not spec.rotors or spec.surfaces or spec.vtol is not None):
        out = {f"SERVO{i}_FUNCTION": 0 for i in (1, 2, 3, 4)}
        is_plane_or_qp = (not spec.rotors) or (spec.vtol is not None and spec.vtol.kind == "quadplane")
        if is_plane_or_qp:
            out["SERVO3_FUNCTION"] = 70  # Throttle
        moved = []  # functions whose usual channel is taken
        for s in spec.surfaces:
            for ch, fn in _SURFACE_SERVOS.get(s.kind, {}).items():
                if fn in out.values() or fn in moved:
                    continue
                if out[f"SERVO{ch}_FUNCTION"]:
                    moved.append(fn)
                else:
                    out[f"SERVO{ch}_FUNCTION"] = fn
        if spec.rotors:
            if spec.frame_class == 10:
                out["SERVO5_FUNCTION"] = 73  # ThrottleLeft
                out["SERVO6_FUNCTION"] = 74  # ThrottleRight
                next_ch = 7
                channels = [0, 1]
                if spec.vtol is not None and bicopter_tilts(spec):  # vectored hover pitch and yaw
                    out["SERVO7_FUNCTION"], out["SERVO8_FUNCTION"] = 75, 76  # TiltMotorLeft, TiltMotorRight
                    next_ch = 9
            else:
                channels = motor_channels(spec.frame_class, len(spec.rotors))
                if 5 + max(channels) > 16:
                    raise SpecError(f"{len(spec.rotors)} lift motors from SERVO5 need SERVO{5 + max(channels)}, beyond ArduPilot's 16 servo channels")
                for ch in channels:
                    out[f"SERVO{5 + ch}_FUNCTION"] = _motor_servo_function(ch)
                next_ch = 5 + max(channels) + 1
            if spec.vtol is not None and spec.vtol.kind == "tiltrotor" and spec.frame_class != 10:  # a bicopter: 75/76 above
                if spec.vtol.tilt_type == 2:
                    tilted = [spec.rotors[i] for i, ch in enumerate(channels) if spec.vtol.tilt_mask & (1 << ch)]
                    has_front_lr = any(r.position[0] >= 0 and abs(r.position[1]) > 1e-3 for r in tilted)
                    has_rear_lr = any(r.position[0] < 0 and abs(r.position[1]) > 1e-3 for r in tilted)
                    fns = []
                    if any(r.position[1] < -1e-3 and (not (has_front_lr and has_rear_lr) or r.position[0] >= 0) for r in tilted):
                        fns.append(75)  # TiltMotorLeft
                    if any(r.position[1] > 1e-3 and (not (has_front_lr and has_rear_lr) or r.position[0] >= 0) for r in tilted):
                        fns.append(76)  # TiltMotorRight
                    if any(abs(r.position[1]) <= 1e-3 for r in tilted):
                        fns.append(45)  # TiltMotorRear
                    if has_front_lr and has_rear_lr:
                        if any(r.position[1] < -1e-3 and r.position[0] < 0 for r in tilted):
                            fns.append(46)  # TiltMotorRearLeft
                        if any(r.position[1] > 1e-3 and r.position[0] < 0 for r in tilted):
                            fns.append(47)  # TiltMotorRearRight
                    for fn in fns:
                        if next_ch > 16:
                            raise SpecError(f"frame needs SERVO{next_ch}_FUNCTION for a tilt servo, beyond ArduPilot's 16 servo channels")
                        out[f"SERVO{next_ch}_FUNCTION"] = fn
                        next_ch += 1
                else:
                    if next_ch > 16:
                        raise SpecError(f"frame needs SERVO{next_ch}_FUNCTION for MotorTilt, beyond ArduPilot's 16 servo channels")
                    out[f"SERVO{next_ch}_FUNCTION"] = 41  # MotorTilt
                    next_ch += 1
            if spec.frame_class == 7 and not (spec.vtol and spec.vtol.kind == "tiltrotor" and spec.vtol.tilt_type == 2):
                if next_ch > 16:
                    raise SpecError(f"frame needs SERVO{next_ch}_FUNCTION for the tricopter tail servo, beyond ArduPilot's 16 servo channels")
                out[f"SERVO{next_ch}_FUNCTION"] = 39  # Motor7 tail yaw servo
        for fn in moved:
            free = next((ch for ch in range(1, 17) if not out.get(f"SERVO{ch}_FUNCTION")), None)
            if free is None:
                raise SpecError("the control surfaces need more than ArduPilot's 16 servo channels")
            out[f"SERVO{free}_FUNCTION"] = fn
        return out
    if spec.frame_class == 7:
        return {"SERVO1_FUNCTION": 33, "SERVO2_FUNCTION": 34, "SERVO3_FUNCTION": 0, "SERVO4_FUNCTION": 36, "SERVO7_FUNCTION": 39}
    if spec.frame_class == 8:
        return {"SERVO1_FUNCTION": 33, "SERVO2_FUNCTION": 34, "SERVO3_FUNCTION": 35, "SERVO4_FUNCTION": 36, "SERVO5_FUNCTION": 37}
    if spec.frame_class == 9:
        return {"SERVO1_FUNCTION": 33, "SERVO2_FUNCTION": 34, "SERVO3_FUNCTION": 35, "SERVO4_FUNCTION": 36, "SERVO5_FUNCTION": 37, "SERVO6_FUNCTION": 38}
    if spec.frame_class == 10:
        return {"SERVO1_FUNCTION": 73, "SERVO2_FUNCTION": 74, "SERVO3_FUNCTION": 76, "SERVO4_FUNCTION": 75}
    return {f"SERVO{i + 1}_FUNCTION": _motor_servo_function(i) for i in range(len(spec.rotors))}


def plane_setup(motors: int, view_deg: float, loop_hz: float = 400.0, frame_class: int | None = None) -> dict:
    """ArduPlane parameters of a motor-only QuadPlane tailsitter. view_deg: pitch of the hover frame from the fixed-wing frame."""
    return {
        "Q_ENABLE": 1,
        "Q_TAILSIT_ENABLE": 2,  # no control surfaces: the motors control the attitude in all modes
        "Q_TAILSIT_MOTMX": sum(1 << ch for ch in motor_channels(frame_class, motors)),  # a tricopter skips MOT_3
        "Q_TRIM_PITCH": view_deg - 90,  # the firmware adds this to the 90 deg of a tailsitter. The documented range is -10 to 10.
        "Q_TAILSIT_ANGLE": round(min(45.0, view_deg)),  # hand over to fixed-wing control near the fixed-wing attitude (transition.py)
        "Q_TAILSIT_ANG_VT": round(min(45.0, 0.7 * view_deg)),
        "Q_OPTIONS": 1 << 14,  # the tilt limit in Q modes is Q_A_ANGLE_MAX only
        "SCHED_LOOP_RATE": int(round(loop_hz)),
    }


def firmware_values(vehicle: Vehicle, values: dict) -> dict:
    """The parameter file content for the firmware of this vehicle: ArduPlane names and setup for a vehicle with a wing."""
    table.check(values)
    spec = vehicle.spec
    if not spec.wings:
        return values
    if not spec.rotors:
        return values
    if spec.vtol is not None or spec.surfaces:
        return table.plane(values)
    return table.plane(values) | plane_setup(len(spec.rotors), float(np.degrees(spec.incidence)), spec.controller.loop_hz, spec.frame_class)


def _round(value):
    return value if isinstance(value, int) else float(f"{value:.4g}")


def _number(value) -> str:
    """Methodic Configurator number format."""
    return format(value, ".9f").rstrip("0").rstrip(".")  # more digits than the 6 of Methodic Configurator: a D gain can be 2e-5


def param_file(values: dict, comment: str) -> str:
    """Mission Planner / Methodic Configurator text: one `NAME,value  # comment` line for each parameter, in Mission Planner order."""
    return "".join(f"{name},{_number(values[name])}  # {comment}\n" for name in sorted(values, key=lambda n: n.split("_")))


def files(vehicle: Vehicle, values: dict, script: str, report: str) -> dict:
    """The output files: name -> text."""
    out = {"ardumorph.param": param_file(firmware_values(vehicle, values), "ArduMorph, minimum-mass set")}
    if script:
        out["ardumorph.lua"] = script
    out["report.md"] = report
    return out


def write(out_dir, vehicle: Vehicle, values: dict, script: str, report: str):
    write_files(out_dir, files(vehicle, values, script, report))


def write_files(out_dir, texts: dict) -> list[str]:
    """Write name -> text to the folder. The script of an older tune does not stay: an upload would load it. Returns the paths."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    if "ardumorph.lua" not in texts:
        (out / "ardumorph.lua").unlink(missing_ok=True)
    for name, text in texts.items():
        (out / name).write_text(text, encoding="utf-8")
    return [str(out / name) for name in texts]


def _report_banner(vehicle: Vehicle, maiden: bool, factor: float, takeoff: float, first_flight: bool) -> list[str]:
    spec = vehicle.spec
    lines = [f"# ArduMorph report: {spec.name}", ""]
    bandwidth = f"The loop bandwidth is lower: rate P and angle P x {factor:.2f}, rate I x {factor**2:.2f}."
    if maiden:
        lines += ["**Maiden factor active.** The vehicle is outside the training cohort.", (f"{bandwidth} " if factor < 1 else "") + "Do a careful first hover.", ""]
        if takeoff > 1:
            lines += ["For 2 s after lift-off, the script flies roll and pitch at the full bandwidth. This keeps the tilt from an off-centre payload small.", ""]
    elif factor < 1:
        if spec.wings and spec.vtol is None and not spec.surfaces:  # motor-only tailsitter: the factor scales the hover gains only
            bandwidth = f"The hover loop bandwidth is lower: rate P and angle P x {factor:.2f}, rate I x {factor**2:.2f}. The airspeed gains are full."
        if not first_flight:
            lines += ["**Reduced bandwidth.** The full tune is just outside a margin limit, usually between two payloads. This tune meets all the limits.", bandwidth, ""]
        else:
            calibrate = ("Use the log of the first hover to make the full tune (`ardumorph calibrate`)." if spec.rotors or spec.heli is not None
                         else "Hover log calibration is not available for this frame.")
            lines += ["**First-flight tune.** It keeps more margin when the specification has errors.", bandwidth, calibrate, ""]
    for text in warnings(at_site(vehicle)):
        lines += [f"**Check:** {text}", ""]
    if spec.controller.fast_rate:
        lines += [
            f"**Check:** Fast rate loop (`FSTRATE_ENABLE = 1`) is enabled; verify `INS_GYRO_RATE` matches "
            f"`controller.gyro_rate_hz` ({spec.controller.gyro_rate_hz:.0f} Hz). Before switching to "
            "`FSTRATE_ENABLE = 2` (fixed when armed) on H7 boards, check props-off CPU load in `@SYS/threads.txt` "
            "(CPU saturation under `FSTRATE_ENABLE = 2` can starve RC and disarm handling).",
            "",
        ]
    tailsitter = (spec.vtol is None and not spec.surfaces) or (spec.vtol is not None and spec.vtol.kind == "tailsitter")
    if spec.wings and spec.rotors and tailsitter:
        trim_deg = float(np.degrees(spec.incidence)) - 90.0
        if abs(trim_deg) > 10.0:
            lines += [
                f"**Note:** `Q_TRIM_PITCH = {trim_deg:.0f}` deg is outside ArduPlane's documented `[-10, 10]` deg metadata range "
                "because the wing incidence is below 80 deg; accept the red range warning in Mission Planner or QGroundControl when loading `ardumorph.param`.",
                "",
            ]
    if spec.estimated:
        lines += ["**Estimated values:** " + ", ".join(f"`{name}`" for name in spec.estimated) + ". Give the measured values if you have them.", ""]
    return lines


ANGLE_MAX_DEFAULT = 30.0  # deg, ArduCopter 4.7 ATC_ANGLE_MAX default
WP_SPD_DEFAULT = 10.0  # m/s, ArduCopter 4.7 WP_SPD default (libraries/AC_WPNav/AC_WPNav.cpp)


def lean_limit(case: MassCase) -> float:
    """deg, the largest lean that holds altitude in Alt Hold, Loiter and Auto: acos(hover throttle / 0.8), as the firmware sets it."""
    return math.degrees(math.acos(min(case.learned_hover / LEAN_THROTTLE, 1.0)))


def level_trim(vehicle: Vehicle, case: MassCase, v: float) -> tuple[float, float]:
    """(lean in rad, total rotor thrust in N) of steady level flight at v m/s. In the plane of the rotors, the weight pulls forward with
    W sin(lean); the body drag and the rotor drag (aero.rotor_drag) hold it. The body shows its top area when it leans, unless the
    specification gives the drag area."""
    spec, weight = vehicle.spec, case.mass * G
    plist = [vehicle.prop] * len(spec.rotors) if vehicle.props is None else vehicle.props
    part = _thrust_vec(vehicle.prop, vehicle.props, np.clip(case.demand, 0.0, 1.0)) * vehicle.derate
    part = part / part.sum()  # of each rotor in hover
    top = 0.0 if spec.body_drag_area_given else float(spec.body_size[0] * spec.body_size[1])

    def balance(lean):
        drag = 0.5 * RHO * spec.air * (spec.body_drag_area + top * math.sin(lean)) * v * v
        thrust = weight * math.cos(lean) + drag * math.sin(lean)
        rotors = sum(aero.rotor_drag(spec, p, s * thrust, v, lean, r.prop_diameter) for p, s, r in zip(plist, part, spec.rotors))
        return weight * math.sin(lean) - drag * math.cos(lean) - rotors, thrust

    lo, hi = 0.0, 0.5 * math.pi
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if balance(mid)[0] < 0 else (lo, mid)
    return hi, balance(hi)[1]


def level_speed(vehicle: Vehicle, case: MassCase, lean_deg: float) -> float:
    """m/s, the highest steady level speed (or steady wind held) with a lean of at most lean_deg (level_trim).

    The rotors give at most 0.8 of the full thrust (the firmware lean limit), and the full thrust falls with the axial inflow
    V sin(lean) as in aero.py (zero at ZERO_THRUST_ADVANCE * pitch * rotation frequency)."""
    thrust_full = case.mass * G * max(case.twr, 1e-6)  # full static thrust; hover = weight / twr (MOT_SPIN_MIN adds thrust at x = 0)
    plist = [vehicle.prop] if vehicle.props is None else vehicle.props
    v_zero = max(min(aero.ZERO_THRUST_ADVANCE * (p.pitch or vehicle.spec.prop_pitch) * float(p.omega(1.0)) / (2 * math.pi)
                     for p in plist), 1e-6)

    def holds(v):
        lean, thrust = level_trim(vehicle, case, v)
        return lean <= math.radians(lean_deg) and thrust <= LEAN_THROTTLE * thrust_full * max(1 - v * math.sin(lean) / v_zero, 0.0)

    lo, hi = 0.0, 100.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if holds(mid) else (lo, mid)
    return lo


def _report_model(vehicle: Vehicle) -> list[str]:
    hover_min, vehicle = vehicle.min.hover, at_site(vehicle)
    spec = vehicle.spec
    lines = ["## Airframe model", ""]
    if spec.site:
        lines += [f"The values of this section are for the air at {spec.site} ({100 * spec.site_density:.0f} % of the density at sea level). The tune is that of sea level: "
                  "the firmware corrects the thrust with an estimate of the density. After the correction, the loop gain at the site is "
                  + "/".join(f"{20 * math.log10(g):+.1f}" for g in site_loop_gain(vehicle)) + " dB (roll/pitch/yaw) from that of the tune.", ""]
    lines += ["| | Minimum mass | Maximum mass |", "|---|---|---|"]
    rows = [("Mass (kg)", lambda c: f"{c.mass:.3f}")]
    if spec.rotors or spec.heli is not None:
        rows += [
            ("Hover throttle", lambda c: f"{c.learned_hover:.3f}"),
            ("Thrust to weight", lambda c: f"{c.twr:.2f}"),
            ("Hover rotor frequency (Hz)", lambda c: f"{c.hover_hz:.1f}"),
            ("Response time constant (ms)", lambda c: f"{1e3 * c.tau_m:.1f}"),
        ]
    if spec.rotors and spec.heli is None:
        ends = {id(c): pack_ends(vehicle, c) for c in (vehicle.min, vehicle.max)}
        lean = {id(c): min(lean_limit(c), ends[id(c)].lean_full) for c in (vehicle.min, vehicle.max)}  # the firmware limit does not know the sag
        rows += [
            ("Lean limit that holds altitude, full / empty pack (deg)", lambda c: f"{lean[id(c)]:.0f} / {min(lean_limit(c), ends[id(c)].lean_empty):.0f}"),
            ("Level acceleration at that lean, full pack (m/s^2)", lambda c: f"{G * math.tan(math.radians(lean[id(c)])):.1f}"),
            ("Thrust to weight with battery sag, full / empty pack", lambda c: f"{ends[id(c)].twr_full:.2f} / {ends[id(c)].twr_empty:.2f}"),
            ("Hover ESC duty, full / empty pack", lambda c: f"{ends[id(c)].hover_duty_full:.2f} / {ends[id(c)].hover_duty_empty:.2f}"),
            ("Hover current, full / empty pack (A)", lambda c: f"{ends[id(c)].hover_current_full:.1f} / {ends[id(c)].hover_current_empty:.1f}"),
            (f"Hover time on {100 * USABLE:.0f} % of the pack (min)", lambda c: f"{hover_minutes(vehicle, c, ends[id(c)]):.1f}"),
            ("Battery current at full throttle (A)", lambda c: f"{ends[id(c)].full_current:.0f}"),
            ("Largest motor current at full throttle (A)", lambda c: f"{ends[id(c)].motor_current_max:.1f}"),
            ("Heat in the hottest motor in hover (W)", lambda c: f"{ends[id(c)].hover_loss:.1f}"),
        ]
    from .cruise import climb_rate, cruise  # it uses level_trim

    flights = {id(c): (cruise(vehicle, c), climb_rate(vehicle, c)) for c in (vehicle.min, vehicle.max)}
    best = lambda c, k: flights[id(c)][0].__getattribute__(k)
    if all(f for f, _ in flights.values()):
        rows += [
            (f"Longest range on {100 * USABLE:.0f} % of the pack (km, at m/s)", lambda c: f"{best(c, 'km').max():.1f} at {best(c, 'speed')[best(c, 'range_index')]:.0f}"),
            (f"Longest flight on {100 * USABLE:.0f} % of the pack (min, at m/s)", lambda c: f"{best(c, 'minutes').max():.1f} at {best(c, 'speed')[best(c, 'endurance_index')]:.0f}"),
            ("Battery current at the range speed (A)", lambda c: f"{best(c, 'current')[best(c, 'range_index')]:.1f}"),
        ]
    if all(rate for _, rate in flights.values()):
        rows += [("Climb rate at full throttle (m/s)", lambda c: f"{flights[id(c)][1]:.1f}")]
    if spec.rotors and spec.heli is None and not spec.wings:
        rows += [
            ("Max level speed / steady wind at default lean (m/s)",
             lambda c: f"{level_speed(vehicle, c, min(ANGLE_MAX_DEFAULT, lean_limit(c))):.1f}"),
            ("Max level speed at any lean (m/s)",
             lambda c: f"{level_speed(vehicle, c, 89.0):.1f}"),
        ]
    rows += [("Inertia Ixx, Iyy, Izz (kg m^2)", lambda c: ", ".join(f"{x:.4g}" for x in c.inertia))]
    if spec.rotors or spec.heli is not None:  # the hover case of a plane without rotors is a placeholder
        rows += [
            ("Authority roll, pitch, yaw (rad/s^2 per unit command)", lambda c: ", ".join(f"{x:.4g}" for x in c.ka)),
            ("Morphology invariants", lambda c: ", ".join(f"{x:.3g}" for x in c.invariants)),
        ]
    lines += [f"| {name} | {f(vehicle.min)} | {f(vehicle.max)} |" for name, f in rows]
    if spec.heli is not None:
        lines += ["", f"Main rotor head speed: {spec.heli.head_rpm:.0f} RPM, {spec.heli.blades} blades ({spec.heli.head_type} head). "
                  f"Firmware: `arducopter-heli` 4.7. Gyro filter: {vehicle.gyro_filter_hz:.0f} Hz.", ""]
    elif spec.rotors:
        lines += ["", f"Thrust curve exponent: {vehicle.prop.expo:.2f}. Maximum static thrust of one rotor: "
                  f"{float(vehicle.prop.thrust(1.0)):.1f} N. Gyro filter: {vehicle.gyro_filter_hz:.0f} Hz.", ""]
    else:
        wings = "; ".join(f"{w.area:.3g} m^2, span {w.span:.3g} m" for w in spec.wings)
        lines += ["", f"Fixed-wing configuration ({wings}). Gyro filter: {vehicle.gyro_filter_hz:.0f} Hz.", ""]
    if spec.wings:
        v_stall = aero.stall_speed(spec, vehicle.max.mass)
        v_level = aero.max_level_speed(vehicle)
        lines += [("The two speeds below are for sea level. " if spec.site else "") + f"Stall speed at maximum mass is {v_stall:.1f} m/s."]
        if v_level is not None:
            lines += [f"Max level speed at maximum mass is {v_level:.1f} m/s.", ""]
        else:
            lines += ["Max level speed is not available without forward thrust data.", ""]
    if spec.rotors and spec.heli is None:
        given = "`battery.resistance_mohm`" if spec.battery_resistance is not None else \
            f"an estimate from the cell mass of a {spec.battery_chemistry} pack; give `battery.resistance_mohm` for your pack"
        lines += [f"Battery: {spec.cells} cells ({spec.battery_chemistry}), internal resistance {1e3 * battery_resistance(spec):.1f} mohm ({given}). "
                  f"The full pack is {spec.cell_v_max:.2f} V per cell at rest. The empty pack is {spec.cell_v_min:.2f} V per cell under the load of hover "
                  "(`MOT_BAT_VOLT_MIN`). The thrust at full throttle includes the sag of the internal resistance. "
                  "The firmware keeps the loop gain constant as the pack drains (`MOT_BAT_VOLT_MAX`, `MOT_BAT_VOLT_MIN`) "
                  "only if it measures the battery voltage: set `BATT_MONITOR` for your power module.", ""]
        cap = "`battery.capacity_mah`" if spec.battery_capacity is not None else \
            f"an estimate from the cell mass of a {spec.battery_chemistry} pack; give `battery.capacity_mah` for your pack"
        lines += [f"Capacity: {1e3 * battery_capacity(spec):.0f} mAh ({cap}). The hover time is for a still-air hover on {100 * USABLE:.0f} % of the capacity. "
                  "Forward flight, wind and manoeuvres use more current. The ESC must carry the largest motor current at full throttle.", ""]
        empty = pack_ends(vehicle, vehicle.max)
        if empty.twr_empty <= 1.05:
            lines += [f"**Cannot hover at the end of the pack:** at maximum mass the thrust to weight at full throttle is {empty.twr_empty:.2f} "
                      f"at {spec.cell_v_min:.2f} V per cell. Land at a higher voltage (raise `battery.cell_v_min` and `BATT_LOW_VOLT`), "
                      "carry less payload, or use a larger battery or propeller.", ""]
        elif empty.lean_empty < ANGLE_MAX_DEFAULT:
            lines += [f"**Low thrust margin at the end of the pack:** at maximum mass the vehicle holds altitude only up to {empty.lean_empty:.0f} deg "
                      f"of lean at {spec.cell_v_min:.2f} V per cell (thrust to weight {empty.twr_empty:.2f}). "
                      "Wind and fast manoeuvres can make it sink. Land at a higher voltage or carry less payload.", ""]
    if spec.rotors and spec.heli is None and not spec.wings:
        lean_floor = math.degrees(math.acos(HOVER_MAX / LEAN_THROTTLE))
        lines += [f"Lean limit: in Alt Hold, Loiter and Auto the firmware limits the lean to acos(hover throttle / {LEAN_THROTTLE}), "
                  f"and to `ATC_ANGLE_MAX` ({ANGLE_MAX_DEFAULT:.0f} deg by default). This limit also sets the strongest wind that the vehicle can hold. "
                  f"The hover throttle limit of {HOVER_MAX} keeps it above {lean_floor:.0f} deg.", ""]
        drag_src = "given in `[aero] body_drag_area_m2`" if spec.body_drag_area_given else "estimated from body, battery, motors and arms"
        lines += [
            f"Level speed and wind: the drag of the rotors and of the body (`CdA = {spec.body_drag_area:.3g} m^2`, {drag_src}) against 0.8 of the full thrust, "
            "which falls with the inflow through the tilted rotors. The drag of the rotors in the airflow (H-force) comes from the propeller data and an estimated blade width. "
            "The speed at the default lean is also the strongest steady wind that the vehicle can hold. "
            "The speed at any lean is what a higher `ATC_ANGLE_MAX` allows.",
            "",
        ]
        v_def_worst = min(
            level_speed(vehicle, vehicle.min, min(ANGLE_MAX_DEFAULT, lean_limit(vehicle.min))),
            level_speed(vehicle, vehicle.max, min(ANGLE_MAX_DEFAULT, lean_limit(vehicle.max))),
        )
        if v_def_worst < WP_SPD_DEFAULT:
            safe_wp = max(0.5, round(0.8 * v_def_worst, 1))
            lines += [
                f"**High drag for default waypoint speed:** max level speed at default lean ({v_def_worst:.1f} m/s) is below the ArduCopter 4.7 "
                f"`WP_SPD` default ({WP_SPD_DEFAULT:.0f} m/s). Lower `WP_SPD` to {safe_wp:.1f} m/s or less, or raise `ATC_ANGLE_MAX`.",
                "",
            ]
    if (spec.rotors or spec.heli is not None) and hover_min < HOVER_MIN:
        lines += [f"Hover throttle is below the firmware minimum of MOT_THST_HOVER. The file has {HOVER_MIN}; the firmware applies the same limit.", ""]
    return lines


def _fixed_wing_gains(rows, yaw_damp: float, ff) -> list[str]:
    """The roll and pitch rows of the fixed-wing tuner, and the yaw damper, which has one gain."""
    lines = ["## Tuned gains (ArduPlane fixed-wing)", "", "| Axis | Rate P | Rate I | Rate D | Rate FF | FLTD (Hz) | FLTE (Hz) | Angle P (1/TCONST) |", "|---|---|---|---|---|---|---|---|"]
    for axis, row, f in zip(("roll", "pitch"), np.asarray(rows).tolist(), ff):
        lines.append(f"| {axis} | " + " | ".join(f"{x:.4g}" for x in (*row[:3], f, *row[3:])) + " |")
    return [*lines, f"| yaw damper (YAW2SRV_DAMP) | {yaw_damp:.4g} | | | | | | |"]


def _report_gains(spec, tuned: dict) -> list[str]:
    if not spec.rotors and spec.wings:
        return _fixed_wing_gains(*tuned["fixed_wing"])
    lines = ["## Tuned gains", "", "| Case | Axis | Rate P | Rate I | Rate D | FLTD (Hz) | FLTE (Hz) | Angle P |", "|---|---|---|---|---|---|---|---|"]
    for case, label in (("min", "Minimum mass"), ("max", "Maximum mass")):
        for axis, row in zip(("roll", "pitch", "yaw"), tuned[case].tolist()):
            lines.append(f"| {label} | {axis} | " + " | ".join(f"{x:.4g}" for x in row) + " |")
    if "fixed_wing" in tuned:  # a QuadPlane, tiltrotor or control-surface tailsitter: the VTOL gains, then the fixed-wing gains
        lines += ["", *_fixed_wing_gains(*tuned["fixed_wing"])]
    if spec.vtol is not None and spec.vtol.tilt_type == 3:
        yaw_deg, trim = bicopter_tilt_servo(spec)
        lines += ["", f"**Tilt servos (TiltMotorLeft 75, TiltMotorRight 76):** set SERVOx_MIN so the motor points forward (90 deg), "
                  f"SERVOx_TRIM so it points up and SERVOx_MAX so it tilts back by Q_TILT_YAW_ANGLE ({yaw_deg:g} deg). "
                  f"A linear servo over 1000 to 2000 us has its trim at {trim} us. The hover pitch and yaw gains are for this range."]
    return lines


def _report_forward_flight(vehicle: Vehicle, speed, hover_limit) -> list[str]:
    if not speed:
        return []
    spec = vehicle.spec
    wings = "; ".join(f"{w.area:.3g} m^2, span {w.span:.3g} m, at {np.degrees(w.incidence):.0f} deg to the rotor plane" for w in spec.wings)
    lines = ["", "## Forward flight", "",
             f"Wing{'s' if len(spec.wings) > 1 else ''}: {wings}. Firmware: ArduPlane QuadPlane tailsitter, motors only.",
             "The script interpolates the gains on the airspeed that the sensor shows and on the mass.", "",
             "A heavier vehicle is at the same schedule point at a higher airspeed (factor: square root of the mass ratio).", "",
             "| Airspeed, min / max mass (m/s) | Sensor airspeed at min mass (m/s) | Tilt forward, min / max mass (deg) | Throttle, min / max mass | Roll, pitch, yaw rate P at min mass | Bank rate (deg/s) |", "|---|---|---|---|---|---|"]
    for p in speed:
        lines.append(f"| {p.trims[0].airspeed:.1f} / {p.trims[1].airspeed:.1f} | {p.sensor:.1f} | {abs(np.degrees(p.trims[0].pitch)):.1f} / {abs(np.degrees(p.trims[1].pitch)):.1f} | "
                     f"{p.trims[0].throttle:.2f} / {p.trims[1].throttle:.2f} | " + ", ".join(f"{x:.4g}" for x in p.params[0, :, 0].tolist())
                     + (f" | {np.degrees(p.roll_rate):.0f} |" if p.airspeed > 0 else " | |"))
    slow = min(np.degrees(p.roll_rate) for p in speed[1:])
    lines += ["", "Bank rate: the largest steady roll rate about the wing chord, with no other rotation, that the motors can hold.",
              "The wing damps this roll. Rotors in one plane give little torque about their thrust axis."]
    if slow < BANK_RATE_LOW:
        lines += [f"**Low bank rate: {slow:.0f} deg/s.** The vehicle banks slowly in forward flight, and the yaw output can be at its limit. "
                  "Rotors with a cant angle (`axis` in `[[motors]]`) increase the bank rate."]
    demands = [vehicle.demand(t.command, t.throttle) for p in speed[1:] for t in p.trims]
    lo_d, hi_d = min(float(d.min()) for d in demands), max(float(d.max()) for d in demands)
    if lo_d < 0.05 or hi_d > 0.95:
        lines += ["", f"**Low motor headroom in forward flight:** level trim uses motor thrust demand from {lo_d:.2f} to {hi_d:.2f}. A small wing or CG error can saturate a motor."]
    if hover_limit is not None:
        limit = f"stay below {hover_limit:.1f} m/s" if hover_limit > 0 else "hover only"
        lines += ["", f"**No airspeed estimate: {limit}.** The script then uses the hover gains, and at a higher airspeed they do not meet their limits. The same limit applies if the script is off."]
    lines += ["", "In forward flight, each margin is for one loop with the two other loops closed.",
              f'Rows "hover gains at ...": hover gains at that airspeed. Limits: {tune.PM_CROSS_LIMIT:.0f} deg, {tune.GM_CROSS_LIMIT:.0f} dB.',
              f'Rows "... gains at ...": gains of one mass at the other mass. Limits: {tune.PM_CROSS_LIMIT:.0f} deg, {tune.GM_CROSS_LIMIT:.0f} dB.',
              f'Row "through the stall": between two points across the wing stall. Limits: {tune.PM_CROSS_LIMIT:.0f} deg, {tune.GM_CROSS_LIMIT:.0f} dB.']
    return lines


def _report_position(margins: dict) -> list[str]:
    """margins: outer.lowest."""
    lines = ["", "## Position and altitude loops", "",
             "The firmware gains around this tune (`PSC_NE_*`, `PSC_D_POS_P`, `PSC_D_VEL_P`). The parameter file does not change them. An estimate, the lower of the two mass cases:", "",
             "| Loop | Phase margin (deg) | Gain margin (dB) |", "|---|---:|---:|"]
    lines += [f"| {name} | {pm:.0f} | {gm:.1f} |" for name, (pm, gm) in margins.items()]
    under = [name for name, (pm, gm) in margins.items() if pm < tune.PM_LIMIT or gm < tune.GM_LIMIT]
    return lines + ["", f"Less than {tune.PM_LIMIT:g} deg or {tune.GM_LIMIT:g} dB: {', '.join(under)}. The motors of this vehicle are slow. Look for a slow oscillation in ALT_HOLD first, then in LOITER."
                    if under else "The firmware gains fit this vehicle.", ""]


def _report_margins(spec, checks: dict, speed) -> list[str]:
    lines = ["", "## Stability margins", "",
             "Worst case over six plant variants: nominal, soft flexible mode, stiff flexible mode, extra output delay, slow motor or servo, high authority with extra delay.",
             f"Limits: phase margin {tune.PM_LIMIT:g} deg, gain margin {tune.GM_LIMIT:g} dB.",
             f"Cross-case limits: {tune.PM_CROSS_LIMIT:.0f} deg, {tune.GM_CROSS_LIMIT:.0f} dB.", "",
             "| Case | Phase margin roll, pitch, yaw (deg) | Gain margin roll, pitch, yaw (dB) |", "|---|---|---|"]
    for name, (pm, gm) in checks.items():
        lines.append(f"| {name} | " + ", ".join(f"{x:.1f}" for x in pm.tolist()) + " | " + ", ".join(f"{x:.1f}" for x in gm.tolist()) + " |")
    if not spec.rotors and spec.wings:
        lua_note = "ArduPlane schedules fixed-wing rate gains by airspeed natively; no `ardumorph.lua` is generated or needed."
    elif spec.frame_class is None:
        lua_note = "`ardumorph.lua` is **required**: it provides the motor mixer (`FRAME_CLASS` = 17)."
    elif speed:
        lua_note = "`ardumorph.lua` is **required** for airspeed gain scheduling in forward flight."
    elif spec.heli is not None:
        lua_note = "`ardumorph.lua` is **optional** for helicopters: it keeps the fixed minimum-mass gains (`lambda = 0`, no collective mass estimation) and adds the oscillation guard and feel dial."
    elif spec.mass_max > spec.mass_min:
        lua_note = "`ardumorph.lua` schedules the gains with payload mass and runs the oscillation guard."
    elif spec.vtol is not None or spec.surfaces:
        lua_note = "`ardumorph.lua` is **optional** for this fixed-mass configuration; the script adds the oscillation guard and feel dial."
    else:
        lua_note = "`ardumorph.lua` is **optional** for this fixed-mass standard frame (`MOT_HOVER_LEARN` is enabled in `.param`); the script adds the oscillation guard and feel dial."
    return lines + [lua_note, ""]


def report(vehicle: Vehicle, tuned: dict, checks: dict, maiden: bool, start, result, speed=None, hover_limit=None, factor=1.0, takeoff=1.0, first_flight=False, position=None) -> str:
    """Markdown summary of one prediction."""
    lines = _report_banner(vehicle, maiden, factor, takeoff, first_flight)
    lines += _report_model(vehicle)
    lines += _report_gains(vehicle.spec, tuned)
    lines += _report_forward_flight(vehicle, speed, hover_limit)
    lines += _report_margins(vehicle.spec, checks, speed)
    if position:
        lines += _report_position(position)
    change = np.log((result.params / np.maximum(start, 1e-9))[(start > 0) & (result.params > 0)])
    lines += ["", "## Surrogate and refinement", "",
              f"Largest change from the start of the tuner to the refined value: {np.exp(np.abs(change).max()):.2f} times.", ""]
    return "\n".join(lines)
