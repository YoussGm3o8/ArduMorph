"""Write the results: ArduCopter parameter file, onboard Lua script, report."""

from pathlib import Path

import numpy as np

from . import params as table
from . import tune
from .physics import HOVER_MIN, SPIN_MAX, SPIN_MIN, MassCase, Vehicle, accel_limits, vertical_gains
from .sim import INPUT_TC

AXES = ("RLL", "PIT", "YAW")
ACC = ("R", "P", "Y")
FLTD_YAW = (5.0, 50.0)
BANK_RATE_LOW = 30.0  # deg/s: below this, the report tells the user that the vehicle banks slowly


def scheduled(vehicle: Vehicle, case: MassCase, tuned) -> dict:
    """Parameters that depend on mass. tuned: [3, 6] rate P, I, D, FLTD, FLTE, angle P for roll, pitch, yaw."""
    out = {}
    acc = np.degrees(accel_limits(case))
    for i, (axis, acc_name) in enumerate(zip(AXES, ACC)):
        p, i_gain, d, fltd, flte, ang_p = (float(x) for x in tuned[i])
        fltt = vehicle.target_filter_hz()[i]
        if d == 0:  # yaw has no D term; the filter stays at a valid value
            fltd = min(max(fltt, FLTD_YAW[0]), FLTD_YAW[1])
        out |= {
            f"ATC_RAT_{axis}_P": p, f"ATC_RAT_{axis}_I": i_gain, f"ATC_RAT_{axis}_D": d,
            f"ATC_RAT_{axis}_FLTD": fltd, f"ATC_RAT_{axis}_FLTE": flte,
            f"ATC_ANG_{axis}_P": ang_p, f"ATC_ACC_{acc_name}_MAX": float(acc[i]),
        }
    out |= dict(zip(("MOT_THST_HOVER", "PSC_D_ACC_P", "PSC_D_ACC_I"), vertical_gains(case.hover)))
    return {k: _round(v) for k, v in out.items()}


def notch(vehicle: Vehicle, esc_telemetry: bool) -> dict:
    """Harmonic notch on the rotor frequency.

    Mode 3 follows ESC RPM; FREQ is then the lowest notch frequency, half of the hover frequency (firmware minimum 10 Hz).
    Mode 1 scales FREQ with sqrt(throttle / REF), so FREQ and REF are the hover values at minimum mass.
    """
    lo = vehicle.min
    hz = max(0.5 * lo.hover_hz, 10.0) if esc_telemetry else lo.hover_hz
    return {
        "INS_HNTCH_ENABLE": 1,
        "INS_HNTCH_MODE": 3 if esc_telemetry else 1,
        "INS_HNTCH_FREQ": _round(hz),
        "INS_HNTCH_BW": _round(hz / 2),
        "INS_HNTCH_ATT": 40,
        "INS_HNTCH_REF": 1.0 if esc_telemetry else _round(lo.hover),
        "INS_HNTCH_HMNCS": 1 | 1 << (vehicle.spec.prop_blades - 1),  # rotation frequency and blade-pass frequency
    }


def fixed(vehicle: Vehicle) -> dict:
    """Parameters that do not change in flight."""
    spec = vehicle.spec
    out = {f"ATC_RAT_{axis}_FLTT": hz for axis, hz in zip(AXES, vehicle.target_filter_hz())}
    out |= notch(vehicle, spec.esc_telemetry)
    out |= {
        "ATC_INPUT_TC": INPUT_TC,
        "INS_GYRO_FILTER": int(vehicle.gyro_filter_hz),
        "MOT_THST_EXPO": vehicle.prop.expo,
        "MOT_HOVER_LEARN": 0,
        "MOT_SPIN_MIN": SPIN_MIN,
        "MOT_SPIN_MAX": SPIN_MAX,
        "MOT_BAT_VOLT_MAX": spec.cells * spec.cell_v_max,
        "MOT_BAT_VOLT_MIN": spec.cells * spec.cell_v_min,
        "SCR_ENABLE": 1,
        "SCR_HEAP_SIZE": 204800,
    }
    if spec.frame_class is not None:
        out |= {"FRAME_CLASS": spec.frame_class, "FRAME_TYPE": spec.frame_type}
    else:
        out |= {"FRAME_CLASS": 17}  # dynamic scripting matrix: ardumorph.lua is the mixer
    return {k: _round(v) for k, v in out.items()}


def plane_setup(motors: int, view_deg: float) -> dict:
    """ArduPlane parameters of a motor-only QuadPlane tailsitter. view_deg: pitch of the hover frame from the fixed-wing frame."""
    return {
        "Q_ENABLE": 1,
        "Q_TAILSIT_ENABLE": 2,  # no control surfaces: the motors control the attitude in all modes
        "Q_TAILSIT_MOTMX": (1 << motors) - 1,
        "Q_TRIM_PITCH": view_deg - 90,  # the firmware adds this to the 90 deg of a tailsitter. The documented range is -10 to 10.
        "Q_TAILSIT_ANGLE": round(min(45.0, 0.7 * view_deg)),  # forward tilt that completes the change to fixed-wing flight
        "Q_TAILSIT_ANG_VT": round(min(45.0, 0.7 * view_deg)),
        "Q_OPTIONS": 1 << 14,  # the tilt limit in Q modes is Q_A_ANGLE_MAX only
        "SCHED_LOOP_RATE": 400,  # the tune is for a 400 Hz loop; the QuadPlane default is 300
    }


def firmware_values(vehicle: Vehicle, values: dict) -> dict:
    """The parameter file content for the firmware of this vehicle: ArduPlane names and setup for a vehicle with a wing."""
    table.check(values)
    wing = vehicle.spec.wing
    if wing is None:
        return values
    return table.plane(values) | plane_setup(len(vehicle.spec.rotors), float(np.degrees(wing.incidence)))


def _round(value):
    return value if isinstance(value, int) else float(f"{value:.4g}")


def _number(value) -> str:
    """Methodic Configurator number format."""
    return format(value, ".9f").rstrip("0").rstrip(".")  # more digits than the 6 of Methodic Configurator: a D gain can be 2e-5


def param_file(values: dict, comment: str) -> str:
    """Mission Planner / Methodic Configurator text: one `NAME,value  # comment` line for each parameter, in Mission Planner order."""
    return "".join(f"{name},{_number(values[name])}  # {comment}\n" for name in sorted(values, key=lambda n: n.split("_")))


def write(out_dir, vehicle: Vehicle, values: dict, script: str, report: str):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    (out / "ardumorph.param").write_text(param_file(firmware_values(vehicle, values), "ArduMorph, minimum-mass set"))
    (out / "report.md").write_text(report)
    (out / "ardumorph.lua").write_text(script)


def report(vehicle: Vehicle, tuned: dict, checks: dict, maiden: bool, start, result, speed=None, hover_limit=None) -> str:
    """Markdown summary of one prediction. start: surrogate output [6, 6]. result: tune.Tuned of the refinement.

    speed: predict.SpeedPoint list of a vehicle with a wing; start is then the analytic start of the tuner.
    hover_limit: m/s on the airspeed sensor, the highest schedule airspeed where the hover gains meet their limits. None: all airspeeds.
    """
    spec = vehicle.spec
    lines = [f"# ArduMorph report: {spec.name}", ""]
    if maiden:
        lines += ["**Maiden factor active.** The vehicle is outside the training cohort.",
                  "The loop bandwidth is lower: rate P and angle P x 0.70, rate I x 0.49. Do a careful first hover.", ""]
    lines += ["## Airframe model", "",
              "| | Minimum mass | Maximum mass |", "|---|---|---|"]
    rows = [
        ("Mass (kg)", lambda c: f"{c.mass:.3f}"),
        ("Hover throttle", lambda c: f"{c.hover:.3f}"),
        ("Thrust to weight", lambda c: f"{c.twr:.2f}"),
        ("Hover rotor frequency (Hz)", lambda c: f"{c.hover_hz:.1f}"),
        ("Thrust time constant (ms)", lambda c: f"{1e3 * c.tau_m:.1f}"),
        ("Inertia Ixx, Iyy, Izz (kg m^2)", lambda c: ", ".join(f"{x:.4g}" for x in c.inertia)),
        ("Authority roll, pitch, yaw (rad/s^2 per unit command)", lambda c: ", ".join(f"{x:.4g}" for x in c.ka)),
        ("Morphology invariants", lambda c: ", ".join(f"{x:.3g}" for x in c.invariants)),
    ]
    lines += [f"| {name} | {f(vehicle.min)} | {f(vehicle.max)} |" for name, f in rows]
    lines += ["", f"Thrust curve exponent: {vehicle.prop.expo:.2f}. Maximum static thrust of one rotor: "
              f"{float(vehicle.prop.thrust(1.0)):.1f} N. Gyro filter: {vehicle.gyro_filter_hz:.0f} Hz.", ""]
    if vehicle.min.hover < HOVER_MIN:
        lines += [f"Hover throttle is below the firmware minimum of MOT_THST_HOVER. The file has {HOVER_MIN}; "
                  "the firmware applies the same limit.", ""]

    lines += ["## Tuned gains", "", "| Case | Axis | Rate P | Rate I | Rate D | FLTD (Hz) | FLTE (Hz) | Angle P |", "|---|---|---|---|---|---|---|---|"]
    for case, label in (("min", "Minimum mass"), ("max", "Maximum mass")):
        for axis, row in zip(("roll", "pitch", "yaw"), tuned[case].tolist()):
            lines.append(f"| {label} | {axis} | " + " | ".join(f"{x:.4g}" for x in row) + " |")

    if speed:
        wing = spec.wing
        lines += ["", "## Forward flight", "",
                  f"Wing: {wing.area:.3g} m^2, span {wing.span:.3g} m, at {np.degrees(wing.incidence):.0f} deg to the rotor plane. Firmware: ArduPlane QuadPlane tailsitter, motors only.",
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
        if hover_limit is not None:
            limit = f"stay below {hover_limit:.1f} m/s" if hover_limit > 0 else "hover only"
            lines += ["", f"**No airspeed estimate: {limit}.** The script then uses the hover gains, and at a higher airspeed they do not meet "
                      "their limits. The same limit applies if the script is off."]
        lines += ["", "In forward flight, each margin is for one loop with the two other loops closed.",
                  "Rows \"hover gains at ...\": the hover gains at that airspeed. The script uses them when it has no airspeed estimate. "
                  f"Limits: {tune.PM_CROSS_LIMIT:.0f} deg, {tune.GM_CROSS_LIMIT:.0f} dB.",
                  f"Rows \"... gains at ...\": the gains of one mass at the other mass. Limits: {tune.PM_CROSS_LIMIT:.0f} deg, {tune.GM_CROSS_LIMIT:.0f} dB.",
                  "Row \"through the stall\": the schedule has one point on each side of the wing stall. The vehicle is between them for a short time. "
                  f"Limits: {tune.PM_CROSS_LIMIT:.0f} deg, {tune.GM_CROSS_LIMIT:.0f} dB."]

    lines += ["", "## Stability margins", "",
              "Worst case over four plant variants: nominal, soft arm mode, stiff arm mode, one more loop of delay.",
              f"Limits: phase margin {tune.PM_LIMIT:.0f} deg, gain margin {tune.GM_LIMIT:.0f} dB.",
              f"Limits for the last two rows (the gains of one mass case at the other mass): {tune.PM_CROSS_LIMIT:.0f} deg, {tune.GM_CROSS_LIMIT:.0f} dB.",
              "The vehicle is in such a state for a few seconds after a payload change, and at all times if the Lua script is off.", "",
              "| Case | Phase margin roll, pitch, yaw (deg) | Gain margin roll, pitch, yaw (dB) |", "|---|---|---|"]
    for name, (pm, gm) in checks.items():
        lines.append(f"| {name} | " + ", ".join(f"{x:.1f}" for x in pm.tolist()) + " | " + ", ".join(f"{x:.1f}" for x in gm.tolist()) + " |")

    change = (result.params / start.clamp(min=1e-9))[start > 0]
    lines += ["", "## Surrogate and refinement", "",
              f"Largest change from the {'analytic' if speed else 'surrogate'} start to the refined value: {float((change.log().abs()).max().exp()):.2f} times.", ""]
    return "\n".join(lines)
