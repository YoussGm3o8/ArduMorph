"""Baseline 2: the ArduPilot in-flight tuner (VTOL-quicktune.lua applet) in the ArduMorph SITL plant.

The applet raises rate D, then rate P, of roll, pitch and yaw until the controller output oscillates.
Then it cuts the gain by QUIK_GAIN_MARGIN. It sets I from P and the PID filters from INS_GYRO_FILTER.
"""

from pathlib import Path

from . import lua, sitl

SWITCH = 6  # index of RC7 in Sitl.rc; RC7_OPTION = 300 is the applet switch
TUNED = [f"ATC_RAT_{axis}_{suffix}" for axis in ("RLL", "PIT", "YAW") for suffix in ("P", "I", "D", "FLTT", "FLTD", "FLTE", "SMAX")]
TIMEOUT = 900.0  # simulation seconds for the tune


def quicktune(vehicle, start_values: dict, run_dir, instance=0) -> dict:
    """Fly the applet at maximum mass from start_values. Returns the tuned rate parameters; overlay them on start_values."""
    applet = sitl.binary().parents[3] / "libraries/AP_Scripting/applets/VTOL-quicktune.lua"
    if not applet.is_file():
        raise RuntimeError(f"missing {applet}")

    values = start_values | {"RC7_OPTION": 300}
    s = sitl.Sitl(vehicle, run_dir, values, applet.read_text(), speedup=8.0, instance=instance)
    mixer = Path(run_dir) / "scripts/mixer.lua"
    if vehicle.spec.frame_class is None:  # FRAME_CLASS = 17: the ArduMorph script loads the mixer and changes no parameter
        mixer.write_text(lua.mixer_only(lua.render(vehicle, {}, {}, {"angle_p": 1, "accel": 1, "input_tc": 1})))
    else:
        mixer.unlink(missing_ok=True)

    def done():
        stopped = [t for t in s.texts if "ABORTING" in t or "reverted" in t or "Internal Error" in t]
        if stopped:
            raise RuntimeError(f"quicktune stopped: {stopped[-1]}")
        return "Tuning: DONE" in s.texts

    with s:
        s.takeoff(10)
        s.pump(5)
        s.set_params({"QUIK_ENABLE": 1})  # a script parameter does not take its value from the defaults file
        s.rc[SWITCH] = 1500  # middle: tune. The sticks stay centred, or the applet pauses.
        s.pump(until=done, timeout=TIMEOUT)
        s.rc[SWITCH] = 2000  # high: save. Without it the applet reverts the gains at disarm.
        s.pump(until=lambda: "Tuning: saved" in s.texts, timeout=10)
        tuned = {name: s.get_param(name) for name in TUNED}
        s.land()
    return tuned

