"""Baseline 2: the two ArduPilot in-flight tuners, the VTOL-quicktune.lua applet and the AUTOTUNE mode, in the ArduMorph SITL plant.

The applet raises rate D, then rate P, of roll, pitch and yaw until the controller output oscillates.
Then it cuts the gain by QUIK_GAIN_MARGIN. It sets I from P and the PID filters from INS_GYRO_FILTER.
"""

from pathlib import Path

from . import lua, sitl

SWITCH = 6  # index of RC7 in Sitl.rc; RC7_OPTION = 300 is the applet switch
TUNED = [f"ATC_RAT_{axis}_{suffix}" for axis in ("RLL", "PIT", "YAW") for suffix in ("P", "I", "D", "FLTT", "FLTD", "FLTE", "SMAX")]
TIMEOUT = 900.0  # simulation seconds for the tune


AUTOTUNED = [f"ATC_RAT_{axis}_{suffix}" for axis in ("RLL", "PIT", "YAW") for suffix in ("P", "I", "D", "FLTE")] + [
    f"ATC_ANG_{axis}_P" for axis in ("RLL", "PIT", "YAW")] + [f"ATC_ACC_{axis}_MAX" for axis in "RPY"]


def _mixer(vehicle):
    """FRAME_CLASS = 17: the ArduMorph script loads the mixer and changes no parameter."""
    return lua.mixer_only(lua.render(vehicle, {}, {}, {"angle_p": 1, "accel": 1, "input_tc": 1}))


def autotune(vehicle, start_values: dict, run_dir, instance=0, payload=None, rough=None) -> dict:
    """Fly the AUTOTUNE mode (all three axes, default settings) from start_values, at maximum mass or with a payload (kg)."""
    script = _mixer(vehicle) if vehicle.spec.frame_class is None else None
    with sitl.Sitl(vehicle, run_dir, start_values, script, payload=payload, speedup=8.0, instance=instance, rough=rough) as s:
        s.takeoff(20)
        s.mode("LOITER")  # AUTOTUNE holds the position if it starts from LOITER
        s.pump(5)
        s.mode("AUTOTUNE")

        def done():
            failed = [t for t in s.texts if t.startswith("AutoTune:") and "Failed" in t]
            if failed:
                raise RuntimeError(f"autotune stopped: {s.texts[-6:]}")
            return any("AutoTune: Success" in t for t in s.texts)

        s.pump(until=done, timeout=2400)
        s.mode("LOITER")
        s.mode("AUTOTUNE")  # the second entry flies the tuned gains; a disarm in this mode saves them
        s.pump(2)
        s.land()
        return {name: s.get_param(name) for name in AUTOTUNED}


def quicktune(vehicle, start_values: dict, run_dir, instance=0, payload=None, rough=None) -> dict:
    """Fly the applet from start_values, at maximum mass or with a payload (kg). Returns the tuned rate parameters; overlay them on start_values."""
    applet = sitl.binary().parents[3] / "libraries/AP_Scripting/applets/VTOL-quicktune.lua"
    if not applet.is_file():
        raise RuntimeError(f"missing {applet}")

    # the applet and the ArduMorph mixer script share the Lua heap: the 100 kB of an ArduMorph export is too small for both
    values = start_values | {"RC7_OPTION": 300, "SCR_HEAP_SIZE": max(int(start_values.get("SCR_HEAP_SIZE", 0)), 204800)}
    s = sitl.Sitl(vehicle, run_dir, values, applet.read_text(encoding="utf-8"), payload=payload, speedup=8.0, instance=instance, rough=rough)
    mixer = Path(run_dir) / "scripts/mixer.lua"
    if vehicle.spec.frame_class is None:
        mixer.write_text(_mixer(vehicle), encoding="utf-8")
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

