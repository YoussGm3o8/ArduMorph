"""The reference set of ardumorph/noise.py: SITL hover logs of the rough plant with known motor frequency, bending mode and noise.

    python tests/noise_flights.py fly --out ~/am_noise_runs/ref --instance 200 --jobs 2
    python tests/noise_flights.py score ~/am_noise_runs/ref
    python tests/noise_flights.py fly --out ~/am_noise_runs/tune --set tune     # then: compare --out ~/am_noise_runs/tune

Each flight: ArduMorph tune, takeoff to 10 m, 40 s of hover, the stick doublets of docs/flight-test.md section 4 on roll, pitch and
yaw. OUT/<case>/log.bin is the log and OUT/<case>/truth.json the truth of the plant: the speed of each rotor in the hover, the
bending mode and how far it is above the rest of the gyro signal (dB, from the signals of the plant, not from the log).
`compare` calibrates each vehicle of the set `tune` with its log, tunes it with and without the found bending mode, and flies the
standard test flight (chirps) with the two tunes in the same plant.
A case with a truth.json is not flown again. Needs ARDUMORPH_SITL_BIN and a Linux shell, as bench/flights.py.

The hover of the default rough plant does not excite its bending mode: in quad10 seed 1 the peak is 20 dB below the white gyro noise.
A case with `db` adds the propeller wash: a broadband force above 10 Hz that shakes the arms (the mode) and, less, the whole frame.
"""
import argparse
import json
import math
import multiprocessing
import shutil
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
# The gyro of SITL has steps of 1/1200 s and samples at 1 kHz. The raw log has the time of each sample, the other two do not: there the
# plant runs at 1 kHz, and the samples are even as those of a real sensor.
LOG = {"raw": {"INS_RAW_LOG_OPT": 9}, "batch": {"INS_LOG_BAT_MASK": 1, "INS_LOG_BAT_OPT": 4, "SIM_RATE_HZ": 1000}, "none": {"SIM_RATE_HZ": 1000}}


def case(vehicle, seed, log="raw", notch=1.0, mode=None, db=12.0, noise=0.01, blade=0.7, vibration=0.2, payload=0.0, hover=40.0, **params):
    """mode: the bending mode over 15 / arm length (Hz m); 0: no mode; None: the mode of sitl.Rough. db: the size of the wash,
    as the height of the mode peak over the white gyro noise; None: no wash. notch: INS_HNTCH_FREQ over its value, 0: off.
    blade: size of the blade-pass tone over the tone at the rotation frequency."""
    return dict(locals())


CASES = {
    # the default noise of sitl.Rough: the mode is far below the noise
    "quad10_default": case("quad10", 1, noise=0.03, db=None, blade=0.0),
    "quad5_default": case("quad5", 2, noise=0.03, db=None, blade=0.0),
    "hexa15_default": case("hexa15", 3, noise=0.03, db=None),
    "x8_default": case("x8_coax", 4, noise=0.03, db=None),
    "deadcat7_default": case("deadcat7", 5, noise=0.03, db=None),
    "y6_default": case("y6", 6, noise=0.03, db=None),
    # a mode that the wash excites
    "quad10_mode": case("quad10", 11, mode=0.75, db=14),
    "quad10_high": case("quad10", 12, mode=1.9, db=12),
    "quad5_mode": case("quad5", 13, mode=0.7, db=12),
    "hexa15_mode": case("hexa15", 14, mode=1.25, db=14),
    "hexa15_low": case("hexa15", 15, mode=0.75, db=16),
    "x8_mode": case("x8_coax", 16, mode=1.35, db=14),
    "deadcat7_mode": case("deadcat7", 17, mode=0.9, db=12),
    "y6_mode": case("y6", 18, mode=1.0, db=14),
    "tquad_mode": case("tquad", 19, mode=0.8, db=14),
    "quadplane_mode": case("quadplane", 28, mode=1.3, db=14),
    # the same wash on a rigid frame
    "quad10_rigid": case("quad10", 21, mode=0, db=14),
    "quad5_rigid": case("quad5", 22, mode=0, db=12),
    "hexa15_rigid": case("hexa15", 23, mode=0, db=16),
    "x8_rigid": case("x8_coax", 24, mode=0, db=14),
    "deadcat7_rigid": case("deadcat7", 25, mode=0, db=12),
    "tquad_rigid": case("tquad", 26, mode=0, db=14),
    "quadplane_rigid": case("quadplane", 27, mode=0, db=14),
    # traps: the mode at the motor frequency, a payload that makes the motors turn at different speeds, other gyro data
    "quad10_near": case("quad10", 31, mode=1.3, db=14),
    "quad10_batch": case("quad10", 32, log="batch", mode=0.8, db=14),
    "hexa15_batch": case("hexa15", 33, log="batch", mode=0, db=14),
    "quad5_batch": case("quad5", 34, log="batch", noise=0.03, db=None),
    "quad10_rate": case("quad10", 35, log="none", mode=0.8, db=14),
    "quad5_rate": case("quad5", 36, log="none", mode=0, db=12),
    "x8_rate": case("x8_coax", 37, log="none", mode=0, db=14),
    # a wrong notch
    "quad10_off": case("quad10", 41, notch=0, noise=0.03, db=None),
    "quad10_low25": case("quad10", 42, notch=0.75, noise=0.03, db=None),
    "quad10_high25": case("quad10", 43, notch=1.25, noise=0.03, db=None),
    "hexa15_off": case("hexa15", 44, notch=0, db=None),
    "hexa15_low25": case("hexa15", 45, notch=0.75, mode=1.25, db=14),
    "hexa15_high25": case("hexa15", 46, notch=1.25, db=None),
    "quad5_low25": case("quad5", 47, notch=0.75, db=None),
    "deadcat7_high25": case("deadcat7", 48, notch=1.25, db=None),
    "x8_off": case("x8_coax", 49, notch=0, db=None),
    "quad10_low25_rate": case("quad10", 50, notch=0.75, log="none", db=None),
    # a mode near the limit of 6 dB
    "quad10_weak8": case("quad10", 61, mode=0.8, db=8),
    "hexa15_weak8": case("hexa15", 62, mode=1.3, db=8),
    "y6_weak7": case("y6", 63, mode=0.8, db=7),
    "quad5_weak3": case("quad5", 64, mode=0.7, db=3),
    "quad10_weak1": case("quad10", 65, mode=0.8, db=1),
    "hexa15_weak1": case("hexa15", 66, mode=1.3, db=1),
    "y6_weak1": case("y6", 67, mode=0.8, db=1),
    "quad5_weak-1": case("quad5", 68, mode=0.7, db=-1),
    "tquad_weak1": case("tquad", 69, mode=0.7, db=1),
    # holdout: flown after the limits of ardumorph/noise.py were set with the cases above
    "new_tricopter_mode": case("tricopter", 71, mode=0.7, db=14),
    "new_tricopter_rigid": case("tricopter", 72, mode=0, db=14),
    "new_tricopter_low25": case("tricopter", 73, notch=0.75, db=None),
    "new_quad10_payload": case("quad10", 74, mode=0.8, db=12, payload=1.0),
    "new_quad10_default": case("quad10", 75, noise=0.03, db=None),
    "new_quad5_mode": case("quad5", 76, mode=0.55, db=12, blade=1.0),
    "new_quad5_high25": case("quad5", 77, notch=1.25, noise=0.03, db=None),
    "new_hexa15_mode": case("hexa15", 78, mode=0.9, db=10, vibration=0.4),
    "new_hexa15_low25": case("hexa15", 79, notch=0.75, mode=0, db=14),
    "new_x8_mode": case("x8_coax", 80, mode=1.15, db=12),
    "new_x8_high25": case("x8_coax", 81, notch=1.25, db=None),
    "new_y6_rigid": case("y6", 82, mode=0, db=14, vibration=0.1),
    "new_y6_off": case("y6", 83, notch=0, db=None),
    "new_deadcat7_mode": case("deadcat7", 84, mode=0.65, db=12),
    "new_tquad_mode": case("tquad", 85, mode=0.65, db=12, blade=0.3),
    "new_quadplane_mode": case("quadplane", 86, mode=1.0, db=12),
    "new_quadplane_low25": case("quadplane", 87, notch=0.75, db=None),
    "new_wing45_mode": case("wing45", 88, mode=0.8, db=12),
    # second holdout, for the weak modes: flown after MODE_DB was set
    "weak_quad10": case("quad10", 201, mode=0.75, db=-2),
    "weak_quad5": case("quad5", 202, mode=0.6, db=-3),
    "weak_hexa15": case("hexa15", 203, mode=1.0, db=0),
    "weak_y6": case("y6", 204, mode=1.05, db=-2),
    "weak_tricopter": case("tricopter", 205, mode=0.8, db=-1),
    "weak_deadcat7": case("deadcat7", 206, mode=0.75, db=-2),
    "weak_tquad": case("tquad", 207, mode=0.8, db=0),
    "weak_none_quad10": case("quad10", 211, mode=0, db=8),
    "weak_none_quad5": case("quad5", 212, mode=0, db=6),
    "weak_none_hexa15": case("hexa15", 213, mode=0, db=10),
    "weak_none_x8": case("x8_coax", 214, mode=0, db=8),
    "weak_none_deadcat7": case("deadcat7", 215, noise=0.03, db=None),
    "weak_none_tricopter": case("tricopter", 216, mode=0, db=5, vibration=0.4),
    # third holdout, for the changes that the second one caused (speed curve of the motors, tail servo, folded lines)
    "last_quad10_rate": case("quad10", 301, log="none", mode=0.7, db=12),
    "last_hexa15_rate": case("hexa15", 302, log="none", mode=1.2, db=10),
    "last_tricopter_rate": case("tricopter", 303, log="none", mode=0, db=8),
    "last_y6_low25_rate": case("y6", 304, log="none", notch=0.75, db=None),
    "last_y6_batch": case("y6", 305, log="batch", mode=0.8, db=12),
    "last_tricopter_batch": case("tricopter", 306, log="batch", mode=0, db=8),
    "last_tricopter_weak": case("tricopter", 307, mode=1.0, db=-1),
    "last_tricopter_high25": case("tricopter", 308, notch=1.25, noise=0.03, db=None),
    "last_quad5_rigid": case("quad5", 309, mode=0, db=8, blade=1.2),
    "last_quad5_weak": case("quad5", 310, mode=0.5, db=-2),
    "last_x8_weak": case("x8_coax", 311, mode=1.4, db=0),
    "last_deadcat7_low25": case("deadcat7", 312, notch=0.75, db=None),
    "last_quadplane_rigid": case("quadplane", 313, mode=0, db=8),
    "last_tquad_high25": case("tquad", 314, notch=1.25, db=None),
    # fourth holdout, for the changes that the third one and the logs of a real vehicle caused (copies of lines, height over the ground, a mode
    # in both halves of the hover, the notch width). Scored once with the code of the commit that added these lines
    "final_quad10_rate": case("quad10", 401, log="none", mode=0.6, db=12),
    "final_hexa15_rate": case("hexa15", 402, log="none", mode=1.1, db=12),
    "final_y6_rate": case("y6", 403, log="none", mode=0, db=10),
    "final_quad5_rate": case("quad5", 404, log="none", mode=0.5, db=10),
    "final_deadcat7_rate": case("deadcat7", 405, log="none", mode=0, db=10),
    "final_quad10_high25_rate": case("quad10", 406, log="none", notch=1.25, db=None),
    "final_hexa15_off_rate": case("hexa15", 407, log="none", notch=0, db=None),
    "final_quad10_batch": case("quad10", 408, log="batch", mode=0.9, db=12),
    "final_y6_batch": case("y6", 409, log="batch", mode=0, db=10),
    "final_x8_mode": case("x8_coax", 410, mode=1.3, db=8),
    "final_x8_rigid": case("x8_coax", 411, mode=0, db=10),
    "final_hexa15_weak": case("hexa15", 412, mode=1.15, db=0),
    "final_quad10_weak": case("quad10", 413, mode=0.85, db=-1),
    "final_deadcat7_weak": case("deadcat7", 414, mode=0.8, db=-1),
    "final_y6_low25": case("y6", 415, notch=0.75, db=None),
    "final_quad5_off": case("quad5", 416, notch=0, db=None),
    "final_tquad_rigid": case("tquad", 417, mode=0, db=12),
    "final_tricopter_mode": case("tricopter", 418, mode=0.9, db=10),
    # seed 419, quadplane with a mode: no log, this plant has not enough thrust to hover
    "final_quadplane_high25": case("quadplane", 420, notch=1.25, db=None),
    # after the one error of the fourth holdout: RATE logs only, the correction is for these
    "again_quad5_rate": case("quad5", 501, log="none", mode=0.55, db=12),
    "again_quad5_rigid_rate": case("quad5", 502, log="none", mode=0, db=12),
    "again_deadcat7_rate": case("deadcat7", 503, log="none", mode=0.7, db=12),
    "again_quad10_rate": case("quad10", 504, log="none", mode=0, db=12),
    "again_hexa15_rate": case("hexa15", 505, log="none", mode=0.9, db=10),
    "again_y6_rate": case("y6", 506, log="none", mode=0.75, db=10),
    "again_quad5_low25_rate": case("quad5", 507, log="none", notch=0.75, db=None),
    "again_tricopter_off_rate": case("tricopter", 508, log="none", notch=0, db=None),
    # after the one error of that set (the copy of a mode)
    "fresh_y6_rate": case("y6", 601, log="none", mode=0.7, db=14),
    "fresh_y6_rigid_rate": case("y6", 602, log="none", mode=0, db=12),
    "fresh_quad10_rate": case("quad10", 603, log="none", mode=0.55, db=14),
    "fresh_hexa15_rate": case("hexa15", 604, log="none", mode=1.2, db=14),
    "fresh_hexa15_rigid_rate": case("hexa15", 605, log="none", mode=0, db=12),
    "fresh_tricopter_rate": case("tricopter", 606, log="none", mode=0.8, db=12),
    "fresh_deadcat7_rate": case("deadcat7", 607, log="none", mode=0.85, db=14),
    "fresh_quad5_rate": case("quad5", 608, log="none", mode=0.6, db=14),
    "fresh_x8_rate": case("x8_coax", 609, log="none", mode=1.2, db=14),
    "fresh_quad10_batch": case("quad10", 610, log="batch", mode=0.7, db=12),
    "fresh_y6_batch": case("y6", 611, log="batch", mode=0.85, db=12),
    "fresh_hexa15_mode": case("hexa15", 612, mode=0.95, db=10),
}

# vehicles with a mode 25% or more away from 15 / arm length, for `compare`; the second value is the tune profile
TUNE = {
    "tune_quad10_soft": (case("quad10", 101, mode=0.3, db=14), "sport"),
    "tune_quad10_stiff": (case("quad10", 102, mode=1.9, db=14), "standard"),
    "tune_hexa15_soft": (case("hexa15", 103, mode=0.4, db=14), "sport"),
    "tune_y6_soft": (case("y6", 104, mode=0.3, db=14), "sport"),
    "tune_deadcat7_soft": (case("deadcat7", 105, mode=0.35, db=12), "standard"),
    "tune_x8_soft": (case("x8_coax", 106, mode=0.6, db=14), "standard"),
}


def psd(x, hz, n):
    w = np.hanning(n)
    seg = np.lib.stride_tricks.sliding_window_view(x, n, axis=0)[:: n // 2]  # [windows, axes, n]
    seg = seg - seg.mean(-1, keepdims=True)
    return np.fft.rfftfreq(n, 1 / hz), 2 * (np.abs(np.fft.rfft(seg * w)) ** 2).mean(0) / (hz * (w**2).sum())


def plant(c, base):
    """The airframe of a case: base (sitl.Airframe) with the wash, the blade-pass tone and the bending mode of the case. It keeps its signals."""
    from ardumorph import physics, sitl

    class Airframe(base):
        def __init__(self, vehicle, *args, **kw):
            super().__init__(vehicle, *args, **kw)
            if c["mode"] is not None:
                self.flex_hz = min(c["mode"] * physics.FLEX_HZ_M / vehicle.arm_length, 0.45 * sitl.SENSOR_HZ)
            wf = 2 * math.pi * (self.flex_hz or 1.3 * physics.FLEX_HZ_M / vehicle.arm_length)
            white = 2 * c["noise"] ** 2 / sitl.SENSOR_HZ  # (rad/s)^2/Hz of the gyro noise
            # rad/s^2/sqrt(Hz): on the frame, for a rotation as large as the white noise at the mode; on the mode, for a peak of db
            self.on_frame = 0.0 if c["db"] is None else math.sqrt(white) * wf
            self.on_mode = 0.0 if c["db"] is None else math.sqrt(10 ** (c["db"] / 10) * white) * wf / abs(sitl.FLEX_GAIN)
            self.random, self.slow, self.wash, self.kept = np.random.default_rng(c["seed"] + 77), np.zeros(3), np.zeros(3), []

        def step(self, pwm, dt):
            self.wash = np.zeros(3)
            if self.rotor.mean() > math.pi * self.vehicle.min.hover_hz:  # the rotors turn at more than half the hover speed
                x = self.random.normal(size=3) * math.sqrt(0.5 / dt)
                self.slow += (x - self.slow) * min(2 * math.pi * 10 * dt, 1.0)
                self.wash = x - self.slow
            push = self.wash * self.on_frame * np.diag(self.inertia)
            decay = math.exp(-dt / 0.5)  # step() lets the gust moment of the last step decay, then adds its own
            self._gust = self._gust + push / decay
            super().step(pwm, dt)
            self._gust = self._gust - push

        def _flex_step(self, accel, dt):
            return super()._flex_step(accel + self.wash * self.on_mode, dt)

        def _vibrate(self, dt, *state):
            super()._vibrate(dt, *state)
            blades = self.spec.prop_blades
            hz = self.rotor / (2 * math.pi)
            size = c["blade"] * (hz / self.vehicle.min.hover_hz) ** 2 * (hz * blades < sitl.SENSOR_HZ) * self.rough.vibration / math.sqrt(len(hz))
            self.gyro = self.gyro + np.array([size @ np.sin(blades * self.phase + k) for k in (0.0, 1.6, 0.7)])
            self.kept.append(np.r_[self.time, self.flex[:, 1], self.gyro, self.accel_body[2], hz])

    return Airframe


def fly(name, c, instance, out):
    from ardumorph import sitl
    from ardumorph.predict import predict
    from ardumorph.spec import load_spec

    folder, t0 = out / name, time.time()
    prediction = predict(load_spec(ROOT / f"examples/{c['vehicle']}.toml"))
    values = prediction.values | LOG[c["log"]] | c["params"]
    given, base = sitl.export.notch, sitl.Airframe

    def notch(vehicle, esc_telemetry):  # Sitl writes the notch again for the mode without telemetry
        n = given(vehicle, esc_telemetry)
        return n | ({"INS_HNTCH_FREQ": round(n["INS_HNTCH_FREQ"] * c["notch"], 1), "INS_HNTCH_BW": round(n["INS_HNTCH_BW"] * c["notch"], 1)}
                    if c["notch"] else {"INS_HNTCH_ENABLE": 0})

    sitl.export.notch, sitl.Airframe = notch, plant(c, base)
    rough = sitl.Rough(seed=c["seed"], noise=c["noise"], vibration=c["vibration"])
    try:
        with sitl.Sitl(prediction.vehicle, folder, values, prediction.script, payload=c["payload"], instance=instance, speedup=10, rough=rough) as s:
            s.takeoff(10)
            s.pump(8)
            start = s.sim_time
            s.pump(c["hover"])
            end = s.sim_time
            for channel in (0, 1, 3):
                for pwm in 2 * (1700, 1300) + (1500,):
                    s.rc[channel] = pwm
                    s.pump(0.5)
            s.pump(3)
            s.land()
            log, airframe = s.log_path(), s.airframe
    finally:
        sitl.export.notch, sitl.Airframe = given, base  # the next flight of this process starts from the plant of ArduMorph
    shutil.move(log, folder / "log.bin")
    shutil.rmtree(folder / "logs", ignore_errors=True)
    kept = np.array(airframe.kept)
    kept = kept[(kept[:, 0] > start) & (kept[:, 0] < end)]
    hz = 1 / float(np.median(np.diff(kept[:, 0])))
    rotors = kept[:, 8:]
    truth = {"case": c, "hover": [start, end], "rotor_hz": rotors.mean(0).tolist(), "rotor_std_hz": rotors.std(0).tolist(),
             "blades": airframe.spec.prop_blades, "mode_hz": airframe.flex_hz, "guard": [t for t in s.texts if "osc" in t], "seconds": round(time.time() - t0),
             "arm_hz": 15.0 / airframe.vehicle.arm_length, "hover_hz_spec": airframe.vehicle.min.hover_hz}
    if airframe.flex_hz:
        f, total = psd(kept[:, 4:7], hz, int(hz))
        _, rest = psd(kept[:, 4:7] - kept[:, 1:4], hz, int(hz))
        near = np.abs(f - airframe.flex_hz) < 0.02 * airframe.flex_hz + 0.6
        truth["mode_db"] = (10 * np.log10(total[:, near].mean(1) / rest[:, near].mean(1))).round(1).tolist()
    (folder / "truth.json").write_text(json.dumps(truth, default=float, indent=1))
    print(name, json.dumps({k: truth[k] for k in ("rotor_hz", "mode_hz", "guard", "seconds")} | {"mode_db": truth.get("mode_db")}, default=float), flush=True)


def compare(name, instance, out):
    """Tune with and without the mode that the log shows, fly the two tunes, and write OUT/<case>/compare.json."""
    import copy
    import tomllib

    from ardumorph import calibrate, sitl, validate
    from ardumorph.physics import analyze
    from ardumorph.predict import predict
    from ardumorph.spec import parse_spec

    c, profile = TUNE[name]
    given = tomllib.loads((ROOT / f"examples/{c['vehicle']}.toml").read_text(encoding="utf-8"))
    low, high = given["mass"]["min_kg"], given["mass"]["max_kg"]
    given["mass"]["max_kg"] = round(low + 0.5 * (high - low), 3)  # the weak rotors of some seeds do not lift the full payload within the throttle limit
    after, measured = calibrate.calibrate(given, out / name / "log.bin")
    before = copy.deepcopy(after)
    if measured.bending_hz:  # calibrate only prints it: the user confirms it
        after["mass"]["bending_hz"] = measured.bending_hz
    truth = json.loads((out / name / "truth.json").read_text())
    result, base = {"true_hz": truth["mode_hz"], "estimate_hz": truth["arm_hz"], "found_hz": measured.bending_hz, "profile": profile}, sitl.Airframe
    for key, d in (("before", before), ("after", after)):
        prediction = predict(parse_spec(d), profile=profile)
        gains = {k: v for k, v in prediction.values.items() if k.startswith(("ATC_RAT_RLL_", "ATC_RAT_PIT_", "ATC_ANG_RLL_P", "ATC_ANG_PIT_P"))}
        if key == "after" and gains == result["before"]["gains"]:
            result["after"] = "same tune"
            break
        sitl.Airframe = plant(c | {"db": None}, base)
        try:
            flown = validate.run(prediction, out / name / key, instance=instance, flown=analyze(parse_spec(given)), rough=sitl.Rough(seed=c["seed"], noise=c["noise"], vibration=c["vibration"]))
        finally:
            sitl.Airframe = base
        result[key] = {"gains": gains} | {k: round(v, 2) for k, v in flown.items() if k.startswith(("pm_", "gm_", "rate_error_"))}
    (out / name / "compare.json").write_text(json.dumps(result, indent=1))
    low = lambda r, k: min(v for n, v in r.items() if n.startswith(k) and not n.endswith("yaw"))
    show = lambda r: r if isinstance(r, str) else f"P {r['gains']['ATC_RAT_RLL_P']:.4f} D {r['gains']['ATC_RAT_RLL_D']:.5f} lowest margins {low(r, 'pm_'):.1f} deg {low(r, 'gm_'):.1f} dB"
    print(f"{name} ({profile}): mode {result['true_hz']:.1f} Hz, estimate {result['estimate_hz']:.1f}, found {result['found_hz']}; before: {show(result['before'])}; after: {show(result['after'])}", flush=True)


def worker(jobs, instance, out, what):
    for name in jobs:
        try:
            if what == "compare":
                compare(name, instance, out)
            else:
                fly(name, CASES[name] if name in CASES else TUNE[name][0], instance, out)
        except Exception as error:
            print(name, "FAILED", type(error).__name__, str(error)[:300], flush=True)


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("fly", "score", "compare"))
    ap.add_argument("folder", nargs="?", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--only", default="")
    ap.add_argument("--set", choices=("reference", "tune"), default="reference")
    ap.add_argument("--instance", type=int, default=200)
    ap.add_argument("--jobs", type=int, default=2)
    a = ap.parse_args(argv)
    out = a.out or a.folder
    if unknown := set(filter(None, a.only.split(","))) - {*CASES, *TUNE}:
        sys.exit(f"unknown cases: {', '.join(sorted(unknown))}")
    names = [n for n in (TUNE if a.set == "tune" or a.what == "compare" else CASES) if not a.only or n in a.only.split(",")]
    if a.what == "score":
        return score(out, names)
    import ardumorph

    if not Path(ardumorph.__file__).resolve().is_relative_to(ROOT):
        sys.exit(f"ardumorph is imported from {ardumorph.__file__}, not from {ROOT}: set PYTHONPATH={ROOT}")
    out.mkdir(parents=True, exist_ok=True)
    todo = [n for n in names if not (out / n / ("compare.json" if a.what == "compare" else "truth.json")).exists()]
    print(len(todo), "flights", flush=True)
    procs = [multiprocessing.get_context("fork").Process(target=worker, args=(todo[k :: a.jobs], a.instance + k, out, a.what)) for k in range(a.jobs)]
    for p in procs:
        p.start()
    for p in procs:
        p.join()


def score(out, names):
    """The result of ardumorph/noise.py on each log, and the exit criteria: rotor speeds within 3%, the mode within 5% where it is 6 dB
    above the rest of the signal and "not found" elsewhere, each correction within 5% of the motors, and no change of a right notch. A log
    that gives no answer on the mode or on the notch is not an error: these have their own lists."""
    from ardumorph import noise

    bad, silent, count = [], {"mode": [], "notch": []}, 0
    print("case                  rotors (Hz)    error %   mode true (dB) -> found         notch  verdict")
    for name in names:
        file = out / name / "truth.json"
        if not file.exists():
            continue
        count += 1
        truth = json.loads(file.read_text())
        result, rotors = noise.analyse(out / name / "log.bin"), np.array(truth["rotor_hz"])
        lines = np.array(result["motors"] or [math.nan])
        error = 100 * max(np.abs(lines - x).min() / x for x in rotors)  # of the rotor that is farthest from a line
        ghost = 100 * max(np.abs(rotors - x).min() / x for x in lines)
        over, true, found = max(truth.get("mode_db") or [-99]), truth["mode_hz"], result["mode"]
        shows = true > 0 and over >= 6
        if shows and found is None:
            silent["mode"].append(name)
        mode_ok = found is None or abs(found / true - 1) < 0.05 and true > 0 and over > 2
        new, factor = {n: x for n, _, x in result["changes"]}, truth["case"]["notch"]
        middle = 0.5 * (rotors.min() + rotors.max())
        if result["unsure"]:
            silent["notch"].append(name)
        notch_ok = bool(result["unsure"]) and not new or (not result["wrong"] and not new if factor == 1 else abs(new.get("INS_HNTCH_FREQ", 0) / middle - 1) < 0.05)
        fails = [n for n, ok in (("MOTOR", error < 3 and ghost < 3), ("MODE", mode_ok), ("NOTCH", notch_ok)) if not ok]
        bad += [f"{name}: {', '.join(fails)}"] if fails else []
        mode = (f"{true:6.1f} ({over:5.1f})" if true else "  none        ") + f" -> {f'{found:.1f}' if found else '-':6s}"
        change = f"{new['INS_HNTCH_FREQ']:.1f} Hz, true {middle:.1f}" if "INS_HNTCH_FREQ" in new else result["wrong"] or ("cannot tell" if result["unsure"] else "right")
        print(f"{name:20s} {rotors.min():6.1f} {rotors.max():6.1f}  {error:6.1f}    {mode}      {factor:4.2f}  {change}  {' '.join(fails)}", flush=True)
    print(f"{count} logs, " + (f"{len(bad)} with an error: {'; '.join(bad)}" if bad else "all criteria met" if count else "nothing to score"))
    for what, quiet in silent.items():
        print(f"cannot tell the {what}: {len(quiet)}" + (f" ({', '.join(quiet)})" if len(quiet) < count else ""))


if __name__ == "__main__":
    main(sys.argv[1:])
