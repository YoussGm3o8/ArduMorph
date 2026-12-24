"""ardumorph/noise.py on synthetic hover logs with known motor lines, bending mode and filters. The flights are in noise_flights.py."""

import json
import math
import struct
from pathlib import Path

import numpy as np
import pytest
from conftest import example

from ardumorph import calibrate, cli, noise, tune
from ardumorph.physics import FLEX_HZ_M, analyze
from ardumorph.spec import SpecError, parse_spec, to_toml

DATA = Path(__file__).parent / "data"
HZ = 1000.0  # gyro
PARAMS = {"INS_RAW_LOG_OPT": 9, "INS_GYRO_FILTER": 40, "INS_HNTCH_ENABLE": 1, "INS_HNTCH_MODE": 1, "INS_HNTCH_FREQ": 80, "INS_HNTCH_BW": 40, "INS_HNTCH_REF": 0.3,
          "INS_HNTCH_ATT": 40, "INS_HNTCH_HMNCS": 3, "INS_HNTCH_OPTS": 0, "MOT_PWM_MIN": 1000, "MOT_PWM_MAX": 2000,
          "ATC_RAT_RLL_P": 0.09, "ATC_RAT_RLL_I": 0.09, "ATC_RAT_RLL_D": 0.004, "ATC_RAT_RLL_FLTD": 20, "ATC_RAT_PIT_P": 0.09, "ATC_RAT_PIT_I": 0.09, "ATC_RAT_PIT_D": 0.004,
          "ATC_RAT_PIT_FLTD": 20}


def message(number, name, codes, columns: dict) -> bytes:
    """All rows of a message type as bytes. A column of [N, 32] is an int16 array ("a")."""
    kinds = {"Q": "<u8", "f": "<f4", "B": "u1", "H": "<u2", "N": "S16", "a": ("<i2", 32)}
    rows = np.empty(len(next(iter(columns.values()))), [("sync", "S2"), ("id", "u1")] + [(k, kinds[c]) if c != "a" else (k, *kinds[c]) for k, c in zip(columns, codes)])
    rows["sync"], rows["id"] = b"\xa3\x95", number
    for k, x in columns.items():
        rows[k] = x
    return struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, number, rows.dtype.itemsize, name.encode(), codes.encode(), ",".join(columns).encode()) + rows.tobytes()


def hover_log(path, rotors=(76.0, 78.0, 81.0, 83.0), mode=None, white=0.01, tone=0.15, blade=0.7, params=(), kind="raw", seconds=40.0, climb=True, sticks=True, throttle=0.3,
              plane=False, keep=None, gyro_hz=HZ, clock=None, extra=None, other=0.0, servo=False, curve=0.8,
              height=10.0, esc=None, spikes=0, late=False, profile=None, rpm_of=None, fixed=None, mode_from=0.0, edge=None, loop=6.0, size=1.0, wander=0.0):
    """A hover with a climb, stick doublets and a landing. mode: (Hz, dB over the white noise, damping), or a list of them. kind: the gyro data of the
    log ("raw": before and after, "post", "batch", "rate", "none"). keep: which raw samples the log has. clock: their time stamps.
    height: of the hover over the ground; None: no barometer. esc: ESC telemetry with this many times the true RPM. spikes: invalid samples of it.
    late: the control loop reads the newest gyro sample, which has two different ages in turn (1 kHz gyro, 400 Hz loop).
    profile: (s, throttle over the hover, m over the ground) in place of the climb and the landing. rpm_of: changes the RPM [motors, rows] (100 rows each second).
    fixed: Hz of a thin line that the motors do not change. mode_from: the mode starts at this time (s). edge: Hz of a two-pole filter that takes noise away. loop: Hz of the wide peak of the control loop.
    curve: the motor speed is the throttle of its ESC to this power. servo: a tail servo on the output of motor 7, as on a Tricopter. other: speed of a part that turns with the motors (a belt, a bearing cage), over the motor speed.
    size: of the line of this part over the motor line. wander: standard deviation of the speed of this part and of the `fixed` line, over their speed."""
    params = PARAMS | dict(params) | ({"FRAME_CLASS": 7, f"SERVO{len(rotors) + 1}_FUNCTION": 39} if servo else {})
    gyro_hz = 1200.0 if kind in ("rate", "none") else gyro_hz  # RATE is each third sample: 400 Hz
    n, random = int(seconds * gyro_hz), np.random.default_rng(1)
    t = np.arange(n) / gyro_hz
    up = np.interp(t, [0, 2, 2.2, 5, 5.5, seconds - 3, seconds - 2.8, seconds - 0.5, seconds - 0.4], [0, 0, 1.25, 1.25, 1, 1, 0.85, 0.85, 0]) if climb else \
        np.interp(t, [0, 2, 2.2, seconds - 0.5, seconds - 0.4], [0, 0, 1, 1, 0])
    if profile:
        up = np.interp(t, *profile[:2])
    push = np.zeros((3, n))
    if sticks:
        for axis in range(3):
            a = (t > seconds - 11 + 2 * axis) & (t < seconds - 9 + 2 * axis)
            push[axis, a] = 0.2 * np.sign(np.sin(2 * np.pi * 1.0 * (t[a] - t[a][0])))
    mix = np.array([[-1, 1, 1, -1], [1, -1, 1, -1], [1, 1, -1, -1]]) if len(rotors) == 4 else np.sign(random.normal(size=(3, len(rotors))))
    base = (np.array(rotors) / np.mean(rotors))[:, None] ** 2
    thrust = np.clip(throttle * up * base * (1 + mix.T @ push), 0, 1)
    speed = np.sqrt(thrust / (throttle * base)) * np.array(rotors)[:, None]
    phase = 2 * np.pi * np.cumsum(speed, 1) / gyro_hz
    gyro = white * random.normal(size=(3, n)) + 0.3 * push
    running = np.minimum(up, 1)
    slip = np.interp(t, np.arange(0, seconds + 1, 0.5), np.random.default_rng(7).normal(0, wander, int(2 * seconds) + 2)[:len(np.arange(0, seconds + 1, 0.5))])  # new speed each 0.5 s
    for i, p in enumerate(phase):
        for axis, shift in enumerate((0.0, 1.6, 0.7)):
            gyro[axis] += running * tone / 2 * (np.sin(p + shift + i) + blade * np.sin(2 * p + shift - i))
        if other:
            part = 2 * np.pi * np.cumsum(other * speed[i] * (1 + np.roll(slip, 700 * i))) / gyro_hz
            gyro += size * running * tone / 2 * np.sin(part + i + np.arange(3)[:, None])
    f = np.fft.rfftfreq(n, 1 / gyro_hz)
    s = 2j * np.pi * np.maximum(f, 1e-3)
    shaped = lambda gain: np.fft.irfft(np.fft.rfft(random.normal(size=(3, n))) * gain, n) * running
    gyro += shaped(3 * white * (2 * np.pi * loop) ** 2 / (s**2 + 2 * 0.3 * 2 * np.pi * loop * s + (2 * np.pi * loop) ** 2))  # the control loop
    for mode_hz, mode_db, damping in mode if isinstance(mode, list) else [mode] if mode else []:
        w = 2 * np.pi * mode_hz
        gyro += shaped(white * 10 ** (mode_db / 20) * 2 * damping * w * s / (s**2 + 2 * damping * w * s + w * w)) * (t >= mode_from)
    if edge:
        gyro += shaped(5 * white / (1 + (f / edge) ** 4) ** 0.5)
    if fixed:
        gyro += running * tone / 4 * np.sin(2 * np.pi * np.cumsum(fixed * (1 + slip)) / gyro_hz)
    notch = noise.notch_response(f, gyro_hz, params["INS_HNTCH_FREQ"] * math.sqrt(throttle / params["INS_HNTCH_REF"]) if params["INS_HNTCH_REF"] else params["INS_HNTCH_FREQ"],
                                 params["INS_HNTCH_BW"], params["INS_HNTCH_ATT"], params["INS_HNTCH_HMNCS"], params["INS_HNTCH_OPTS"]) if params["INS_HNTCH_ENABLE"] else 1.0
    after = np.fft.irfft(np.fft.rfft(gyro) * notch * noise.lowpass_response(f, gyro_hz, params["INS_GYRO_FILTER"]), n)
    us = np.rint(t * 1e6)

    data = [message(51, "PARM", "QNf", {"TimeUS": np.zeros(len(params)), "Name": np.array([k.encode() for k in params]), "Value": np.array(list(params.values()), float)})]
    slow = slice(None, None, round(gyro_hz / (50 if kind == "none" else 400)))
    at = lambda x: x[..., slow]
    deg, zero = np.degrees(at(after)), 0 * at(t)
    if late:  # 1200 Hz here: each second sample of the log is 0.5 ms old
        old = at(np.array([np.interp(t - 0.0005, t, y) for y in after]))
        deg[:, 1::2] = np.degrees(old[:, 1::2])
    if height is not None:
        low = np.random.default_rng(5).normal(0, 0.3, len(t[::120]))
        data.append(message(56, "BARO", "QBf", {"TimeUS": us[::120], "I": 0 * us[::120], "Alt": low + np.interp(t[::120], *(profile[::2] if profile else ([0, 2.2, 5, seconds - 3, seconds - 0.5], [0, 0, height, height, 0])))}))
    if esc:
        rows = us[::12]
        rpm = 60 * esc * speed[:, ::12] + np.random.default_rng(6).normal(0, 10, speed[:, ::12].shape)
        rpm[-1, 500:500 + 40 * spikes:40] = 630933.0
        rpm = rpm_of(rpm) if rpm_of else rpm
        data.append(message(57, "ESC", "QBf", {"TimeUS": np.tile(rows, len(rotors)), "Instance": np.repeat(np.arange(len(rotors)), len(rows)), "RPM": rpm.ravel()}))
    if not plane:
        data.append(message(50, "RATE", "Q" + "f" * 13, dict(zip("TimeUS,RDes,R,ROut,PDes,P,POut,YDes,Y,YOut,ADes,A,AOut,AOutSlew".split(","), (
            at(us), *(x for axis in range(3) for x in (np.degrees(0.3 * at(push[axis])), deg[axis], at(push[axis]))), zero, zero, at(throttle * up), at(throttle * up))))))
    else:
        data.append(message(50, "QTUN", "Qf", {"TimeUS": at(us), "ThO": at(throttle * up)}))
    pwm = np.minimum(1000 + 450 * (speed[:, ::100] / np.mean(rotors)) ** (1 / curve), 2000)  # the ESC throttle is 0.45 in the hover
    data.append(message(52, "RCOU", "Q" + "H" * (len(rotors) + servo), {"TimeUS": us[::100]} | {f"C{k + 1}": p for k, p in enumerate(pwm)} | {f"C{k + 1}": 1500 + 0 * p for k, p in enumerate(pwm[:int(servo)], len(rotors))}))
    data[0] += message(51, "PARM", "QNf", {"TimeUS": np.zeros(len(rotors)), "Name": np.array([f"SERVO{k + 1}_FUNCTION".encode() for k in range(len(rotors))]), "Value": 33.0 + np.arange(len(rotors))})
    stamp = us if clock is None else clock(us)
    keep = np.ones(n, bool) if keep is None else keep(t)
    gyr = lambda number, x: message(53 + number, "GYR", "QBQfff", {"TimeUS": us[keep], "I": np.full(keep.sum(), number), "SampleUS": stamp[keep]} | {k: y[keep] for k, y in zip(noise.GYRO, x)})
    if kind == "raw":  # one message number for the two instances, as in a real log
        both = {k: np.stack(v, 1).ravel() for k, v in {"TimeUS": (us[keep],) * 2, "I": (np.zeros(keep.sum()), np.ones(keep.sum())), "SampleUS": (stamp[keep],) * 2}.items()}
        data.append(message(53, "GYR", "QBQfff", both | {k: np.stack([a[keep], b[keep]], 1).ravel() for k, a, b in zip(noise.GYRO, gyro, after)}))
    elif kind == "post":
        data.append(gyr(0, after))
    elif kind == "batch":
        starts, scale = np.arange(int(2 * gyro_hz), n - 1024, 600), 2000.0
        head = {"TimeUS": us[starts], "N": np.arange(len(starts)), "type": np.ones(len(starts)), "instance": np.arange(len(starts)) % 2, "mul": np.full(len(starts), scale),
                "smp_cnt": np.full(len(starts), 1024), "SampleUS": us[starts], "smp_rate": np.full(len(starts), gyro_hz)}
        data.append(message(54, "ISBH", "QHBBHHQf", head))
        cut = np.stack([(after if k % 2 else gyro)[:, a:a + 1024] for k, a in enumerate(starts)])  # [batches, 3, 1024]
        rows = np.rint(cut.reshape(len(starts), 3, 32, 32) * scale)
        data.append(message(55, "ISBD", "QHHaaa", {"TimeUS": np.repeat(us[starts], 32), "N": np.repeat(np.arange(len(starts)), 32), "seqno": np.tile(np.arange(32), len(starts))}
                            | {k: rows[:, axis].reshape(-1, 32) for axis, k in enumerate("xyz")}))
    path.write_bytes(b"".join(data) + (extra or b""))
    return path


MODE = (44.0, 14.0, 0.03)


def near(found, true, rel=0.03):
    return bool(found) and all(min(abs(x / y - 1) for x in found) < rel for y in true) and all(min(abs(x / y - 1) for y in true) < rel for x in found)


@pytest.mark.parametrize("kind,params", [("raw", {}), ("raw", {"INS_RAW_LOG_OPT": 9, "INS_HNTCH_OPTS": 1}), ("post", {"INS_RAW_LOG_OPT": 4}),
                                         ("batch", {"INS_RAW_LOG_OPT": 0, "INS_LOG_BAT_MASK": 1, "INS_LOG_BAT_OPT": 4}), ("rate", {"INS_RAW_LOG_OPT": 0})])
def test_each_kind_of_gyro_data_gives_the_motors_and_the_mode(tmp_path, kind, params):
    result = noise.analyse(hover_log(tmp_path / "a.bin", mode=MODE, kind=kind, params=params))
    assert near(result["motors"], (76.0, 78.0, 81.0, 83.0))
    if kind in ("raw", "batch"):
        assert result["mode"] == pytest.approx(44.0, rel=0.05)
    else:  # the edge of a notch gave false modes in random logs
        assert result["mode"] is None and "after the filters" in result["why"] and result["unsure"]
    assert result["wrong"] == "" and result["changes"] == []
    assert bool(result["next"]) == (kind == "rate")  # RATE is a fallback: the next flight can do better
    assert result["after"] > 0 and (result["before"] > 2 * result["after"] if kind in ("raw", "batch") else result["before"] is None)


@pytest.mark.parametrize("kind", ["raw", "batch", "rate"])
@pytest.mark.parametrize("rotors", [(76.0, 78.0, 81.0, 83.0), (50.0,) * 6, (140.0, 146.0, 150.0, 155.0), (210.0, 214.0, 221.0, 226.0), (33.0, 34.0, 35.0, 36.0, 36.5, 37.0, 38.0, 39.0)])
def test_a_rigid_frame_has_no_mode(tmp_path, kind, rotors):
    """The blade-pass line of 210 Hz motors is at 420 Hz: a log at 400 Hz shows it at 20 Hz. It is not a mode."""
    hz = float(np.mean(rotors))
    params = {"INS_RAW_LOG_OPT": 9 if kind == "raw" else 0, "INS_LOG_BAT_MASK": int(kind == "batch"), "INS_LOG_BAT_OPT": 4, "INS_HNTCH_FREQ": hz, "INS_HNTCH_BW": hz / 2, "INS_GYRO_FILTER": hz / 2}
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=rotors, kind=kind, params=params))
    assert result["mode"] is None and result["why"]
    assert result["wrong"] == ""
    if not (kind == "rate" and hz > 0.42 * 400):  # above the band of the RATE messages
        assert near(result["motors"], rotors)


@pytest.mark.parametrize("curve", [0.6, 1.0])
def test_motors_with_another_speed_curve(tmp_path, curve):
    rotors = (68.0, 76.0, 85.0, 96.0)
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=rotors, curve=curve, params={"INS_HNTCH_FREQ": 82, "INS_HNTCH_BW": 62}))
    assert near(result["motors"], rotors, 0.01) and result["wrong"] == ""


@pytest.mark.parametrize("kind", ["raw", "batch", "rate"])
def test_a_vehicle_on_the_ground_gives_no_answer(tmp_path, kind):
    """The propeller wash changed the barometer by up to 1.8 m in three ground tests of a real vehicle."""
    log = hover_log(tmp_path / "a.bin", mode=MODE, kind=kind, height=1.8, params={"INS_RAW_LOG_OPT": 9 * (kind == "raw"), "INS_LOG_BAT_MASK": 1, "INS_LOG_BAT_OPT": 4})
    result = noise.analyse(log)
    assert result["mode"] is None and result["motors"] == [] and result["changes"] == [] and result["wrong"] == ""
    assert "did not leave the ground" in "\n".join(noise.text(result))
    with pytest.raises(calibrate.LogError, match="did not leave the ground"):
        calibrate.measure(analyze(parse_spec(example("quad10"))), log)


def test_two_payloads_in_one_flight_need_more_windows_of_one_hover(tmp_path):
    """The middle throttle is the one of no hover: 5 windows between the two hovers gave motors at 83 to 90 Hz (true: 76 to 83 and 88 to 96)."""
    profile = [0, 2, 2.2, 14, 22, 34, 34.2, 36], [0, 0, 1, 1, 1.35, 1.35, 0, 0], [0, 0, 10, 10, 10, 10, 0, 0]
    result = noise.analyse(hover_log(tmp_path / "a.bin", seconds=36, sticks=False, profile=profile))
    assert result["motors"] == [] and "no steady hover" in result["unsure"]


def test_the_notch_centre_on_the_ground_is_not_the_one_of_the_hover(tmp_path):
    """Two hovers with 42 s on the ground between them: the notch of mode 3 is then at its lowest frequency."""
    profile = [0, 2, 2.2, 18, 18.5, 60, 60.2, 76, 76.2, 77], [0, 0, 1, 1, 0, 0, 1, 1, 0, 0], [0, 0, 10, 10, 0, 0, 10, 10, 0, 0]
    t = np.arange(0, 77e6, 1e5)
    rows = message(60, "FCNS", "QBf", {"TimeUS": t, "I": 0 * t, "CF": np.where(np.interp(t / 1e6, *profile[:2]) > 0.5, 79.5, 40.0)})
    params = {"INS_HNTCH_MODE": 3, "INS_HNTCH_REF": 1, "INS_HNTCH_FREQ": 40, "INS_HNTCH_BW": 20, "INS_HNTCH_HMNCS": 5}
    result = noise.analyse(hover_log(tmp_path / "a.bin", seconds=77, sticks=False, profile=profile, params=params, extra=rows))
    assert near(result["motors"], (76.0, 78.0, 81.0, 83.0)) and result["wrong"] == "" and result["changes"] == []


@pytest.mark.parametrize("frame", ["FRAME_CLASS", "Q_FRAME_CLASS"])
@pytest.mark.parametrize("number", [6, 11, 13])
def test_a_helicopter_gets_no_verdict(tmp_path, frame, number):
    """Its functions 33 to 36 are the servos of the swashplate and of the tail."""
    result = noise.analyse(hover_log(tmp_path / "a.bin", params={frame: number, "INS_HNTCH_FREQ": 60, "INS_HNTCH_BW": 30}))
    assert result["motors"] == [] and result["changes"] == [] and "helicopter" in "\n".join(noise.text(result))


def test_the_verdict_is_for_the_parameters_of_the_flight(tmp_path):
    log = hover_log(tmp_path / "a.bin")
    (tmp_path / "none.bin").write_bytes(log.read_bytes().replace(b"PARM", b"PQRM"))
    result = noise.analyse(tmp_path / "none.bin")  # "the harmonic notch is off" is not known
    assert result["wrong"] == "" and result["changes"] == [] and "PARM" in result["unsure"]
    put = lambda at, **values: message(51, "PARM", "QNf", {"TimeUS": np.full(len(values), at * 1e6), "Name": np.array([k.encode() for k in values]), "Value": np.array(list(values.values()), float)})
    wrong = {"INS_HNTCH_FREQ": 60, "INS_HNTCH_BW": 30}
    for new in ({"INS_HNTCH_FREQ": 80, "INS_HNTCH_BW": 40}, {"INS_HNTCH_FREQ": 100}, {"INS_HNTCH_MODE": 3, "INS_HNTCH_REF": 1}, {"INS_HNTCH_ENABLE": 0}, {"INS_GYRO_FILTER": 60}):
        result = noise.analyse(hover_log(tmp_path / "b.bin", esc=1.0, params=wrong, extra=put(39.9, **new)))  # after the landing
        assert result["changes"] == [] and result["wrong"] == "" and f"flown with other values of {', '.join(new)}" in result["unsure"] and "fly again" in result["unsure"]
    for rows in (put(20, INS_HNTCH_FREQ=80), put(15, INS_HNTCH_FREQ=80) + put(25, INS_HNTCH_FREQ=60)):  # the second: changed, and changed back
        result = noise.analyse(hover_log(tmp_path / "d.bin", params=wrong, extra=rows))
        assert result["motors"] == [] and result["changes"] == [] and "changed in the flight" in result["unsure"]


def test_a_log_without_a_height_gives_no_mode(tmp_path):
    result = noise.analyse(hover_log(tmp_path / "a.bin", mode=MODE, height=None))
    assert result["mode"] is None and "BARO" in "\n".join(noise.text(result))


def test_ground_time_with_the_motors_on_is_not_part_of_the_hover(tmp_path):
    """SITL flight last_y6_batch: the windows on the ground were the only ones with another motor speed, and the mode was lost there."""
    flight = noise.load(hover_log(tmp_path / "a.bin", mode=MODE))
    hover = flight.middle[flight.steady]
    assert hover.min() > 2.8 and hover.max() < 38.8 and flight.speed.min() > 0.7


@pytest.mark.parametrize("kind,hz", [("raw", 30.0), ("raw", 50.0), ("raw", 65.0), ("raw", 118.0), ("batch", 118.0)])
def test_a_thin_line_that_stays_is_not_a_mode(tmp_path, kind, hz):
    """A fan or an electrical line: the damping of a frame makes a wider peak. A fan that changes its speed by 1 % looks like a mode."""
    params = {"INS_RAW_LOG_OPT": 9 * (kind == "raw"), "INS_LOG_BAT_MASK": int(kind == "batch"), "INS_LOG_BAT_OPT": 4}
    for wander in (0.0, 0.007):
        result = noise.analyse(hover_log(tmp_path / "a.bin", fixed=hz, wander=wander, kind=kind, params=params))
        assert result["mode"] is None and near(result["motors"], (76.0, 78.0, 81.0, 83.0))


def test_a_fan_near_the_line_of_a_part_is_not_a_mode(tmp_path):
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=(102.39, 112.46, 118.12, 126.69), fixed=74.294, other=0.686, size=2.2, blade=30.0, tone=0.02, curve=0.955, esc=2.0, params={"INS_HNTCH_FREQ": 114.5, "INS_HNTCH_BW": 57}))
    assert result["mode"] is None


def test_a_slow_part_in_a_log_without_a_climb_is_not_a_mode(tmp_path):
    """The stick movements change the speed of a line at 20 to 25 Hz by less than the width of a window."""
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=(46.0, 46.5, 47.5, 48.0), other=0.42, size=0.5, wander=0.01, climb=False))
    assert result["mode"] is None and "include the takeoff" in result["why"]
    result = noise.analyse(hover_log(tmp_path / "b.bin", rotors=(40.0, 41.0, 43.0, 44.0), other=0.42, size=0.5, wander=0.01, climb=False))
    assert "half the log rate" not in result["unsure"]  # one or two windows are not sufficient for this check


@pytest.mark.parametrize("hz", [40.0, 55.0, 120.0])
def test_the_edge_of_a_filter_is_not_a_mode(tmp_path, hz):
    assert noise.analyse(hover_log(tmp_path / "a.bin", edge=hz))["mode"] is None


def test_the_copies_of_the_slow_motion_in_sitl_are_not_a_mode(tmp_path):
    """SITL flight last_quad5_rigid: its gyro steps of 1/1200 s, sampled at 1 kHz, give a peak at 200 Hz."""
    log = lambda rate: hover_log(tmp_path / f"{rate}.bin", mode=(200.0, 14.0, 0.02), params={"SIM_RATE_HZ": rate})
    assert noise.analyse(log(1000))["mode"] == pytest.approx(200.0, rel=0.03) and noise.analyse(log(1200))["mode"] is None


def test_a_peak_in_one_half_of_the_hover_is_not_a_mode(tmp_path):
    result = noise.analyse(hover_log(tmp_path / "a.bin", mode=(44.0, 20.0, 0.03), mode_from=15.0))
    assert result["mode"] is None and "both halves" in result["why"]


@pytest.mark.parametrize("db", [14.0, 22.0])
def test_a_mode_at_half_the_motor_speed_is_not_the_motors(tmp_path, db):
    rotors = (80.0, 80.3, 80.6, 81.0)
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=rotors, mode=(40.3, db, 0.03)))
    assert near(result["motors"], rotors)


def test_a_single_lost_sample_gets_its_value_from_its_neighbours():
    t = np.arange(400)
    x = np.stack([np.sin(2 * np.pi * hz * t + 0.3) for hz in (0.05, 0.2, 0.3)])  # of the sample rate
    keep = np.ones(400, bool)
    keep[50::37] = False
    turn = 2 * np.cos(np.linspace(0, 0.7 * np.pi, 200)[:, None] * np.arange(1, 6))
    even = noise._fill(np.diff(t[keep]), x[:, keep], np.linalg.solve(turn.T @ turn + 0.02 * np.eye(5), turn.sum(0)))
    assert np.abs(even - x)[:, 50::37].max() < 0.1


def test_the_filters_of_a_window_have_the_notch_at_its_motor_speed(tmp_path):
    """INS_HNTCH_MODE 1 moves the notch with the throttle, and not below INS_HNTCH_FREQ."""
    flight = noise.load(hover_log(tmp_path / "a.bin"))
    f = np.array([70.0, 80.0, 90.0])
    for speed, centre in ((1.0, 80.0), (1.2, 96.0), (0.8, 80.0)):
        true = noise.notch_response(f, 1000.0, centre, centre / 2, 40, 3, 0) * noise.lowpass_response(f, 1000.0, 40)
        assert np.abs(noise.gain(flight, f, np.array([speed]))[0]) == pytest.approx(np.abs(true), rel=0.02)


def test_the_hover_windows_are_in_the_air_with_the_rotors_up(tmp_path):
    """The throttle is the one of the hover all the time: at 1 m over the ground, and with the rotors of a tiltrotor at 90 deg."""
    profile = [0, 2, 2.2, 16, 18, 59, 59.2, 60], [0, 0, 1, 1, 1, 1, 0, 0], [0, 0, 1, 1, 10, 10, 1, 0]
    t = np.arange(0, 60e6, 1e5)
    tilt = message(62, "TILT", "Qf", {"TimeUS": t, "Tilt": np.interp(t / 1e6, [40, 41, 48, 49], [0, 90, 90, 0])})
    flight = noise.load(hover_log(tmp_path / "a.bin", seconds=60, sticks=False, profile=profile, extra=tilt))
    hover = flight.middle[flight.steady]
    assert 16 < hover.min() < 18.5 and hover.max() > 57 and not ((hover > 41) & (hover < 48)).any()


@pytest.mark.parametrize("rotors", [(57.0, 58.0, 60.0, 62.0), (78.0, 78.5, 79.0, 79.5)])
@pytest.mark.parametrize("tone", [0.1, 0.4])
def test_copies_of_the_lines_from_the_age_of_the_samples(tmp_path, rotors, tone):
    """SITL flight last_y6_low25_rate: motors at 200 - 79 Hz."""
    hz = np.mean(rotors) * (0.75 if rotors[0] > 70 else 1.0)
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=rotors, kind="rate", late=True, tone=tone,
                                     params={"INS_RAW_LOG_OPT": 0, "INS_HNTCH_FREQ": hz, "INS_HNTCH_BW": hz / 2, "INS_GYRO_FILTER": hz / 2, "INS_GYRO_RATE": 0}))
    assert near(result["motors"], rotors)
    assert not any(abs(x / (200 - y) - 1) < 0.01 for x, *_ in result["lines"] for y in rotors)


def test_wide_noise_has_no_copies_that_hide_a_motor_line(tmp_path):
    """SITL flight final_quad5_rate: the notch puts the lines of the fast motors below the copy of the noise near 60 Hz, as if this noise were a line."""
    rotors = (134.0, 136.0, 142.5, 143.0)
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=rotors, mode=(63.0, 16.0, 0.05), kind="rate", white=0.02, tone=0.4,
                                     params={"INS_RAW_LOG_OPT": 0, "INS_HNTCH_FREQ": 143, "INS_HNTCH_BW": 71, "INS_GYRO_FILTER": 72, "INS_GYRO_RATE": 0}))
    assert near(result["motors"], rotors, 0.015)


@pytest.mark.parametrize("ratio", [0.5, 0.7, 0.9, 1.5, 2.0])
@pytest.mark.parametrize("kind", ["raw", "rate"])
def test_lines_that_are_not_at_the_logged_rpm_give_no_correction(tmp_path, kind, ratio):
    """The pole number is wrong, or the lines are those of a loose part: the log does not show which."""
    params = {"INS_RAW_LOG_OPT": 9 * (kind == "raw"), "INS_HNTCH_ENABLE": 0, "SERVO_BLH_MASK": 15, "SERVO_BLH_POLES": 12}
    result = noise.analyse(hover_log(tmp_path / "a.bin", kind=kind, esc=ratio, blade=0.0, params=params))
    assert near(result["motors"], (76.0, 78.0, 81.0, 83.0), 0.015) and result["changes"] == [] and result["wrong"] == ""
    assert "number of motor poles" in result["unsure"] and f"{1 / ratio:.2f} times the RPM" in result["unsure"]


def test_a_log_that_ends_below_the_logged_rpm_shows_the_lines_at_half_of_it(tmp_path):
    """The real QuadPlane flight: the RPM is 149 to 173 Hz and RATE ends at 150 Hz. The last value of the spectrum was a line at the RPM."""
    params = {"INS_RAW_LOG_OPT": 0, "INS_HNTCH_ENABLE": 0}
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=(105.0, 107.0, 110.0, 112.0), kind="rate", esc=2.0, blade=0.0, white=0.0005, params=params))
    assert near(result["motors"], (105.0, 107.0, 110.0, 112.0)) and "0.49 times the RPM" in result["unsure"] and result["changes"] == []
    flight = noise.load(tmp_path / "a.bin")
    hover, height = noise._comb(flight, flight.before.mean(1))
    height[:, -1] = 10.0
    assert near([p["hz"] for p in noise._rotors(flight, (hover, height))], (105.0, 107.0, 110.0, 112.0))


BATCH = {"INS_RAW_LOG_OPT": 0, "INS_LOG_BAT_MASK": 1, "INS_LOG_BAT_OPT": 4}
OFF = {"INS_HNTCH_ENABLE": 0}


BURIED = dict(tone=0.0005, blade=600.0)  # the lines at the motor speed are under the noise


@pytest.mark.parametrize("kind", ["raw", "batch"])
@pytest.mark.parametrize("log", [
    dict(params=OFF), dict(blade=0.0, params=OFF), dict(blade=0.0, params={"INS_HNTCH_FREQ": 60, "INS_HNTCH_BW": 30}), dict(blade=0.0, params={"INS_GYRO_FILTER": 90}),
    dict(other=0.6, size=1.5), dict(other=0.5, size=3.0, params=OFF), dict(blade=35.0, tone=0.02, params={"INS_HNTCH_HMNCS": 1}), BURIED, BURIED | dict(params=OFF), BURIED | dict(params={"INS_HNTCH_HMNCS": 5})])
def test_without_esc_telemetry_there_is_no_correction(tmp_path, kind, log):
    """A part that turns with each motor follows the motor outputs as a motor does, and so does a blade-pass line: with the lines of the motors
    under the noise, the correction of a right gyro filter was two times its value."""
    params = log.get("params", {}) | (BATCH if kind == "batch" else {})
    result = noise.analyse(hover_log(tmp_path / "a.bin", **log | dict(kind=kind, wander=0.005, params=params)))
    assert result["changes"] == [] and result["wrong"] == "" and "no good ESC telemetry" in result["unsure"]
    says = "\n".join(noise.text(result))
    assert "motor lines: cannot tell" in says and "change:" not in says and "filter verdict" not in says and "INS_" not in says
    for hz, _, taken in result["lines"]:  # the measured lines, with what the filters take
        assert f"{hz:.1f} Hz (the filters take {taken} dB)" in says
    assert any(min(abs(hz / 76 - 1), abs(hz / 152 - 1)) < 0.1 for hz, *_ in result["lines"])


@pytest.mark.parametrize("log", [dict(other=0.6, size=1.5), dict(other=0.7, size=3.0), dict(blade=35.0, tone=0.02), dict(blade=0.7)])
def test_the_rpm_of_the_esc_telemetry_shows_which_lines_are_the_motors(tmp_path, log):
    """The pole number went from 14 to 20 with right telemetry and a loose part."""
    poles = {"SERVO_BLH_MASK": 15, "SERVO_BLH_POLES": 14}
    result = noise.analyse(hover_log(tmp_path / "a.bin", esc=1.0, wander=0.005, params=poles, **log))
    assert near(result["motors"], (76.0, 78.0, 81.0, 83.0)) and result["unsure"] == result["wrong"] == "" and result["changes"] == []
    result = noise.analyse(hover_log(tmp_path / "b.bin", esc=1.0, wander=0.005, params=poles | OFF, **log))
    new = {name: x for name, _, x in result["changes"]}
    assert new["INS_HNTCH_MODE"] == 3 and new["INS_HNTCH_FREQ"] == pytest.approx(0.5 * 79.5, rel=0.02) and "SERVO_BLH_POLES" not in new


@pytest.mark.parametrize("log", [dict(esc=2.0), dict(esc=1.0, other=0.5), dict(esc=1.0, other=1 / 3, blade=0.0), dict(esc=1.0, other=0.25, blade=0.0, rotors=(116.0, 118.0, 121.0, 123.0)),
                                 dict(esc=1.0, blade=0.0, mode=(26.5, 20.0, 0.03)), dict(esc=2.0, tone=0.004, blade=40.0)])
def test_lines_at_a_part_of_the_rpm_can_be_the_motors(tmp_path, log):
    """The RPM is at the blade-pass lines when the pole number is half of the true one, or a third with 3 blades: the log looks as the one with
    a loose part."""
    result = noise.analyse(hover_log(tmp_path / "a.bin", params=OFF, **log))
    assert result["changes"] == [] and result["wrong"] == "" and "number of motor poles" in result["unsure"] and "loose part" in result["unsure"]


@pytest.mark.parametrize("ratio", [1 / 2, 1 / 3, 1 / 4])
def test_a_line_under_the_noise_at_a_part_of_the_rpm(tmp_path, ratio):
    """No spectrum has a peak there: only the mean over the motors, each scaled with its own speed, shows the line."""
    flight = noise.load(hover_log(tmp_path / "a.bin", rotors=(116.0, 118.0, 121.0, 123.0), esc=1.0, other=ratio, size=0.005, blade=0.0, params=OFF))
    found = noise.lines(flight)
    assert len(found["low"]) == 1 and found["low"][0] == pytest.approx(119.5 * ratio, rel=0.01) and "number of motor poles" in noise._unsure(flight, found)


def test_a_weak_mode_at_a_part_of_the_rpm_can_be_the_motors(tmp_path, monkeypatch):
    """The check of the lines under the noise is off here: the limit for a mode is lower than the one for a line."""
    monkeypatch.setattr(noise, "WEAK_DB", 99.0)
    assert "number of motor poles" in noise.analyse(hover_log(tmp_path / "a.bin", esc=1.0, blade=0.0, mode=(26.5, 2.5, 0.03), params=OFF))["unsure"]


def test_the_slope_of_a_mode_near_half_the_rpm_is_no_line(tmp_path):
    result = noise.analyse(hover_log(tmp_path / "a.bin", esc=1.0, mode=(45.0, 22.0, 0.03), params=OFF))
    assert result["unsure"] == "" and result["mode"] == pytest.approx(45.0, rel=0.03) and result["changes"]


@pytest.mark.parametrize("ratio", [2.48, 1.4])
def test_a_line_above_the_motors_that_is_no_harmonic_can_be_the_motors(tmp_path, ratio):
    """The RPM was 14/36 of the true one, and a part turned at 0.4 of the motor speed: the correction was a notch at 16 Hz."""
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=(30.0, 31.0, 32.0, 33.0), esc=1.0, other=ratio, blade=0.0, params=OFF))
    assert result["changes"] == [] and result["wrong"] == "" and "number of motor poles" in result["unsure"] and "loose part" in result["unsure"]


@pytest.mark.parametrize("ratio", [1 / 2, 1 / 3, 1 / 4])
def test_a_peak_at_a_part_of_the_motor_speed_is_not_a_mode(tmp_path, ratio):
    """The lines can be blade-pass lines, and the peak the weak line of the motors."""
    rotors = (118.0, 120.0, 121.0, 123.0)
    assert noise.analyse(hover_log(tmp_path / "a.bin", rotors=rotors, mode=(120.5 * ratio, 16.0, 0.02)))["mode"] is None
    assert noise.analyse(hover_log(tmp_path / "b.bin", rotors=rotors, mode=(120.5 * ratio * 1.12, 16.0, 0.02)))["mode"] == pytest.approx(120.5 * ratio * 1.12, rel=0.03)


def test_a_peak_at_the_logged_rpm_is_not_a_mode(tmp_path):
    """It can be a line of the motors, and the higher lines those of a part."""
    rotors, params = (66.0, 72.0, 88.0, 95.0), {"INS_HNTCH_BW": 60}
    for esc, mode in ((None, 42.0), (42.0 / 72.0, None)):
        result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=rotors, mode=(42.0, 16.0, 0.03), esc=esc, params=params))
        assert near(result["motors"], rotors) and result["mode"] == (mode and pytest.approx(mode, rel=0.03)) and result["changes"] == []


@pytest.mark.parametrize("size", [1.0, 2.0])
@pytest.mark.parametrize("missing", ["RCOU", "MOT_PWM"])
def test_without_the_output_of_each_motor_there_is_no_correction(tmp_path, missing, size):
    params = {"MOT_PWM_MIN": 0, "MOT_PWM_MAX": 0} if missing == "MOT_PWM" else {}
    log = hover_log(tmp_path / "a.bin", other=0.5, size=size, params=params)
    log.write_bytes(log.read_bytes().replace(b"RCOU", b"RCOX") if missing == "RCOU" else log.read_bytes())
    result = noise.analyse(log)
    assert result["changes"] == [] and result["wrong"] == "" and result["mode"] is None and "ESC telemetry" in result["unsure"] and len(result["lines"]) > 1


def _climb(throttle):
    return [0, 2, 2.2, 14, 14.5, 24.5, 25, 39.5, 39.6], [0, 0, 1, 1, throttle, throttle, 1, 1, 0], [0, 0, 8, 10, 10, 12, 12, 10, 0]


@pytest.mark.parametrize("throttle", [1.08, 1.12, 1.2])
@pytest.mark.parametrize("other", [0.4, 0.6, 1.5])
def test_a_weak_part_in_a_gentle_climb_is_not_a_mode(tmp_path, throttle, other):
    """The line moves less than the width of a window, or the line of another motor comes to its place."""
    result = noise.analyse(hover_log(tmp_path / "a.bin", other=other, size=0.2, wander=0.005, sticks=False, profile=_climb(throttle)))
    assert result["mode"] is None and result["changes"] == []


@pytest.mark.parametrize("throttle", [1.12, 1.2])
def test_a_mode_in_a_gentle_climb_is_found(tmp_path, throttle):
    assert noise.analyse(hover_log(tmp_path / "a.bin", mode=MODE, sticks=False, profile=_climb(throttle)))["mode"] == pytest.approx(44.0, rel=0.05)


def test_the_lowest_mode_wins(tmp_path):
    """The second mode is 8 dB higher."""
    assert noise.analyse(hover_log(tmp_path / "a.bin", mode=[(34.0, 14.0, 0.03), (58.0, 22.0, 0.03)]))["mode"] == pytest.approx(34.0, rel=0.05)


def test_a_wide_group_of_motors_with_strong_blade_pass_lines(tmp_path):
    """The middle of the group is a gap: only the lines themselves show that they follow the motors."""
    rotors = (60.0, 63.0, 88.0, 91.0)
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=rotors, blade=6.0, tone=0.05))
    assert near(result["motors"], rotors, 0.015)


@pytest.mark.parametrize("instance", [0, 1])
def test_a_gyro_axis_with_invalid_samples_gives_no_invalid_values(tmp_path, instance):
    """The gyro before the filters is instance 0, and after them 1."""
    log = hover_log(tmp_path / "a.bin")
    data, name = bytearray(log.read_bytes()), message(53, "GYR", "QBQfff", {k: np.zeros(1) for k in ("TimeUS", "I", "SampleUS", *noise.GYRO)})[89:]
    first = data.index(b"\xa3\x95\x35")
    for row in range(20000 + instance, 20020, 2):
        at = first + row * len(name) + 24  # GyrY
        data[at:at + 4] = struct.pack("<f", math.nan)
    (tmp_path / "b.bin").write_bytes(data)
    result = noise.analyse(tmp_path / "b.bin")
    json.dumps(result, allow_nan=False)
    assert near(result["motors"], (76.0, 78.0, 81.0, 83.0))


def test_the_notches_of_each_motor_are_in_the_gain_of_the_filters(tmp_path):
    """INS_HNTCH_OPTS bit 1: a notch for each motor, with the centres in FCN. The rows of the second notch have the number 1."""
    t = np.arange(0, 40e6, 1e5)
    rows = message(60, "FCN", "QBfff", {"TimeUS": np.repeat(t, 2), "I": np.tile([0, 1], len(t)), "CF1": np.tile([60.0, 200.0], len(t)), "CF2": np.tile([80.0, 210.0], len(t)), "CF3": np.tile([100.0, 0.0], len(t))})
    both = {"INS_HNTC2_ENABLE": 1, "INS_HNTC2_MODE": 3, "INS_HNTC2_FREQ": 100, "INS_HNTC2_BW": 20, "INS_HNTC2_REF": 1, "INS_HNTC2_HMNCS": 1}
    for options in (2, 0):
        flight = noise.load(hover_log(tmp_path / "a.bin", extra=rows, params=both | {"INS_HNTCH_MODE": 3, "INS_HNTCH_REF": 1, "INS_HNTCH_FREQ": 40, "INS_HNTCH_BW": 8, "INS_HNTCH_HMNCS": 1, "INS_HNTCH_OPTS": options}))
        assert [k["centres"] for k in flight.notches] == [[60.0, 80.0, 100.0], [200.0, 210.0]]
        low = np.abs(noise.gain(flight, np.array([60.0, 80.0, 100.0, 200.0]), lowpass=0.0)) < 0.1
        assert low.tolist() == [True, options == 2, options == 2, True]


def _broken(kind):
    def change(rpm):
        if kind == "zero" or kind == "nan":
            for start in (1000, 2000):  # 1 s, two times
                rpm[1, start:start + 100] = 0.0 if kind == "zero" else np.nan
        elif kind == "some nan":
            rpm[1, np.random.default_rng(2).random(rpm.shape[1]) < 0.05] = np.nan
        elif kind == "frozen":
            rpm[1, 1000:1300] = rpm[1, 1000]
        elif kind == "long":  # 20 s
            rpm[1, 1000:3000] = rpm[1, 1000]
        elif kind == "ground":  # stopped motors before the takeoff are right
            rpm[:, :200] = 0.0
        elif kind == "slow":  # 10 values each second
            rpm = np.repeat(rpm[:, ::10], 10, 1)[:, :rpm.shape[1]]
        return rpm
    return change


SLOW = dict(esc=1.0, rpm_of=_broken("slow"))  # sufficient to know the motors, not for a notch that follows them


@pytest.mark.parametrize("kind,mode", [("zero", 1), ("nan", 1), ("some nan", 1), ("frozen", 1), ("ground", 3), ("slow", 1), ("spikes", 1)])
def test_bad_esc_telemetry_gives_no_notch_that_follows_it(tmp_path, kind, mode):
    params = {"INS_HNTCH_ENABLE": 0, "INS_HNTCH_MODE": 0, "SERVO_BLH_MASK": 15, "SERVO_BLH_POLES": 14}
    result = noise.analyse(hover_log(tmp_path / "a.bin", esc=1.0, blade=0.0, rpm_of=_broken(kind), spikes=60 * (kind == "spikes"), params=params))
    assert near(result["motors"], (76.0, 78.0, 81.0, 83.0)) and result["unsure"] == ""
    assert {name: x for name, _, x in result["changes"]}["INS_HNTCH_MODE"] == mode


def test_weak_lines_give_no_correction(tmp_path):
    """Lines of 15 dB can be blade-pass lines, with the lines of the motors 20 dB lower."""
    result = noise.analyse(hover_log(tmp_path / "a.bin", esc=1.0, tone=0.01, blade=0.0, params=OFF))
    assert near(result["motors"], (76.0, 78.0, 81.0, 83.0)) and result["changes"] == [] and "less than 20 dB" in result["unsure"]


def test_frozen_esc_telemetry_gives_no_correction(tmp_path):
    result = noise.analyse(hover_log(tmp_path / "a.bin", esc=1.0, blade=0.0, rpm_of=_broken("long"), params=OFF))
    assert result["changes"] == [] and result["wrong"] == "" and "no good ESC telemetry" in result["unsure"]


@pytest.mark.parametrize("esc", [None, 1.0])
def test_a_notch_with_the_reference_0_stays_at_its_frequency(tmp_path, esc):
    """AP_Vehicle::update_dynamic_notch: in all modes. The notch for 40 Hz was the correction, with the reference 0 as before. Without a good
    telemetry the correction is a notch that follows the throttle."""
    esc = dict(esc=1.0) if esc else SLOW
    params = {"INS_HNTCH_MODE": 3, "INS_HNTCH_REF": 0, "INS_HNTCH_FREQ": 120, "INS_HNTCH_BW": 60}
    result = noise.analyse(hover_log(tmp_path / "a.bin", **esc, blade=0.0, params=params))
    new = {name: x for name, _, x in result["changes"]}
    assert "notch is at 120 Hz" in result["wrong"]
    assert new["INS_HNTCH_FREQ"] == pytest.approx(79.5 * (0.5 if esc != SLOW else 1), rel=0.02) and new["INS_HNTCH_REF"] == (1 if esc != SLOW else pytest.approx(0.3, abs=0.02))
    assert new.get("INS_HNTCH_MODE") == (None if esc != SLOW else 1)
    assert noise.analyse(hover_log(tmp_path / "b.bin", **esc, blade=0.0, params=params | {"INS_HNTCH_FREQ": 80, "INS_HNTCH_BW": 40}))["wrong"] == ""


def test_a_notch_that_is_wider_than_its_frequency(tmp_path):
    """HarmonicNotchFilter::init takes 0.52 INS_HNTCH_BW at least as the frequency for the quality factor. INS_HNTCH_FREQ 20 with the default
    INS_HNTCH_BW of 40 stopped `analyze` with an error."""
    notch = {"centres": [80.0], "freq": 20.0, "bw": 40.0, "att": 40.0, "harmonics": 1, "options": 0}
    f = np.array([40.0, 60.0, 80.0, 120.0])
    octaves = 2 * math.log2(20.8 / 0.8)
    q = math.sqrt(2**octaves) / (2**octaves - 1)
    s = 1j * np.tan(np.pi * f / 4000) / np.tan(np.pi * 80 / 4000)
    assert noise._notch_gain([notch], f, 4000.0) == pytest.approx((s**2 + 0.01 * s / q + 1) / (s**2 + s / q + 1), rel=1e-6)
    t = np.arange(0, 40e6, 1e5)
    rows = message(60, "FCNS", "QBf", {"TimeUS": t, "I": 0 * t, "CF": 0 * t + 79.5})
    for params in ({"INS_HNTCH_MODE": 3, "INS_HNTCH_FREQ": 20, "INS_HNTCH_REF": 1}, {"INS_HNTC2_ENABLE": 1, "INS_HNTC2_FREQ": 15, "INS_HNTC2_BW": 40, "INS_HNTC2_MODE": 0}, {"INS_HNTC2_ENABLE": 1, "INS_HNTC2_FREQ": 0, "INS_HNTC2_BW": 0}):
        assert near(noise.analyse(hover_log(tmp_path / "a.bin", params=params, extra=rows))["motors"], (76.0, 78.0, 81.0, 83.0))


def test_a_moved_notch_keeps_its_quality_factor():
    """HarmonicNotchFilter::init: the quality factor comes from INS_HNTCH_FREQ and INS_HNTCH_BW, and the notch keeps it at each centre."""
    notch = {"centres": [120.0], "freq": 80.0, "bw": 40.0, "att": 40.0, "harmonics": 1, "options": 0}
    f = np.array([96.0, 105.0, 135.0])
    assert noise._notch_gain([notch], f, 4000.0) == pytest.approx(noise.notch_response(f, 4000.0, 120.0, 60.0, 40.0, 1, 0))


def test_the_tail_servo_of_a_tricopter_is_not_a_motor(tmp_path):
    """Two rotors are near each other. Without the motor outputs their lines are one line, and the space between the blade-pass lines of
    85.3, 86.5 and 92.2 Hz looks like a mode at 177 Hz (SITL flight weak_none_tricopter)."""
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=(92.2, 85.3, 86.5), servo=True, tone=0.4, params={"INS_HNTCH_FREQ": 88, "INS_HNTCH_BW": 44, "INS_GYRO_FILTER": 44}))
    assert len(result["motors"]) == 3 and near(result["motors"], (85.3, 86.5, 92.2), 0.02)
    assert result["mode"] is None


@pytest.mark.parametrize("kind", ["raw", "rate"])
def test_a_part_that_turns_with_the_motors_is_not_a_mode(tmp_path, kind):
    """Its line at 0.6 of the motor speed is as wide as a mode and is no harmonic. Only its change with the motor speed shows what it is."""
    result = noise.analyse(hover_log(tmp_path / "a.bin", other=0.6, kind=kind, params={"INS_RAW_LOG_OPT": 9 if kind == "raw" else 0}))
    assert result["mode"] is None and result["wrong"] == ""
    if kind == "raw":
        assert near(result["motors"], (76.0, 78.0, 81.0, 83.0))
    else:  # the notch took the motor lines, and the other line is the largest
        assert result["changes"] == [] and "hide" in result["unsure"]


def test_motors_above_half_the_log_rate_give_no_answer(tmp_path):
    """Motor lines at 210 to 226 Hz are at 174 to 190 Hz in a log of 400 Hz: they go down when the motors go up."""
    params = {"INS_RAW_LOG_OPT": 0, "INS_HNTCH_FREQ": 218, "INS_HNTCH_BW": 109, "INS_GYRO_FILTER": 109}
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=(210.0, 214.0, 221.0, 226.0), kind="rate", params=params))
    assert result["motors"] == [] and result["changes"] == [] and "half the log rate" in result["unsure"]
    assert result["next"] == [["INS_RAW_LOG_OPT", 0.0, 9]]


@pytest.mark.parametrize("esc", [None, 1.0])
def test_motors_above_half_the_raw_rate_give_no_answer(tmp_path, esc):
    """Motors at 560 Hz: their blade-pass lines are at 120 Hz in a log of 1 kHz. The answer was 104 Hz, and 76 motor poles."""
    params = {"INS_HNTCH_ENABLE": 0, "INS_GYRO_FILTER": 250, "SERVO_BLH_MASK": 15, "SERVO_BLH_POLES": 14}
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=(552.0, 556.0, 563.0, 569.0), esc=esc, params=params))
    assert result["motors"] == [] and result["changes"] == [] and "half the log rate" in result["unsure"]


def test_short_gyro_batches_give_no_answer(tmp_path):
    """1024 samples at 8 kHz: a step is 7.8 Hz."""
    params = {"INS_RAW_LOG_OPT": 0, "INS_LOG_BAT_MASK": 1, "INS_LOG_BAT_OPT": 4, "INS_HNTCH_FREQ": 100, "INS_HNTCH_BW": 50}
    result = noise.analyse(hover_log(tmp_path / "a.bin", kind="batch", gyro_hz=8000.0, seconds=24, params=params))
    assert result["motors"] == [] and result["changes"] == [] and "batch is too short" in result["unsure"]


FAST = {"INS_RAW_LOG_OPT": 0, "INS_HNTCH_FREQ": 147, "INS_HNTCH_BW": 73, "INS_GYRO_FILTER": 72}


def test_a_weak_line_in_rate_does_not_move_the_notch(tmp_path):
    """The notch takes the lines of motors at 140 to 155 Hz out of RATE, and a part at 0.31 of their speed then has the largest lines."""
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=(140.0, 146.0, 150.0, 155.0), other=0.31, tone=0.1, kind="rate", params=FAST))
    assert result["changes"] == [] and result["wrong"] == "" and "hide" in result["unsure"]


def test_rate_without_motor_outputs_gives_no_verdict(tmp_path):
    """SITL flight deadcat7_3 (motors at 125 and 174 Hz): one line at the notch is not "the notch agrees"."""
    log = hover_log(tmp_path / "a.bin", kind="rate", tone=0.4, params={"INS_RAW_LOG_OPT": 0, "INS_HNTCH_ENABLE": 0})
    assert near(noise.analyse(log)["motors"], (76.0, 78.0, 81.0, 83.0))
    (tmp_path / "b.bin").write_bytes(log.read_bytes().replace(b"RCOU", b"RCOX"))
    result = noise.analyse(tmp_path / "b.bin")
    assert result["motors"] == [] and result["mode"] is None and result["changes"] == [] and "hide" in result["unsure"]


def test_lines_that_the_filters_hide_in_rate_give_no_verdict(tmp_path):
    """SITL flight m-x8_coax: the motors at 47 Hz are in the notch, and lines at 118 Hz come from noise over the gain of the filters (-36 dB)."""
    params = {"INS_RAW_LOG_OPT": 0, "INS_HNTCH_FREQ": 40, "INS_HNTCH_BW": 20, "INS_GYRO_FILTER": 20}
    result = noise.analyse(hover_log(tmp_path / "a.bin", rotors=(116.0, 117.0, 119.0, 120.0), kind="rate", tone=0.4, params=params))
    assert result["changes"] == [] and "hide" in result["unsure"]


def test_a_folded_blade_pass_line_is_not_a_mode(tmp_path, monkeypatch):
    """The blade-pass lines at 296 to 299 Hz are at 101 to 104 Hz in the RATE messages of 400 Hz. The check of the motor speed is off
    here: the place of the line alone must show what it is."""
    monkeypatch.setattr(noise, "_stays", lambda flight, p: p["loss"] is not None)
    params = {"INS_RAW_LOG_OPT": 0, "INS_HNTCH_FREQ": 149, "INS_HNTCH_BW": 60, "INS_HNTCH_HMNCS": 1, "INS_GYRO_FILTER": 110}
    flight = noise.load(hover_log(tmp_path / "a.bin", rotors=(148.0, 148.5, 149.0, 149.5), kind="rate", params=params))
    assert flight.source == noise.RATE_ONLY
    found = noise.lines(flight)
    level = noise.db(np.median(flight.before[flight.steady], 0).mean(0))
    assert any(98 < p["hz"] < 107 for p in noise._peaks(flight.f, level, noise._floor(flight.f, level), noise.MIN_DB))
    assert near([m["hz"] for m in found["motors"]], (148.0, 148.5, 149.0, 149.5))
    assert found["mode"] is None


def test_a_mode_at_the_motor_frequency_is_not_reported_as_another_frequency(tmp_path):
    result = noise.analyse(hover_log(tmp_path / "a.bin", mode=(80.0, 14.0, 0.03)))
    assert result["mode"] is None or result["mode"] == pytest.approx(80.0, rel=0.05)
    assert near(result["motors"], (76.0, 78.0, 81.0, 83.0))


def test_without_a_change_of_the_motor_speed_the_mode_is_unknown(tmp_path):
    """The motor outputs are not in agreement with a peak at 44 Hz, but nothing shows that it is the frame: a fan, a gimbal, a loose part."""
    result = noise.analyse(hover_log(tmp_path / "a.bin", mode=MODE, climb=False, sticks=False))
    assert result["mode"] is None and "move the sticks" in result["why"]
    assert near(result["motors"], (76.0, 78.0, 81.0, 83.0))
    result = noise.analyse(hover_log(tmp_path / "a.bin", blade=0.0, esc=1.0, climb=False, sticks=False, params=OFF))  # nothing shows that the lines follow the motors
    assert result["changes"] == [] and result["wrong"] == "" and "move the sticks" in result["unsure"]


def test_a_low_mode_on_the_slope_of_the_control_loop(tmp_path):
    """SITL flight tune_y6_soft: a mode at 15.5 Hz gave 14.7 Hz with the windows of 1 s. The first one is narrow: it is not a thin line."""
    assert noise.analyse(hover_log(tmp_path / "thin.bin", mode=(12.7, 22.0, 0.015), loop=8.0))["mode"] == pytest.approx(12.7, rel=0.02)
    for hz, db in ((13.0, 22.0), (15.5, 16.0), (18.4, 16.0)):
        assert noise.analyse(hover_log(tmp_path / f"{hz}.bin", mode=(hz, db, 0.03), loop=12.0))["mode"] == pytest.approx(hz, rel=0.01)


def test_a_low_mode_has_the_right_frequency(tmp_path):
    """The control loop makes a slope under the mode. The batches of 1 s do not show the width of a line, so they give no mode below 20 Hz."""
    for hz in (13.0, 15.5):
        assert noise.analyse(hover_log(tmp_path / f"{hz}.bin", mode=(hz, 16.0, 0.03)))["mode"] == pytest.approx(hz, rel=0.03)
    params = {"INS_RAW_LOG_OPT": 0, "INS_LOG_BAT_MASK": 1, "INS_LOG_BAT_OPT": 4}
    assert noise.analyse(hover_log(tmp_path / "batch.bin", mode=(15.5, 20.0, 0.03), kind="batch", params=params))["mode"] is None


@pytest.mark.parametrize("db", [-10.0, 0.0])
def test_a_mode_below_the_noise_is_not_found(tmp_path, db):
    assert noise.analyse(hover_log(tmp_path / "a.bin", mode=(44.0, db, 0.03)))["mode"] is None


def test_lost_samples_and_bursts_of_time_stamps(tmp_path):
    gaps = lambda t: ~((t % 7 > 6.4) | (np.random.default_rng(3).random(len(t)) < 0.02))  # 0.6 s without data each 7 s, and 2% single samples
    result = noise.analyse(hover_log(tmp_path / "gaps.bin", mode=MODE, keep=gaps))
    assert near(result["motors"], (76.0, 78.0, 81.0, 83.0)) and result["mode"] == pytest.approx(44.0, rel=0.05)
    burst = lambda us: us // 2000 * 2000 + 2000 + (us % 2000) / 40  # a FIFO: 2 samples with almost the same time, each 2 ms
    result = noise.analyse(hover_log(tmp_path / "burst.bin", mode=MODE, clock=burst))
    assert near(result["motors"], (76.0, 78.0, 81.0, 83.0)) and result["mode"] == pytest.approx(44.0, rel=0.05)


@pytest.mark.parametrize("params,words", [
    ({"INS_HNTCH_ENABLE": 0, "INS_HNTCH_FREQ": 81}, "notch is off"), ({"INS_HNTCH_FREQ": 60, "INS_HNTCH_BW": 30}, "notch is at 60 Hz"), ({"INS_HNTCH_FREQ": 100, "INS_HNTCH_BW": 50}, "notch is at 100 Hz"),
    ({"INS_HNTCH_FREQ": 60, "INS_HNTCH_BW": 30, "INS_HNTCH_MODE": 0, "INS_HNTCH_REF": 0}, "notch is at 60 Hz")])
def test_a_wrong_notch_gets_its_correction(tmp_path, params, words):
    result = noise.analyse(hover_log(tmp_path / "a.bin", params=params, blade=0.0, **SLOW))
    new = {name: (old, value) for name, old, value in result["changes"]}
    assert words in result["wrong"]
    assert new["INS_HNTCH_FREQ"][1] == pytest.approx(79.5, rel=0.03)
    assert new["INS_HNTCH_FREQ"][0] == (PARAMS | params)["INS_HNTCH_FREQ"]
    if "INS_HNTCH_ENABLE" in params:
        assert new["INS_HNTCH_ENABLE"] == (0.0, 1.0) and "INS_HNTCH_REF" not in new  # the log has the right 0.3 already
    # the corrected parameters pass the check
    fixed = noise.analyse(hover_log(tmp_path / "b.bin", blade=0.0, **SLOW, params=params | {name: value for name, (_, value) in new.items()}))
    assert fixed["wrong"] == "" and fixed["changes"] == []


@pytest.mark.parametrize("harmonics,new", [(0, 1), (2, 3), (4, 5), (3, 3)])
def test_a_notch_that_comes_on_has_the_first_harmonic(tmp_path, harmonics, new):
    result = noise.analyse(hover_log(tmp_path / "a.bin", esc=1.0, params=OFF | {"INS_HNTCH_HMNCS": harmonics}))
    assert ["INS_HNTCH_ENABLE", 0.0, 1.0] in result["changes"] and [x for x in result["changes"] if x[0] == "INS_HNTCH_HMNCS"] == ([["INS_HNTCH_HMNCS", harmonics, new]] if harmonics != new else [])


@pytest.mark.parametrize("params,words", [({}, "the pole number of the ESC is the number of magnets"), ({"SERVO_BLH_POLES": 14, "SERVO_BLH_MASK": 15}, "a motor has 14 magnets (SERVO_BLH_POLES)"),
                                          ({"SERVO_BLH_POLES": 14, "SERVO_FTW_POLES": 28, "SERVO_FTW_MASK": 15}, "a motor has 28 magnets (SERVO_FTW_POLES)")])
def test_a_correction_has_its_condition(tmp_path, params, words):
    """A wrong pole number with the lines of the motors under the noise looks like a right log: the user must know the RPM or the magnets."""
    result = noise.analyse(hover_log(tmp_path / "a.bin", esc=1.0, params=OFF | params))
    says = noise.text(result)
    line = next(x for x in says if x.startswith("check first: "))  # before the change: the user reads it first
    assert says.index(line) == next(i for i, x in enumerate(says) if x.startswith("change: ")) - 1 and words in line
    assert float(line.split(" RPM")[0].split()[-1]) == pytest.approx(60 * 79.5, rel=0.01)


def test_the_lowest_frequency_of_a_throttle_notch(tmp_path):
    """AP_Vehicle::update_throttle_notch: INS_HNTCH_FM_RAT times INS_HNTCH_FREQ at least. The default is 1: this notch does not go down in the hover."""
    for ratio, centre in ((0.5, 80.0), (0.9, 90.0), (1.0, 100.0)):
        params = {"INS_HNTCH_FREQ": 100, "INS_HNTCH_BW": 50, "INS_HNTCH_REF": 0.3 / 0.64, "INS_HNTCH_FM_RAT": ratio}
        assert noise.load(hover_log(tmp_path / "a.bin", params=params)).notches[0]["centres"] == [pytest.approx(centre, rel=0.01)]


def test_a_notch_with_a_wrong_depth_or_harmonic_gets_this_correction(tmp_path):
    for params, change in (({"INS_HNTCH_ATT": 5}, ["INS_HNTCH_ATT", 5.0, 40.0]), ({"INS_HNTCH_HMNCS": 2}, ["INS_HNTCH_HMNCS", 2.0, 3.0])):
        result = noise.analyse(hover_log(tmp_path / f"{change[0]}.bin", esc=1.0, params=params))
        assert "the notch is at 80 Hz and takes only" in result["wrong"] and result["changes"] == [change]
    result = noise.analyse(hover_log(tmp_path / "both.bin", esc=1.0, params={"INS_HNTCH_ATT": 5, "INS_HNTCH_FREQ": 60, "INS_HNTCH_BW": 30}))
    assert {name: x for name, _, x in result["changes"]} == {"INS_HNTCH_FREQ": pytest.approx(79.5, rel=0.01), "INS_HNTCH_BW": pytest.approx(44.9, rel=0.02), "INS_HNTCH_ATT": 40}


@pytest.mark.parametrize("esc,params", [(None, {"INS_HNTCH_ENABLE": 0, "INS_GYRO_FILTER": 100}), (1.0, {"INS_HNTCH_ENABLE": 0, "INS_GYRO_FILTER": 100}),
                                        (None, {"INS_HNTCH_FREQ": 120, "INS_HNTCH_BW": 60}), (None, {"INS_HNTCH_ATT": 5})])
def test_a_change_of_the_filters_gives_their_new_phase_and_asks_for_a_new_tune(tmp_path, monkeypatch, esc, params):
    """More phase of the filters takes margin from the gains in the vehicle."""
    monkeypatch.setattr(noise, "crossover", lambda *_: (20.0, "roll"))
    params = params | {"INS_HNTCH_REF": 0.25}
    result = noise.analyse(hover_log(tmp_path / "a.bin", **dict(esc=1.0) if esc else SLOW, blade=0.0, params=params))
    new = PARAMS | params | {name: x for name, _, x in result["changes"]}
    one = lambda p, centre, bandwidth: -math.degrees(np.angle(noise.lowpass_response(20.0, 1000.0, p["INS_GYRO_FILTER"]) * (
        noise.notch_response(20.0, 1000.0, centre, bandwidth, p["INS_HNTCH_ATT"], 3, 0) if p["INS_HNTCH_ENABLE"] else 1.0)))
    old, up = PARAMS | params, math.sqrt(0.3 / 0.25) if "INS_HNTCH_FREQ" not in {name for name, *_ in result["changes"]} else 1.0
    assert result["phase"] == pytest.approx(one(old, old["INS_HNTCH_FREQ"] * math.sqrt(1.2), old["INS_HNTCH_BW"] * math.sqrt(1.2)), abs=0.5)
    double = 2 if esc else up  # mode 3: the lowest frequency is half of the motor frequency
    assert result["phase_new"] == pytest.approx(one(new, new["INS_HNTCH_FREQ"] * double, new["INS_HNTCH_BW"] * double), abs=0.5)
    line = next(x for x in noise.text(result) if x.startswith("after the change"))
    assert f"{result['phase_new']:.0f} deg" in line and f"{result['phase']:.0f} deg before" in line and "tune again before the flight" in line


def test_without_motor_lines_there_is_no_mode(tmp_path):
    """The only peak of the RATE messages of a deadcat7 (SITL, 137 Hz) was a motor line: nothing in the log shows the difference."""
    result = noise.analyse(hover_log(tmp_path / "a.bin", mode=MODE, tone=0.0))
    assert result["motors"] == [] and result["mode"] is None and "motor line and a mode look the same" in result["why"]


@pytest.mark.parametrize("hz,right", [(80, True), (120, False), (150, False)])
def test_the_second_notch_alone(tmp_path, hz, right):
    params = {"INS_HNTCH_ENABLE": 0, "INS_HNTC2_ENABLE": 1, "INS_HNTC2_MODE": 1, "INS_HNTC2_FREQ": hz, "INS_HNTC2_BW": hz / 2, "INS_HNTC2_REF": 0.3, "INS_HNTC2_ATT": 40, "INS_HNTC2_HMNCS": 1}
    result = noise.analyse(hover_log(tmp_path / "a.bin", esc=1.0, params=params))
    assert result["changes"] == [] and (result["wrong"] + result["unsure"] == "") == right
    assert right or f"INS_HNTC2 at {hz} Hz takes only" in result["wrong"]


@pytest.mark.parametrize("cutoff,word", [(20, "too low"), (90, "too high")])
def test_a_wrong_gyro_filter_gets_its_correction(tmp_path, cutoff, word):
    result = noise.analyse(hover_log(tmp_path / "a.bin", esc=1.0, params={"INS_GYRO_FILTER": cutoff}))
    assert word in result["wrong"] and result["changes"] == [["INS_GYRO_FILTER", cutoff, 40.0]]


def test_a_notch_with_esc_telemetry_needs_its_logged_frequency(tmp_path):
    """INS_HNTCH_MODE 3: INS_HNTCH_FREQ is only the lowest frequency. The firmware logs the frequency of the filter in FCNS."""
    params = {"INS_HNTCH_MODE": 3, "INS_HNTCH_REF": 1, "INS_HNTCH_FREQ": 40, "INS_HNTCH_BW": 20}
    result = noise.analyse(hover_log(tmp_path / "a.bin", esc=1.0, params=params))
    assert result["wrong"] == "" and result["changes"] == [] and "FCNS" in result["unsure"]
    assert not any(x.startswith("filter verdict") for x in noise.text(result))
    t = np.arange(0, 40e6, 1e5)
    for centre, right in ((79.5, True), (120.0, False)):
        rows = message(60, "FCNS", "QBf", {"TimeUS": t, "I": 0 * t, "CF": 0 * t + centre})
        result = noise.analyse(hover_log(tmp_path / f"{centre}.bin", esc=1.0, params=params, extra=rows))
        assert result["unsure"] == "" and (result["wrong"] == "") == right and result["changes"] == []
        assert right or "SERVO_BLH_POLES" in result["wrong"]


@pytest.mark.parametrize("forward", [None, 0.0, 45.0])
def test_a_quadplane_log_uses_the_qtun_throttle(tmp_path, forward):
    """CTUN.ThO of a QuadPlane is the forward throttle in percent."""
    t = np.arange(0, 40e6, 1e5)
    ctun = message(61, "CTUN", "Qf", {"TimeUS": t, "ThO": 0 * t + forward}) if forward is not None else None
    result = noise.analyse(hover_log(tmp_path / "a.bin", plane=True, mode=MODE, extra=ctun))
    assert result["changes"] == []
    assert near(result["motors"], (76.0, 78.0, 81.0, 83.0)) and result["mode"] == pytest.approx(44.0, rel=0.05)
    assert result["crossover"] is None  # no RATE messages


def test_a_log_without_gyro_data_names_the_parameter_for_the_next_flight(tmp_path):
    result = noise.analyse(hover_log(tmp_path / "a.bin", kind="none", params={"INS_RAW_LOG_OPT": 0}))
    assert result["source"] == "" and result["changes"] == [] and result["next"] == [["INS_RAW_LOG_OPT", 0.0, 9]]
    lines = noise.text(result)
    assert len(lines) == 1 and "INS_RAW_LOG_OPT 0 -> 9" in lines[0]


def test_analyze_prints_the_verdict(tmp_path, capsys):
    log = hover_log(tmp_path / "a.bin", mode=(50.0, 14.0, 0.03), esc=1.0, params={"INS_HNTCH_FREQ": 60, "INS_HNTCH_BW": 30})
    with pytest.raises(SystemExit, match="RATE or PIDR"):  # the log has no PIDR for the margins: the verdict comes first
        cli.main(["analyze", str(log)])
    lines = [x for x in capsys.readouterr().out.splitlines() if x]
    start = next(i for i, x in enumerate(lines) if x.startswith("gyro noise"))
    verdict = lines[start:]
    assert len(verdict) <= 10
    assert any(x.startswith("motor lines: 7") for x in verdict) and any("bending mode: possibly" in x and "bending_hz = " in x for x in verdict)
    assert any("delay" in x for x in verdict) and any(x.startswith("change: INS_HNTCH_FREQ 60 -> ") for x in verdict)
    json.dumps(noise.analyse(log), allow_nan=False)  # the MCP server sends it


def test_calibrate_prints_the_bending_mode_and_the_user_adds_it(tmp_path, monkeypatch, capsys):
    """The log of test_calibrate.hover_log has RATE messages only and no motor noise: the noise module gets its own log."""
    from test_calibrate import hover_log as stick_log

    d = example("quad10")
    vehicle = analyze(parse_spec(d))
    assert tune.axis_plants(vehicle, vehicle.min).flex_hz == pytest.approx(FLEX_HZ_M / vehicle.arm_length)
    sticks, gyro = tmp_path / "sticks.bin", hover_log(tmp_path / "gyro.bin", mode=MODE)
    stick_log(sticks, d)
    out, m = calibrate.calibrate(d, sticks)
    assert m.bending_hz is None and "bending_hz" not in out["mass"]
    given = noise.analyse
    monkeypatch.setattr(noise, "analyse", lambda path: given(gyro))
    out, m = calibrate.calibrate(d, sticks)
    assert m.bending_hz == pytest.approx(44.0, rel=0.05) and "bending_hz" not in out["mass"]  # it can be a fan or a loose part
    vehicle = analyze(parse_spec(out | {"mass": out["mass"] | {"bending_hz": m.bending_hz}}))
    assert (tune.axis_plants(vehicle, vehicle.min).flex_hz == m.bending_hz).all()
    (tmp_path / "in.toml").write_text(to_toml(d), encoding="utf-8")
    cli.main(["calibrate", str(tmp_path / "in.toml"), str(sticks), "-o", str(tmp_path / "out.toml")])
    says = capsys.readouterr().out
    assert f"bending mode: possibly {m.bending_hz:.1f} Hz (the estimate from the arm length is" in says and f"bending_hz = {m.bending_hz:.4g}" in says
    assert says.index("Fly without the part") < says.index("tap the frame with the propellers off and the gyro log on") < says.index("sound")
    assert f"[mass] in {tmp_path / 'out.toml'}: bending_hz" in says and says.index("confirm first") < says.index("ardumorph predict")
    assert "bending_hz" not in (tmp_path / "out.toml").read_text(encoding="utf-8")
    for wrong in (0.5, 5000.0):
        with pytest.raises(SpecError, match="bending_hz"):
            parse_spec(d | {"mass": d["mass"] | {"bending_hz": wrong}})


def test_the_filter_formula_agrees_with_the_firmware():
    """ArduCopter 4.7.3 SITL, flight quad5_default of noise_flights.py, 40 s of hover: the cross spectrum of the raw gyro before and
    after the filters (INS_RAW_LOG_OPT 9), with coherence 1.000. Notch at 143 Hz, 71.5 Hz wide, 40 dB, harmonics 1 and 3."""
    hz, size, phase = np.array([[9.8, 0.9986, -13.2], [20.0, 0.9946, -27.6], [40.0, 0.9444, -58.3], [60.1, 0.7941, -91.7], [69.8, 0.6893, -107.9],
                                [100.1, 0.3626, -154.4], [120.1, 0.1785, 173.0], [200.2, 0.0815, -125.3], [299.8, 0.0267, -165.3]]).T
    gain = noise.notch_response(hz, 1000.0, 143.0, 71.5, 40.0, 5, 0) * noise.lowpass_response(hz, 1000.0, 72.0)
    assert np.abs(gain) == pytest.approx(size, rel=0.01)
    assert np.abs(np.degrees(np.angle(gain * np.exp(-1j * np.radians(phase))))).max() < 1.0


def sitl_log(path, params=(), esc=False):
    """data/hover_quad10_mode.npz as a log: the last 14 s of the hover and the stick doublets of the flight quad10_mode. esc: with the RPM of each
    motor, from its output and its true speed in the hover."""
    part = np.load(DATA / "hover_quad10_mode.npz")
    values = dict(zip(part["names"].tolist(), part["values"].tolist())) | dict(params)
    t = 10_000_000 + int(part["first_us"]) + np.r_[0, np.cumsum(part["step_us"].astype(int))]
    rate_t, out_t = (10_000_000 + 1000 * part[k].astype(int) for k in ("rate_ms", "rcou_ms"))
    rows = [message(51, "PARM", "QNf", {"TimeUS": np.zeros(len(values)), "Name": np.array([k.encode() for k in values]), "Value": np.array(list(values.values()))}),
            message(50, "RATE", "Qffffffffff", {"TimeUS": rate_t} | {k: 0 * rate_t for k in ("RDes", "R", "PDes", "P", "YDes", "Y")} | dict(zip(("ROut", "POut", "YOut", "AOut"), part["rate"]))),
            message(52, "RCOU", "QHHHH", {"TimeUS": out_t} | {f"C{k + 1}": x for k, x in enumerate(part["rcou"])}),
            message(56, "BARO", "Qf", {"TimeUS": np.r_[0, t[::1000]], "Alt": np.r_[0, 10 + 0 * t[::1000]]}),
            message(53, "GYR", "QBQfff", {"TimeUS": t, "I": 0 * t, "SampleUS": t} | dict(zip(noise.GYRO, part["gyro"] / 5000.0)))]
    if esc:
        out = (np.asarray(part["rcou"], float) - 1000) ** noise.SPEED_CURVE
        rpm = 60 * part["rotor_hz"][:, None] * out / np.median(out, 1)[:, None] + np.random.default_rng(6).normal(0, 10, out.shape)
        rows.append(message(57, "ESC", "QBf", {"TimeUS": np.tile(out_t, 4), "Instance": np.repeat(np.arange(4), len(out_t)), "RPM": rpm.ravel()}))
    path.write_bytes(b"".join(rows))
    return path, part


def test_a_sitl_flight_gives_its_true_mode(tmp_path, monkeypatch):
    """The part of the flight has no climb: the analysis gives no mode. Without this rule, it finds the true one."""
    log, part = sitl_log(tmp_path / "log.bin")
    result = noise.analyse(log)
    assert result["mode"] is None and "include the takeoff" in result["why"]
    monkeypatch.setattr(noise, "_stays", lambda flight, p: p["loss"] is not None and p["loss"] < noise.STAYS)
    assert noise.analyse(log)["mode"] == pytest.approx(float(part["mode_hz"]), rel=0.05)


@pytest.mark.parametrize("notch", [1.0, 0.75, 1.25, 0.0])
def test_a_sitl_flight_gives_its_true_motors_and_notch(tmp_path, notch):
    _, part = sitl_log(tmp_path / "right.bin")
    given = dict(zip(part["names"].tolist(), part["values"].tolist()))
    params = {k: given[k] * notch for k in ("INS_HNTCH_FREQ", "INS_HNTCH_BW")} if notch else {"INS_HNTCH_ENABLE": 0}
    result = noise.analyse(sitl_log(tmp_path / "log.bin", params)[0])
    assert near(result["motors"], part["rotor_hz"])
    assert result["changes"] == [] and "ESC telemetry" in result["unsure"]
    result = noise.analyse(sitl_log(tmp_path / "esc.bin", params, esc=True)[0])
    new = {name: value for name, _, value in result["changes"]}
    assert near(result["motors"], part["rotor_hz"]) and result["unsure"] == ""
    if notch == 1:
        assert result["wrong"] == "" and not new
    else:
        assert new["INS_HNTCH_FREQ"] == pytest.approx(part["rotor_hz"].mean(), rel=0.05)  # the ESC telemetry has 10 values each second: no notch that follows it
