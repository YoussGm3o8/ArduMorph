"""Findings of the review of 2026-12-24 on the log analysis: the filters (noise.py), the hover calibration (calibrate.py) and the chirps (logs.py)."""

import math

import numpy as np
import pytest
import test_calibrate as cal
import test_noise as tn
from conftest import example

from ardumorph import calibrate, flight, logs, noise, physics
from ardumorph.spec import parse_spec


# ---- the filters


def test_the_phase_of_the_filters_can_be_more_than_180_deg(tmp_path, monkeypatch):
    """The phase of one frequency alone is between -180 and 180 deg: a lag of 230 deg read as a lead of 130 deg."""
    monkeypatch.setattr(noise, "crossover", lambda *_: (45.0, "roll"))
    result = noise.analyse(tn.hover_log(tmp_path / "a.bin", params={"INS_GYRO_FILTER": 20, "INS_HNTCH_BW": 60, "INS_HNTCH_OPTS": 1}))
    f = np.linspace(0.0, 45.0, 2000)
    true = -math.degrees(np.unwrap(np.angle(noise.gain(noise.load(tmp_path / "a.bin"), f)))[-1])
    assert true > 180 and result["phase"] == pytest.approx(true, abs=0.5)


def test_a_double_notch_has_priority_over_a_triple_notch():
    """HarmonicNotchFilterParams::num_composite_notches: the first of double, triple and quintuple."""
    f = np.array([50.0, 80.0, 100.0])
    same = lambda a, b: np.allclose(noise.notch_response(f, 1000, 80, 40, 40, 1, a), noise.notch_response(f, 1000, 80, 40, 40, 1, b))
    assert same(1 | 16, 1) and same(16 | 64, 16) and not same(1, 16)


def test_one_notch_for_each_motor_becomes_one_wide_notch(tmp_path):
    """INS_HNTCH_OPTS bit 1 gives a notch to each motor. The correction has the width for all motors: four such notches have four times the lag."""
    t = np.arange(0, 40e6, 1e5)
    rows = tn.message(60, "FCN", "QBffff", {"TimeUS": t, "I": 0 * t} | {f"CF{k + 1}": 0 * t + 150.0 for k in range(4)})
    params = {"INS_HNTCH_MODE": 3, "INS_HNTCH_REF": 1, "INS_HNTCH_FREQ": 150, "INS_HNTCH_BW": 30, "INS_HNTCH_OPTS": 2}
    new = {name: x for name, _, x in noise.analyse(tn.hover_log(tmp_path / "a.bin", esc=1.0, params=params, extra=rows))["changes"]}
    assert new["INS_HNTCH_FREQ"] == pytest.approx(39.7, rel=0.02) and new["INS_HNTCH_OPTS"] == 0


def test_a_throttle_notch_without_a_reference_gets_one(tmp_path):
    """INS_HNTCH_REF is 0 in a new ArduPilot: the notch stays at INS_HNTCH_FREQ, and with only a new frequency it does not follow the motors."""
    result = noise.analyse(tn.hover_log(tmp_path / "a.bin", params={"INS_HNTCH_FREQ": 120, "INS_HNTCH_BW": 60, "INS_HNTCH_REF": 0}, blade=0.0, **tn.SLOW))
    new = {name: x for name, _, x in result["changes"]}
    assert new["INS_HNTCH_REF"] == pytest.approx(0.3, abs=0.02) and new["INS_HNTCH_FREQ"] == pytest.approx(79.5, rel=0.03)


def test_a_gyro_filter_that_is_off_is_not_too_low(tmp_path):
    result = noise.analyse(tn.hover_log(tmp_path / "a.bin", esc=1.0, params={"INS_GYRO_FILTER": 0}))
    assert "gyro filter is off" in result["wrong"] and result["changes"] == [["INS_GYRO_FILTER", 0.0, 40.0]]


def test_a_narrow_notch_at_the_motors_gets_a_wider_band(tmp_path):
    """The notch follows the RPM of the ESC telemetry and is at the motors: the number of poles is right."""
    t = np.arange(0, 40e6, 1e5)
    rows = tn.message(60, "FCNS", "QBf", {"TimeUS": t, "I": 0 * t, "CF": 0 * t + 79.5})
    params = {"INS_HNTCH_MODE": 3, "INS_HNTCH_REF": 1, "INS_HNTCH_FREQ": 40, "INS_HNTCH_BW": 1.5}
    result = noise.analyse(tn.hover_log(tmp_path / "a.bin", rotors=(70.0, 76.0, 83.0, 89.0), esc=1.0, params=params, extra=rows))
    assert result["unsure"] == "" and "POLES" not in result["wrong"]
    assert [name for name, *_ in result["changes"]] == ["INS_HNTCH_BW"] and result["changes"][0][2] > 15


def test_a_log_without_the_first_gyro_keeps_its_filters(tmp_path):
    t = np.arange(0, 40e6, 1e5)
    rows = tn.message(60, "IMU", "QBf", {"TimeUS": t, "I": 0 * t + 1, "GHz": 0 * t + 1000.0})
    data = noise.load(tn.hover_log(tmp_path / "a.bin", extra=rows))
    assert data.gyro_hz == 1000.0


def test_the_noise_before_the_filters_has_a_limit(tmp_path):
    """A log with only the gyro after the filters: the gyro filter takes all of the noise at half the sample rate, and the division gave 1e30 deg/s."""
    result = noise.analyse(tn.hover_log(tmp_path / "a.bin", kind="post", params={"INS_RAW_LOG_OPT": 4, "INS_GYRO_FILTER": 20}))
    assert result["before"] is None and result["after"] > 0 and noise.text(result)


def test_a_mode_above_the_band_of_the_rate_messages_does_not_stop_the_analysis(tmp_path):
    """The gyro batches show a peak at 217 Hz, and RATE at 400 Hz ends at 200 Hz."""
    result = noise.analyse(tn.hover_log(tmp_path / "a.bin", kind="batch", mode=(217.0, 25.0, 0.03), blade=0.0, params={"INS_LOG_BAT_OPT": 4, "INS_LOG_BAT_MASK": 1}))
    assert near(result["motors"])


def near(motors):
    return tn.near(motors, (76.0, 78.0, 81.0, 83.0))


def test_a_gyro_batch_has_the_time_of_its_samples(tmp_path):
    """The logger writes a batch up to some seconds after the samples: ISBH.SampleUS has the time of the first sample."""
    path = tn.hover_log(tmp_path / "a.bin", kind="batch", params={"INS_LOG_BAT_OPT": 4, "INS_LOG_BAT_MASK": 1})
    log = {k: dict(v) for k, v in logs.read(path, noise.TYPES).items()}
    params = logs.read_params(path)
    first = noise._batches(log, params, False)[3]
    log["ISBH"]["t"] = log["ISBH"]["t"] + 2.5
    assert np.allclose(noise._batches(log, params, False)[3], first)


def test_the_notch_of_a_climb_is_at_the_motor_speed_of_the_climb(tmp_path):
    """A notch with ESC telemetry follows the motors, and INS_HNTCH_FM_RAT lets a throttle notch go down."""
    row = lambda **k: [{"name": "INS_HNTCH", "mode": 3, "freq": 40, "bw": 20, "att": 40, "ref": 1, "harmonics": 1, "options": 0, "centres": [80.0], "lowest": 40.0} | k]
    f = np.array([64.0, 80.0, 100.0])
    data = noise.load(tn.hover_log(tmp_path / "a.bin"))
    deep = lambda notches, s: int(np.argmin(np.abs(noise.gain(data, f, np.array([s]), notches=notches, lowpass=0.0)[0])))
    assert [deep(row(), s) for s in (0.8, 1.0, 1.25)] == [0, 1, 2]
    assert [deep(row(mode=1, freq=80, bw=40, lowest=56.0), s) for s in (0.8, 1.25)] == [0, 2]
    assert deep(row(mode=1, freq=80, bw=40, lowest=80.0), 0.8) == 1 and deep(row(mode=0), 1.25) == 1


# ---- the hover calibration


def test_a_notch_without_a_reference_does_not_move_in_the_model(tmp_path):
    """INS_HNTCH_REF 0: a notch at INS_HNTCH_FREQ. The model had it at 1500 Hz. INS_HNTCH_FM_RAT 1: a notch that does not go below INS_HNTCH_FREQ."""
    v = physics.analyze(parse_spec(example("quad10")))
    notch = {"INS_HNTCH_ENABLE": 1, "INS_HNTCH_MODE": 1, "INS_HNTCH_FREQ": 30.0}
    hz = lambda **k: float(calibrate._logged_plant(v, notch | k, 0.35, 1 / 400)[0].notch_hz[0])
    assert hz(INS_HNTCH_REF=0.0) == 30.0
    assert hz(INS_HNTCH_REF=0.6) == 30.0 and hz(INS_HNTCH_REF=0.6, INS_HNTCH_FM_RAT=0.5) == pytest.approx(30 * math.sqrt(0.35 / 0.6))


def test_a_gyro_filter_that_is_off_is_off_in_the_model():
    v = physics.analyze(parse_spec(example("quad10")))
    plant, _, warnings = calibrate._logged_plant(v, {"INS_GYRO_FILTER": 0.0}, 0.35, 1 / 400)
    assert plant.gyro_hz[0] >= 400 and any("INS_GYRO_FILTER" in x for x in warnings)


def test_noise_without_stick_movement_is_not_a_response():
    """The windows overlap by 7/8: a few of them show the same samples, so their coherence is high by chance."""
    dt, freq, passed = 1 / 400, np.geomspace(*calibrate.BAND, calibrate.POINTS), 0
    for seed in range(8):
        r = np.random.default_rng(seed)
        n = int(30 / dt)
        t = np.arange(n) * dt
        stick = np.where((t > 10) & (t < 10.5), np.sin(4 * np.pi * (t - 10)), 0.0)
        _, coherence = calibrate._response(stick, r.normal(size=n), r.normal(size=n), dt, freq)
        passed += (coherence > calibrate.COHERENCE).sum() >= calibrate.MIN_POINTS
    assert passed == 0


def test_the_gains_of_a_flight_with_the_slew_limiter(tmp_path):
    """AC_PID::update_all: Dmod is on P and on D after its filter, and not on the error of I."""
    from ardumorph.export import AXES

    n = 40 * 400
    t = 1.0 + np.arange(n) / 400
    r = np.random.default_rng(2)
    spectrum, f = np.fft.rfft(r.normal(size=n)), np.fft.rfftfreq(n, 1 / 400)
    error = np.fft.irfft(spectrum * ((f > 0.5) & (f < 20)), n)
    mod = np.where((t % 1.0) < 0.5, 1.0, 0.5)
    logged = {f"ATC_RAT_{a}_{k}": x for a in AXES for k, x in (("P", 0.15), ("I", 0.15), ("D", 0.005), ("FLTD", 15.0), ("FLTE", 0.0))} | {f"ATC_ANG_{a}_P": 5.0 for a in AXES}
    slope, d = np.diff(error, prepend=error[0]) * 400, np.zeros(n)
    share = (1 / 400) / (1 / 400 + 1 / (2 * np.pi * 15.0))
    for k in range(1, n):
        d[k] = d[k - 1] + share * (slope[k] - d[k - 1])
    more = b"".join(cal._pack_message(number, "PID" + a[0], "Qfffff", ["TimeUS", "Err", "P", "I", "D", "Dmod"],
                                      [(int(x[0]), *map(float, x[1:])) for x in zip(np.rint(t * 1e6), error, 0.15 * error * mod, np.cumsum(0.15 * error / 400), 0.005 * d * mod, mod)])
                    for number, a in zip((61, 62, 63), AXES))
    (tmp_path / "a.bin").write_bytes(more)
    gains, source = calibrate._flown_gains(tmp_path / "a.bin", logged, "ATC_", t[0], t[-1])
    assert source == "flight" and gains[:, :3] == pytest.approx(np.tile([0.15, 0.15, 0.005], (3, 1)), rel=0.02)


def test_an_integrator_that_does_not_move_keeps_its_gain(tmp_path):
    """At a limit of the output the firmware holds I. The log then does not show its gain: it is the one of the parameters, not 0."""
    d = example("quad10")
    cal.hover_log(tmp_path / "a.bin", d, ka=np.ones(3), tau=1.0)
    cal._add_gains(tmp_path / "a.bin", d)
    rows = {name: dict(x) for name, x in logs.read(tmp_path / "a.bin", ("PIDR", "PIDP", "PIDY", "PARM")).items()}
    rows["PIDY"]["I"] = 0 * rows["PIDY"]["I"]
    logged = logs.read_params(tmp_path / "a.bin")
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(logs, "read", lambda *_: {k: x for k, x in rows.items() if k != "PARM"})
        gains, _ = calibrate._flown_gains(None, logged, "ATC_", 5.0, 38.0)
    assert gains[2, 1] == pytest.approx(logged["ATC_RAT_YAW_I"])


def test_a_response_that_does_not_fit_the_model_gives_a_warning(monkeypatch):
    v = physics.analyze(parse_spec(example("quad10")))
    m = calibrate.Measured(v.min.hover, np.array([1.3, 0.8, 1.0]), 1.2, misfit=np.array([0.6, 0.2, 0.1]))
    monkeypatch.setattr(calibrate, "measure", lambda *_: m)
    assert any("roll response" in x and "not clear" in x for x in calibrate.calibrate(example("quad10"), None)[1].warnings)
    monkeypatch.setattr(calibrate, "measure", lambda *_: cal.dataclasses.replace(m, misfit=np.array([0.2, 0.2, 0.1])))
    assert not any("not clear" in x for x in calibrate.calibrate(example("quad10"), None)[1].warnings)


def test_a_long_time_on_the_ground_before_a_short_hover(tmp_path):
    """45 s with the motors on and on the ground, a stop, then a hover of 40 s: the hover is the flight."""
    d = example("quad10")
    log = tmp_path / "a.bin"
    cal.hover_log(log, d)
    rate = {k: np.asarray(x) for k, x in logs.read(log, ("RATE",))["RATE"].items() if k != "t"}
    n, step = len(rate["AOut"]), 1 / 400
    ground = {k: (0.1 if k in ("AOut", "AOutSlew") else 0.0) * np.ones(int(45 / step)) for k in rate}
    t = np.concatenate([1 + np.arange(int(45 / step)) * step, 50 + np.arange(n) * step])
    cal.write_log(log, {"TimeUS": t * 1e6} | {k: np.concatenate([ground[k], rate[k]]) for k in cal.RATE.split(",")[1:]})
    baro = np.arange(0, 90, 0.1)
    log.write_bytes(log.read_bytes() + cal._pack_message(56, "BARO", "QBf", ["TimeUS", "I", "Alt"], [(int(x * 1e6), 0, 10.0 if x > 51 else 0.0) for x in baro]))
    out, hover, _ = calibrate._flight(log)
    assert out["t"][0] > 50 and hover == pytest.approx(physics.analyze(parse_spec(d)).min.hover, abs=0.01)


def test_lost_rows_in_the_hover_give_a_warning(tmp_path):
    d = example("quad10")
    log = tmp_path / "a.bin"
    cal.hover_log(log, d)
    v = physics.analyze(parse_spec(d))
    assert not any("lost" in x for x in calibrate.measure(v, log).warnings)
    rate = {k: np.asarray(x) for k, x in logs.read(log, ("RATE",))["RATE"].items()}
    keep = rate["t"] % 1.0 > 0.2
    cal.write_log(log, {"TimeUS": rate["t"][keep] * 1e6} | {k: rate[k][keep] for k in cal.RATE.split(",")[1:]})
    assert any("lost 20%" in x for x in calibrate.measure(v, log).warnings)


def test_the_side_limit_counts_the_pitch_trim_of_the_cruise():
    """The motors already have the thrust difference that holds the pitch: less is left for the roll."""
    v = physics.analyze(parse_spec(example("tandem")))
    out = []
    for case, payload in ((v.min, 0.0), (v.max, v.spec.mass_max - v.spec.mass_min)):
        t = flight.trim(v, v.spec.cruise, payload)
        room = physics.headroom(v.factors, v.demand(t.command, t.throttle))[2]
        out.append(abs(t.b[5, 2]) * case.inertia[2] * room / (case.mass * physics.G))
    assert flight.side_limit(v) == pytest.approx(min(out))


# ---- the chirps


def test_a_lost_pid_row_is_not_a_chirp(tmp_path):
    """The RATE row without a PID row of its own loop took the PID row of the next loop: the difference looked like a chirp."""
    n = 400
    t, out = np.arange(1, n + 1) * 2500, np.sin(np.arange(n) / 10)
    names = ["TimeUS", "RDes", "R", "ROut", "PDes", "P", "POut", "YDes", "Y", "YOut"]
    data = cal._pack_message(50, "RATE", "Q" + "f" * 9, names, [(int(t[i]), 0.0, 0.0, float(out[i]), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0) for i in range(n)])
    data += cal._pack_message(51, "PIDR", "Qfff", ["TimeUS", "P", "I", "D"], [(int(t[i]) - 50, float(out[i]), 0.0, 0.0) for i in range(n) if i != 200])
    (tmp_path / "a.bin").write_bytes(data)
    rows = logs.axis_data(tmp_path / "a.bin", "roll")
    assert len(rows.t) == n - 1 and np.abs(rows.out - rows.pid).max() < 1e-6


def test_a_chirp_of_a_plane_at_50_hz_is_long_enough():
    """1000 rows are 2.5 s at 400 Hz, and 20 s at the 50 Hz of a plane."""
    t = np.arange(0, 15, 0.02)
    chirp = 0.1 * np.sin(2 * np.pi * np.cumsum(np.geomspace(0.5, 8, len(t))) * 0.02)
    data = logs.AxisData(t, 0 * t, 0 * t, 0 * t, chirp)
    assert len(logs.open_loop(data, (0.5, 8.0))[0]) == 100
    with pytest.raises(ValueError, match="no SYSID"):
        logs.open_loop(logs.AxisData(t[:60], *(0 * t[:60],) * 3, chirp[:60]), (0.5, 8.0))


def test_a_log_that_ends_in_the_oscillation_did_not_settle():
    t = np.arange(0, 12, 0.01)
    rate = np.where(t > 10, 1.0, 0.0)
    assert logs.settle_time(logs.AxisData(t, 0 * t, rate, 0 * t, 0 * t), 10.0) == math.inf


def test_noise_at_the_top_of_the_chirp_band_hides_the_gain_margin():
    """All frequencies above 6 Hz are hidden: nothing shows if the response crosses -180 deg there. The margin was infinite."""
    s = 2j * np.pi * np.geomspace(0.4, 40, 100)
    loop = 30 * (1 + 2 / s) / (s * (0.04 * s + 1)) * np.exp(-0.012 * s)
    pm, gm = logs.margins(loop)
    assert gm == pytest.approx(8.5, abs=0.2)
    loop[np.abs(s) > 2 * np.pi * 6] = np.nan
    low, hidden = logs.margins(loop)
    assert low == pytest.approx(pm, abs=0.1) and math.isnan(hidden)
