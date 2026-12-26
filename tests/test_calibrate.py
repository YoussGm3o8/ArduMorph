"""Calibration from a dataflash log of a simulated hover with known errors in the specification."""

import dataclasses
import math
import struct
import tomllib

import numpy as np
import pytest
from conftest import example
from test_predict import SPEC

from ardumorph import calibrate, logs, noise, physics, sim, tune
from ardumorph.physics import analyze
from ardumorph.predict import predict
from ardumorph.spec import parse_spec

RATE = "TimeUS,RDes,R,ROut,PDes,P,POut,YDes,Y,YOut,ADes,A,AOut,AOutSlew"
KA, TAU = np.array([1.25, 0.8, 1.1]), 1.5  # the true vehicle over the specification


def write_log(path, columns: dict, name="RATE", number=50):
    """A dataflash file with one message type of float columns. columns: TimeUS and the other columns of `name`, in order."""
    fmt = "Q" + "f" * (len(columns) - 1)
    row = struct.Struct("<" + fmt)
    head = struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, number, 3 + row.size, name.encode(), fmt.encode(), ",".join(columns).encode())
    rows = np.column_stack(list(columns.values()))
    path.write_bytes(head + b"".join(b"\xa3\x95" + bytes([number]) + row.pack(int(r[0]), *r[1:]) for r in rows))


def hover_log(path, d, seconds=40.0, ka=KA, tau=TAU, servo_yaw=False, damping=None, yaw=1.0, trim=(0.0, 0.0, 0.0)):
    """Hover with random stick movement on all axes, flown by the model of the true vehicle. A helicopter has its rate
    damping through the rotor: an inertia error scales the damping with the authority. servo_yaw: the yaw is a servo,
    so the motor lag error tau does not change the yaw lag. damping (1/s): the air on the wings, which the model does not have.
    yaw: size of the yaw stick movement, 1 = as on the other axes. trim: the constant mixer command that holds a CG error."""
    vehicle = analyze(parse_spec(d))
    plant = tune.axis_plants(vehicle, vehicle.min)
    lag = np.array([tau, tau, 1.0 if servo_yaw else tau])
    true = plant.replace(ka=plant.ka * ka, tau_m=plant.tau_m * lag, tau_z=plant.tau_z * tau)
    if vehicle.spec.heli is not None:
        true = true.replace(damping=plant.damping * ka)
    if damping is not None:
        true = true.replace(damping=np.asarray(damping, float))
    n = int(seconds / sim.DT)
    spectrum = np.fft.rfft(np.random.default_rng(1).normal(size=(3, n)))
    f = np.fft.rfftfreq(n, sim.DT)
    stick = np.fft.irfft(spectrum * ((f > 0.5) & (f < 8)), n)
    stick *= 0.5 / stick.std(axis=1, keepdims=True)  # rad/s
    stick[2] *= yaw
    params = predict(parse_spec(d), iters=20).tuned["min"]
    _, error, command, gyro = sim.rollout(true, sim.discretize(true), params, np.cumsum(stick, 1) * sim.DT, stick, np.zeros((3, n)), np.zeros((3, n)))
    t = np.arange(n) * sim.DT + 1.0
    throttle = np.where(t < 2.0, 0.0, vehicle.min.hover)
    deg = np.degrees
    columns = {"TimeUS": t * 1e6}
    for axis, (des, rate, out) in enumerate(logs._RATE.values()):
        columns |= {des: deg(error[axis] + gyro[axis]), rate: deg(gyro[axis]), out: command[axis] + trim[axis]}
    columns |= {"ADes": 0 * t, "A": 0 * t, "AOut": throttle, "AOutSlew": throttle}
    write_log(path, {k: columns[k] for k in RATE.split(",")})


def test_the_log_reader_reads_what_was_written(tmp_path):
    t = np.arange(5) * 0.0025
    write_log(tmp_path / "a.bin", {"TimeUS": t * 1e6, "RDes": t + 1, "R": -t})
    out = logs.read(tmp_path / "a.bin", ("RATE",))["RATE"]
    assert np.allclose(out["t"], t) and np.allclose(out["RDes"], t + 1) and np.allclose(out["R"], -t)


def test_calibration_finds_the_errors_of_the_specification(tmp_path):
    d = example("quad10")
    hover_log(tmp_path / "hover.bin", d)
    out, m = calibrate.calibrate(d, tmp_path / "hover.bin")
    assert m.ka == pytest.approx(KA, rel=0.05)
    assert m.tau == pytest.approx(TAU, rel=0.1)
    assert m.hover == pytest.approx(analyze(parse_spec(d)).min.hover)
    # the calibrated specification has the measured authority
    assert analyze(parse_spec(out)).min.ka == pytest.approx(analyze(parse_spec(d)).min.ka * KA, rel=0.05)


def _add_gains(path, d, flown=lambda t: 1.0, lua=False, change=(), later=(), axes="RPY"):
    """The parameters of the tune of d, and PID messages of a controller that flew flown(t) times the rate P, I and D. change: {name: factor}
    on these parameters, later: (seconds, {name: factor}), a change in the log. axes: the axes with PID messages."""
    from ardumorph import export

    values = predict(parse_spec(d), iters=20).values
    values |= {k: values[k] * x for k, x in dict(change).items()}
    names = [f"ATC_{k}" for a in export.AXES for k in (f"RAT_{a}_P", f"RAT_{a}_I", f"RAT_{a}_D", f"RAT_{a}_FLTT", f"RAT_{a}_FLTD", f"RAT_{a}_FLTE", f"ANG_{a}_P")]
    more = _pack_message(60, "PARM", "QNf", ["TimeUS", "Name", "Value"], [(1000, k.encode(), values[k]) for k in names]
                         + [(int(later[0] * 1e6), k.encode(), values[k] * x) for k, x in dict(later[1] if later else {}).items()])
    rate = logs.read(path, ("RATE",))["RATE"]
    t, k, kept = np.asarray(rate["t"]), np.array([flown(x) for x in rate["t"]]), len(more)
    for number, axis, (des, act, _) in zip((61, 62, 63), export.AXES, logs._RATE.values()):
        error = np.radians(np.asarray(rate[des]) - np.asarray(rate[act]))
        p, i, d_gain, hz = (values[f"ATC_RAT_{axis}_{x}"] for x in ("P", "I", "D", "FLTD"))
        slope, filtered = np.diff(error, prepend=error[0]) / sim.DT, np.zeros(len(error))
        for n in range(1, len(error)):
            filtered[n] = filtered[n - 1] + (slope[n] - filtered[n - 1]) * sim.DT / (sim.DT + 1 / (2 * np.pi * hz))
        rows = zip((t * 1e6).astype(int), error, k * p * error, np.cumsum(k * i * error * sim.DT), k * d_gain * filtered, np.ones(len(t)))
        more += _pack_message(number, "PID" + axis[0], "Qfffff", ["TimeUS", "Err", "P", "I", "D", "Dmod"], [(int(r[0]), *map(float, r[1:])) for r in rows])
        if axis[0] not in axes:
            more = more[:kept]
        kept = len(more)
    if lua:
        more += _pack_message(64, "AMRF", "Qf", ["TimeUS", "Lam"], [(int(2e6), 0.0)])
    path.write_bytes(path.read_bytes() + more)


@pytest.mark.parametrize("factor, verdicts", [(1.0, {"good", "near"}), (3.0, {"high"}), (0.25, {"low"})])
def test_a_hover_log_without_a_chirp_tells_if_the_gains_are_too_high_or_too_low(tmp_path, factor, verdicts):
    """The parameters in the log are those of the tune in all three cases: ardumorph.lua changes the gains in flight, and only the PID messages show it."""
    d = example("quad10")
    hover_log(tmp_path / "hover.bin", d, ka=np.ones(3), tau=1.0)  # the vehicle of the specification: its own tune fits
    _add_gains(tmp_path / "hover.bin", d, lambda t: factor)
    out, m = calibrate.calibrate(d, tmp_path / "hover.bin")
    rows = calibrate.flown(out, m, tmp_path / "hover.bin")
    assert [r["axis"] for r in rows] == ["roll", "pitch", "yaw"]
    assert {r["verdict"] for r in rows[:2]} <= verdicts
    assert all(r["pm"][0] <= r["pm"][1] and r["gm"][0] <= r["gm"][1] for r in rows)


def test_a_racer_that_hovers_below_5_percent_throttle_is_calibrated(tmp_path):
    """Before, the throttle limit for "the motors are on" was 0.05, and the error was "the vehicle did not leave the ground"."""
    d = example("quad5")
    d["mass"]["min_kg"] = d["mass"]["max_kg"] = 0.45
    assert 0.02 < analyze(parse_spec(d)).min.hover < 0.05
    hover_log(tmp_path / "hover.bin", d)
    assert calibrate.calibrate(d, tmp_path / "hover.bin")[1].ka == pytest.approx(KA, rel=0.05)


def _verdicts(tmp_path, seconds=40.0, ka=np.ones(3), site=None, **gains):
    d = example("quad10")
    path = tmp_path / "hover.bin"
    hover_log(path, d, seconds=seconds, ka=ka, tau=1.0)
    _add_gains(path, d, **gains)
    out, m = calibrate.calibrate(d, path)
    return calibrate.flown(out, m, path)


def test_the_parameters_count_as_they_were_in_the_hover(tmp_path):
    """The user flew high gains and lowered them after the landing. Before, the last value of the log counted, and the verdict was good."""
    high = {f"ATC_RAT_{a}_{k}": 3.0 for a in ("RLL", "PIT", "YAW") for k in "PID"}
    rows = _verdicts(tmp_path, change=high, later=(60.0, {k: 1 / 3 for k in high}), axes="")
    assert [r["verdict"] for r in rows[:2]] == ["high", "high"] and rows[0]["source"] == "parameters"
    with pytest.raises(calibrate.LogError, match="parameters of the controller changed"):
        _verdicts(tmp_path, later=(20.0, {"ATC_ANG_YAW_P": 2.5}))


def test_gains_that_are_far_too_high_are_not_called_too_low(tmp_path):
    """Before, a loop that is unstable with 0.8 and with 1.25 times the gains got the verdict low."""
    assert {r["verdict"] for r in _verdicts(tmp_path, flown=lambda t: 8.0)[:2]} == {"high"}


@pytest.mark.parametrize("change", [{"ATC_RAT_RLL_I": 12.0}, {"ATC_ANG_RLL_P": 6.0}])
def test_one_gain_that_is_too_high_is_never_called_too_low_or_good(tmp_path, change):
    assert _verdicts(tmp_path, change=change)[0]["verdict"] in ("wrong", "high")


def test_pid_messages_of_one_axis_or_of_a_part_of_the_hover_give_a_clear_error(tmp_path):
    with pytest.raises(calibrate.LogError, match="no PID messages of pitch"):
        _verdicts(tmp_path, axes="R")


@pytest.mark.parametrize("change", [{"SCHED_LOOP_RATE": 800.0}, {"FSTRATE_ENABLE": 1.0}])
def test_a_log_that_is_slower_than_the_loop_gives_the_gains_from_p(tmp_path, monkeypatch, change):
    """Before: "the gains of roll changed in this flight". The rows do not show each step of I and D."""
    monkeypatch.setattr(noise, "_flown", lambda *a, real=noise._flown: (real(*a)[0] | change, False))
    monkeypatch.setattr(calibrate, "_logged_plant", lambda vehicle, logged, hover, dt: (tune.axis_plants(vehicle, vehicle.min), sim.DT, ()))
    seen = []
    monkeypatch.setattr(calibrate, "_flown_gains", lambda *a, real=calibrate._flown_gains: seen.append((real(*a), a[1])) or seen[-1][0])
    _verdicts(tmp_path, flown=lambda t: 0.65)
    gains, logged = seen[0][0][0], seen[0][1]
    assert seen[0][0][1] == "P only"
    assert gains[0, :3] == pytest.approx([0.65 * logged[f"ATC_RAT_RLL_{k}"] for k in "PID"], rel=0.01)


def test_an_axis_with_no_margin_is_wrong_and_not_unknown(tmp_path, monkeypatch):
    """A vehicle that oscillates in calm air also has a large misfit. Before, the advice was to fly again."""
    real = calibrate.measure
    monkeypatch.setattr(calibrate, "measure", lambda v, log: dataclasses.replace(real(v, log), misfit=np.full(3, 0.6)))
    assert {r["verdict"] for r in _verdicts(tmp_path, flown=lambda t: 8.0)[:2]} == {"high"}


def test_a_gain_that_a_transmitter_knob_changes_gives_no_verdict(tmp_path):
    """The firmware writes no PARM row for the tuning knob. Before, an angle P of 2.5 times the logged one got the verdict good."""
    d = example("quad10")
    hover_log(tmp_path / "hover.bin", d, ka=np.ones(3), tau=1.0)
    _add_gains(tmp_path / "hover.bin", d)
    out, m = calibrate.calibrate(d, tmp_path / "hover.bin")
    knob = lambda values: _pack_message(65, "PTUN", "QBfff", ["TimeUS", "Param", "TunVal", "TunMin", "TunMax"], [(int(t * 1e6), 1, v, 2.0, 9.0) for t, v in enumerate(values, 3)])
    path = tmp_path / "hover.bin"
    plain = path.read_bytes()
    path.write_bytes(plain + knob([4.5, 4.5]))
    assert len(calibrate.flown(out, m, path)) == 3
    path.write_bytes(plain + knob([3.2, 8.0]))
    with pytest.raises(calibrate.LogError, match="tuning knob"):
        calibrate.flown(out, m, path)


def test_gusts_that_hide_the_margins_give_no_verdict(tmp_path, monkeypatch):
    real = calibrate.measure
    monkeypatch.setattr(calibrate, "measure", lambda v, log: dataclasses.replace(real(v, log), misfit=np.array([0.5, 0.1, 0.1])))
    assert [r["verdict"] == "unknown" for r in _verdicts(tmp_path)] == [True, False, False]


def test_gains_that_change_in_the_flight_have_no_margins(tmp_path):
    d = example("quad10")
    hover_log(tmp_path / "hover.bin", d)
    _add_gains(tmp_path / "hover.bin", d, lambda t: 1.0 if t < 20 else 0.65, lua=True)  # a cut of the guard
    out, m = calibrate.calibrate(d, tmp_path / "hover.bin")
    with pytest.raises(calibrate.LogError, match="the gains of roll changed in this flight"):
        calibrate.flown(out, m, tmp_path / "hover.bin")


def test_a_log_without_flight_gives_a_clear_error(tmp_path):
    t = np.arange(100) * 0.0025
    write_log(tmp_path / "ground.bin", {k: t * 1e6 if k == "TimeUS" else 0 * t for k in RATE.split(",")})
    with pytest.raises(calibrate.LogError, match="no flight"):
        calibrate.calibrate(example("quad10"), tmp_path / "ground.bin")


def test_the_calibrate_command_writes_the_calibrated_specification(tmp_path, capsys):
    from ardumorph import cli

    hover_log(tmp_path / "hover.bin", example("quad10"))
    cli.main(["calibrate", str(SPEC), str(tmp_path / "hover.bin"), "-o", str(tmp_path / "new.toml")])
    new = tomllib.loads((tmp_path / "new.toml").read_text())
    assert new["motor"]["tau_s"] > 0 and len(new["mass"]["inertia_kgm2"]) == 3
    assert "Make the final tune" in capsys.readouterr().out


@pytest.mark.parametrize("before_s,level", [(35.0, 0.08), (12.0, 1.0)])
def test_calibration_ignores_long_ground_idle(tmp_path, before_s, level):
    """Before the hover: a long armed idle above 0.05, or a 12 s climb at full throttle (the SITL helicopter climbs on
    full collective). Neither may move the hover estimate or shorten the flight window."""
    d = example("quad10")
    vehicle = analyze(parse_spec(d))
    plant = tune.axis_plants(vehicle, vehicle.min)
    true = plant.replace(ka=plant.ka * KA, tau_m=plant.tau_m * TAU, tau_z=plant.tau_z * TAU)
    idle_s, hover_s = before_s, 25.0
    n_idle, n_hover = int(idle_s / sim.DT), int(hover_s / sim.DT)
    n = n_idle + n_hover
    spectrum = np.fft.rfft(np.random.default_rng(1).normal(size=(3, n_hover)))
    f = np.fft.rfftfreq(n_hover, sim.DT)
    stick = np.fft.irfft(spectrum * ((f > 0.5) & (f < 8)), n_hover)
    stick *= 0.5 / stick.std(axis=1, keepdims=True)
    params = predict(parse_spec(d), iters=20).tuned["min"]
    _, error, command, gyro = sim.rollout(true, sim.discretize(true), params, np.cumsum(stick, 1) * sim.DT, stick, np.zeros((3, n_hover)), np.zeros((3, n_hover)))
    t = np.arange(n) * sim.DT + 1.0
    throttle = np.concatenate([np.full(n_idle, level), np.full(n_hover, vehicle.min.hover)])  # armed idle > 0.05 for longer than the flight
    pad = lambda x: np.concatenate([np.zeros(n_idle), x])
    columns = {"TimeUS": t * 1e6}
    for axis, (des, rate, out) in enumerate(logs._RATE.values()):
        columns |= {des: np.degrees(pad(error[axis] + gyro[axis])), rate: np.degrees(pad(gyro[axis])), out: pad(command[axis])}
    columns |= {"ADes": 0 * t, "A": 0 * t, "AOut": throttle, "AOutSlew": throttle}
    write_log(tmp_path / "idle.bin", {k: columns[k] for k in RATE.split(",")})
    _, m = calibrate.calibrate(d, tmp_path / "idle.bin")
    assert m.hover == pytest.approx(vehicle.min.hover, abs=0.01)


def _pack_message(number: int, name: str, df_fmt: str, columns: list[str], rows: list[tuple]) -> bytes:
    struct_fmt = "<" + "".join("16s" if c == "N" else c for c in df_fmt)
    row_s = struct.Struct(struct_fmt)
    head = struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, number, 3 + row_s.size, name.encode(), df_fmt.encode(), ",".join(columns).encode())
    return head + b"".join(b"\xa3\x95" + bytes([number]) + row_s.pack(*r) for r in rows)


def test_cached_log_arrays_are_read_only(tmp_path):
    t = np.arange(5) * 0.0025
    write_log(tmp_path / "ro.bin", {"TimeUS": t * 1e6, "RDes": t + 1, "R": -t})
    out = logs.read(tmp_path / "ro.bin", ("RATE",))["RATE"]
    assert not out["RDes"].flags.writeable
    with pytest.raises(ValueError):
        out["RDes"][0] = 999.0


def test_calibration_reads_parm_and_warns_on_mismatch(tmp_path):
    d = example("quad10")
    vehicle = analyze(parse_spec(d))
    dt = 1.0 / 200.0
    plant = tune.axis_plants(vehicle, vehicle.min).replace(gyro_hz=np.full(3, 20.0), notch_hz=np.zeros(3))
    true = plant.replace(ka=plant.ka * KA, tau_m=plant.tau_m * TAU, tau_z=plant.tau_z * TAU)
    n = int(40.0 / dt)
    spectrum = np.fft.rfft(np.random.default_rng(2).normal(size=(3, n)))
    f = np.fft.rfftfreq(n, dt)
    stick = np.fft.irfft(spectrum * ((f > 0.5) & (f < 8)), n)
    stick *= 0.5 / stick.std(axis=1, keepdims=True)
    params = predict(parse_spec(d), iters=20).tuned["min"]
    _, error, command, gyro = sim.rollout(true, sim.discretize(true, dt), params, np.cumsum(stick, 1) * dt, stick, np.zeros((3, n)), np.zeros((3, n)), dt=dt)
    t = np.arange(n) * dt + 1.0
    throttle = np.where(t < 2.0, 0.0, vehicle.min.hover)
    cols = {"TimeUS": t * 1e6}
    for axis, (des, rate, out) in enumerate(logs._RATE.values()):
        cols |= {des: np.degrees(error[axis] + gyro[axis]), rate: np.degrees(gyro[axis]), out: command[axis]}
    cols |= {"ADes": 0 * t, "A": 0 * t, "AOut": throttle, "AOutSlew": throttle}
    rate_cols = RATE.split(",")
    rate_rows = [(int(cols["TimeUS"][i]), *(float(cols[k][i]) for k in rate_cols[1:])) for i in range(n)]
    parm_rows = [
        (1000, b"SCHED_LOOP_RATE".ljust(16, b"\0"), 200.0),
        (2000, b"INS_GYRO_FILTER".ljust(16, b"\0"), 20.0),
        (3000, b"INS_HNTCH_ENABLE".ljust(16, b"\0"), 0.0),
    ]
    log_path = tmp_path / "parm_mismatch.bin"
    log_path.write_bytes(
        _pack_message(50, "RATE", "Q" + "f" * (len(rate_cols) - 1), rate_cols, rate_rows)
        + _pack_message(51, "PARM", "QNf", ["TimeUS", "Name", "Value"], parm_rows)
    )
    parsed = logs.read_params(log_path)
    assert parsed["SCHED_LOOP_RATE"] == 200.0 and parsed["INS_GYRO_FILTER"] == 20.0 and parsed["INS_HNTCH_ENABLE"] == 0.0
    m = calibrate.measure(vehicle, log_path)
    assert m.ka == pytest.approx(KA, rel=0.08)
    assert m.tau == pytest.approx(TAU, rel=0.12)
    assert any("SCHED_LOOP_RATE" in w for w in m.warnings)
    assert any("INS_GYRO_FILTER" in w for w in m.warnings)
    assert any("INS_HNTCH_ENABLE" in w for w in m.warnings)


def test_calibration_uses_exogenous_att_des_under_low_freq_gust(tmp_path):
    d = example("quad10")
    vehicle = analyze(parse_spec(d))
    plant = tune.axis_plants(vehicle, vehicle.min)
    true = plant.replace(ka=plant.ka * KA, tau_m=plant.tau_m * TAU, tau_z=plant.tau_z * TAU)
    n = int(40.0 / sim.DT)
    rng = np.random.default_rng(7)
    f = np.fft.rfftfreq(n, sim.DT)
    rate_spec = np.fft.rfft(rng.normal(size=(3, n)))
    rate_ff = np.fft.irfft(rate_spec * ((f > 0.5) & (f < 8.0)), n)
    rate_ff *= 0.8 / rate_ff.std(axis=1, keepdims=True)
    att_des = np.cumsum(rate_ff, axis=1) * sim.DT
    att_des -= att_des.mean(axis=1, keepdims=True)
    # Low-frequency wind gust on roll and pitch (biases RATE.RDes/PDes below 1 Hz in ALT_HOLD)
    gust_spec = np.fft.rfft(rng.normal(size=(3, n)))
    gust = np.fft.irfft(gust_spec * ((f > 0.2) & (f < 1.2)), n)
    gust *= 0.06 * true.ka[:, None] / np.maximum(gust.std(axis=1, keepdims=True), 1e-6)
    params = predict(parse_spec(d), iters=20).tuned["min"]
    angle, error, command, gyro = sim.rollout(true, sim.discretize(true), params, att_des, rate_ff, gust, np.zeros((3, n)))
    t = np.arange(n) * sim.DT + 1.0
    throttle = np.where(t < 2.0, 0.0, vehicle.min.hover)
    cols = {"TimeUS": t * 1e6}
    for axis, (des, rate, out) in enumerate(logs._RATE.values()):
        cols |= {des: np.degrees(error[axis] + gyro[axis]), rate: np.degrees(gyro[axis]), out: command[axis]}
    cols |= {"ADes": 0 * t, "A": 0 * t, "AOut": throttle, "AOutSlew": throttle}
    rate_cols = RATE.split(",")
    rate_rows = [(int(cols["TimeUS"][i]), *(float(cols[k][i]) for k in rate_cols[1:])) for i in range(n)]
    att_cols = ["TimeUS", "DesRoll", "Roll", "DesPitch", "Pitch"]
    att_rows = [(int(t[i] * 1e6), float(np.degrees(att_des[0, i])), float(np.degrees(angle[0, i])),
                 float(np.degrees(att_des[1, i])), float(np.degrees(angle[1, i]))) for i in range(0, n, 4)]
    log_path = tmp_path / "att_gust.bin"
    log_path.write_bytes(
        _pack_message(50, "RATE", "Q" + "f" * (len(rate_cols) - 1), rate_cols, rate_rows)
        + _pack_message(52, "ATT", "Qffff", att_cols, att_rows)
    )
    m = calibrate.measure(vehicle, log_path)
    assert m.ka == pytest.approx(KA, rel=0.08)
    assert m.tau == pytest.approx(TAU, rel=0.12)


def test_tailsitter_calibration_ignores_fw_frame_att(tmp_path):
    """H1: Tailsitter hover logs have ATT in fixed-wing frame (45/90 deg pitch) while RATE is in hover frame."""

    wing_raw = example("wing45")
    vehicle = analyze(parse_spec(wing_raw))
    plant = tune.axis_plants(vehicle, vehicle.min)
    true = plant.replace(ka=plant.ka * KA, tau_m=plant.tau_m * TAU, tau_z=plant.tau_z * TAU)
    n = int(40.0 / sim.DT)
    rng = np.random.default_rng(11)
    f = np.fft.rfftfreq(n, sim.DT)
    stick = np.fft.irfft(np.fft.rfft(rng.normal(size=(3, n))) * ((f > 1.0) & (f < 8.0)), n)
    stick *= 0.5 / stick.std(axis=1, keepdims=True)
    params = predict(parse_spec(wing_raw), iters=30).tuned["min"]
    _, error, command, gyro = sim.rollout(true, sim.discretize(true), params, np.cumsum(stick, 1) * sim.DT, stick, np.zeros((3, n)), np.zeros((3, n)))
    t = np.arange(n) * sim.DT + 1.0
    throttle = np.where(t < 2.0, 0.0, vehicle.min.hover)
    cols = {"TimeUS": t * 1e6}
    for axis, (des, rate, out) in enumerate(logs._RATE.values()):
        cols |= {des: np.degrees(error[axis] + gyro[axis]), rate: np.degrees(gyro[axis]), out: command[axis]}
    cols |= {"ADes": 0 * t, "A": 0 * t, "AOut": throttle, "AOutSlew": throttle}
    rate_cols = RATE.split(",")
    rate_rows = [(int(cols["TimeUS"][i]), *(float(cols[k][i]) for k in rate_cols[1:])) for i in range(n)]
    # Orthogonal/rotated fixed-wing ATT frame (45 deg pitch in hover + unrelated DesRoll/DesPitch)
    att_cols = ["TimeUS", "DesRoll", "Roll", "DesPitch", "Pitch"]
    att_rows = [(int(t[i] * 1e6), 15.0 * np.sin(0.5 * t[i]), 0.0, 45.0, 45.0) for i in range(0, n, 4)]
    parm_rows = [(1000, b"Q_TAILSIT_ENABLE".ljust(16, b"\0"), 2.0)]
    log_path = tmp_path / "tailsit.bin"
    log_path.write_bytes(
        _pack_message(50, "RATE", "Q" + "f" * (len(rate_cols) - 1), rate_cols, rate_rows)
        + _pack_message(52, "ATT", "Qffff", att_cols, att_rows)
        + _pack_message(51, "PARM", "QNf", ["TimeUS", "Name", "Value"], parm_rows)
    )
    m = calibrate.measure(vehicle, log_path)
    assert m.hover == pytest.approx(vehicle.min.hover, abs=0.01)
    assert m.ka == pytest.approx(KA, rel=0.08)
    assert m.tau == pytest.approx(TAU, rel=0.12)


def test_fstrate_calibration_does_not_overwrite_dt_with_sched_loop_rate(tmp_path):
    """H1: With FSTRATE_ENABLE = 1, SCHED_LOOP_RATE = 400 must not clobber fast plant_dt."""
    d = example("quad10")
    d["controller"] = {"loop_hz": 1000.0, "fast_rate": True, "gyro_rate_hz": 4000.0}
    vehicle = analyze(parse_spec(d))
    dt = vehicle.dt  # 1 ms (1000 Hz)
    plant = tune.axis_plants(vehicle, vehicle.min)
    true = plant.replace(ka=plant.ka * KA, tau_m=plant.tau_m * TAU, tau_z=plant.tau_z * TAU)
    n = int(35.0 / dt)
    f = np.fft.rfftfreq(n, dt)
    stick = np.fft.irfft(np.fft.rfft(np.random.default_rng(13).normal(size=(3, n))) * ((f > 0.5) & (f < 8.0)), n)
    stick *= 0.5 / stick.std(axis=1, keepdims=True)
    params = predict(parse_spec(d), iters=20).tuned["min"]
    _, error, command, gyro = sim.rollout(true, sim.discretize(true, dt), params, np.cumsum(stick, 1) * dt, stick, np.zeros((3, n)), np.zeros((3, n)), dt=dt)
    # Decimate RATE log to 200 Hz while FSTRATE_ENABLE=1 and SCHED_LOOP_RATE=400 in PARM
    step = 5
    t = (np.arange(0, n, step) * dt) + 1.0
    throttle = np.where(t < 2.0, 0.0, vehicle.min.hover)
    cols = {"TimeUS": t * 1e6}
    for axis, (des, rate, out) in enumerate(logs._RATE.values()):
        cols |= {des: np.degrees(error[axis, ::step] + gyro[axis, ::step]), rate: np.degrees(gyro[axis, ::step]), out: command[axis, ::step]}
    cols |= {"ADes": 0 * t, "A": 0 * t, "AOut": throttle, "AOutSlew": throttle}
    rate_cols = RATE.split(",")
    rate_rows = [(int(cols["TimeUS"][i]), *(float(cols[k][i]) for k in rate_cols[1:])) for i in range(len(t))]
    parm_rows = [
        (1000, b"SCHED_LOOP_RATE".ljust(16, b"\0"), 400.0),
        (2000, b"FSTRATE_ENABLE".ljust(16, b"\0"), 1.0),
    ]
    log_path = tmp_path / "fstrate.bin"
    log_path.write_bytes(
        _pack_message(50, "RATE", "Q" + "f" * (len(rate_cols) - 1), rate_cols, rate_rows)
        + _pack_message(51, "PARM", "QNf", ["TimeUS", "Name", "Value"], parm_rows)
    )
    m = calibrate.measure(vehicle, log_path)
    assert not any("SCHED_LOOP_RATE" in w for w in m.warnings)
    assert m.ka == pytest.approx(KA, rel=0.08)
    assert m.tau == pytest.approx(TAU, rel=0.12)


def test_heterogeneous_indexed_calibration_scales_overridden_motor_thrust(tmp_path, monkeypatch):
    """H1: Indexed [[motors]] propulsion overrides without thrust_max_n must also be scaled by calibrate()."""

    raw = example("tricopter_tiltrotor")
    v0 = analyze(parse_spec(raw))
    target_hover = v0.min.hover * 1.15
    monkeypatch.setattr(calibrate, "measure", lambda _v, _log: calibrate.Measured(hover=target_hover, ka=np.ones(3), tau=1.0))
    out, _ = calibrate.calibrate(raw, "unused.bin")
    assert "thrust_max_n" in out["motors"][0]
    v1 = analyze(parse_spec(out))
    assert v1.min.hover == pytest.approx(target_hover, abs=2e-3)


def test_vtol_log_bitmask_sitl_guard_and_app_plain_errors():
    """L1, L3, L4: ArduPlane VTOL LOG_BITMASK bit 20, Sitl non-matrix/surface guard, and app error text / cross margins."""
    import json

    from ardumorph import app, export, sitl

    v_qp = analyze(parse_spec(example("quadplane")))
    assert export.fixed(v_qp)["LOG_BITMASK"] == (65535 | (1 << 20))

    # QuadPlane, Tricopter and single-rotor helicopters are supported by Airframe (tandem helicopters: see test_sitl.py).
    assert sitl.Airframe(v_qp, payload=0.0)._has_actuators
    v_tri = analyze(parse_spec(example("tricopter")))
    assert sitl.Airframe(v_tri, payload=0.0)._has_actuators
    v_heli = analyze(parse_spec(example("heli500")))
    assert sitl.Airframe(v_heli, payload=0.0).heli is not None

    # L4: Plain-English error translation for vtol/controller fields and cross_phase_margin in app.tune()
    bad = example("tiltrotor")
    bad["vtol"]["tilt_mask"] = 3
    err = json.loads(app.call("check", json.dumps([bad])))["error"]
    assert "tilt motor mask" in err.lower() and "vtol.tilt_mask" not in err

    res = app.tune(example("quad10"), first_flight=False, iters=60)
    assert "cross_phase_margin" in res and "cross_gain_margin" in res
    assert "z" in res["motors"][0] and "axis" in res["motors"][0]


def test_esc_telemetry_notch_mode3_preserves_hover_notch():
    """B-4 & N-3.3: Dynamic INS_HNTCH_MODE (2/3/4/5) uses INS_HNTCH_FREQ as tracking floor; calibration keeps hover notch."""
    d = example("quad10")
    d["esc"] = {"telemetry": True}
    vehicle = analyze(parse_spec(d))
    plant = tune.axis_plants(vehicle, vehicle.min)
    for mode in (2.0, 3.0, 4.0, 5.0):
        logged = {"INS_HNTCH_ENABLE": 1.0, "INS_HNTCH_MODE": mode, "INS_HNTCH_FREQ": 0.5 * vehicle.min.hover_hz}
        out_plant, _, warn = calibrate._logged_plant(vehicle, logged, vehicle.min.hover, vehicle.dt)
        assert np.allclose(out_plant.notch_hz, plant.notch_hz)
        assert not any("notch" in w.lower() for w in warn)


def test_low_rate_att_falls_back_to_rate_target(tmp_path):
    """M-3: ATT logged below 25 Hz (e.g. 10 Hz) must not be used as att_des for 0.5-8 Hz system ID."""
    d = example("quad10")
    vehicle = analyze(parse_spec(d))
    hover_log(tmp_path / "base.bin", d, seconds=30.0)
    base_bytes = (tmp_path / "base.bin").read_bytes()
    # Append 10 Hz ATT messages (dt = 0.1 s)
    t_att = np.arange(1.0, 31.0, 0.1)
    att_rows = [(int(ti * 1e6), 5.0 * float(np.sin(ti)), 0.0, 5.0 * float(np.cos(ti)), 0.0) for ti in t_att]
    log_path = tmp_path / "slow_att.bin"
    log_path.write_bytes(base_bytes + _pack_message(52, "ATT", "Qffff", ["TimeUS", "DesRoll", "Roll", "DesPitch", "Pitch"], att_rows))
    _, hover, att_des = calibrate._flight(log_path, use_att=True)
    assert hover == pytest.approx(vehicle.min.hover, abs=0.01)
    assert att_des is None


@pytest.mark.parametrize("cls,yaw_from_torque", [(8, False), (9, True), (10, False)])
def test_non_matrix_vane_tilt_calibration(tmp_path, cls, yaw_from_torque):
    """SingleCopter (8), CoaxCopter (9), and Bicopter (10) calibrate thrust and inertia without fitting motor.tau_s."""
    mass = {"min_kg": 0.7, "max_kg": 0.8} if cls == 8 else {"min_kg": 1.1, "max_kg": 1.3}
    d = {
        "name": f"nm_cal_{cls}",
        "frame": {"class": cls, "type": 0, "size_m": 0.5},
        "mass": mass,
        "motor": {"kv": 1100, "stator_diameter_mm": 22, "stator_height_mm": 16},
        "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
        "battery": {"cells": 4},
    }
    ka_err = np.array([1.2, 0.85, 1.15])
    log_path = tmp_path / f"cls{cls}.bin"
    hover_log(log_path, d, ka=ka_err, tau=1.0)
    out, m = calibrate.calibrate(d, log_path)
    assert m.tau == pytest.approx(1.0)
    assert "tau_s" not in out["motor"]
    assert "thrust_max_n" in out["prop"]
    if yaw_from_torque:
        assert "torque_scale" in out["prop"]
    else:
        assert "torque_scale" not in out["prop"]
    v0 = analyze(parse_spec(d))
    v1 = analyze(parse_spec(out))
    assert v1.min.ka == pytest.approx(v0.min.ka * ka_err, rel=0.06)


def test_tricopter_calibration_puts_yaw_error_in_izz(tmp_path):
    """Tricopter (class 7) fits motor.tau_s from roll/pitch and puts yaw-servo authority error in Izz, not torque_scale."""

    d = example("tricopter")
    ka_err = np.array([1.15, 0.9, 1.25])
    log_path = tmp_path / "tri.bin"
    hover_log(log_path, d, ka=ka_err, tau=1.6, servo_yaw=True)
    out, m = calibrate.calibrate(d, log_path)
    assert m.tau == pytest.approx(1.6, rel=0.12)
    assert "tau_s" in out["motor"]
    assert "torque_scale" not in out["prop"]
    v0 = analyze(parse_spec(d))
    v1 = analyze(parse_spec(out))
    assert v1.min.ka == pytest.approx(v0.min.ka * ka_err, rel=0.06)
    assert m.ka[2] == pytest.approx(ka_err[2], rel=0.03)  # the yaw servo lag stays: the motor lag error is not in the yaw fit


def test_helicopter_calibration_fits_inertia_and_skips_thrust(tmp_path):
    """Helicopters calibrate inertia from roll/pitch/yaw authority and skip thrust_max_n / motor.tau_s."""

    d = example("heli500")
    ka_err = np.array([1.2, 0.85, 1.15])
    log_path = tmp_path / "heli.bin"
    hover_log(log_path, d, ka=ka_err, tau=1.0)
    out, m = calibrate.calibrate(d, log_path)
    assert m.tau == pytest.approx(1.0)
    assert "prop" not in out and "motor" not in out
    assert len(out["mass"]["inertia_kgm2"]) == 3
    v0 = analyze(parse_spec(d))
    v1 = analyze(parse_spec(out))
    assert v1.min.ka == pytest.approx(v0.min.ka * ka_err, rel=0.06)


def test_plane_calibration_rejected():

    d = example("plane")
    with pytest.raises(calibrate.LogError, match="lift rotors or a helicopter"):
        calibrate.calibrate(d, "unused.bin")



def test_calibration_scales_per_motor_time_constants(monkeypatch):

    raw = example("tricopter_tiltrotor")
    raw["motors"][0]["tau_s"] = 0.03
    v0 = analyze(parse_spec(raw))
    monkeypatch.setattr(calibrate, "measure", lambda _v, _log: calibrate.Measured(hover=v0.min.hover, ka=np.ones(3), tau=1.5))
    out, _ = calibrate.calibrate(raw, "unused.bin")
    assert out["motors"][0]["tau_s"] == pytest.approx(0.045)
    # every rotor time constant scales by 1.5, also the rotors without their own tau_s
    v1 = analyze(parse_spec(out))
    assert v1.min.tau_m == pytest.approx(1.5 * v0.min.tau_m, rel=0.02)


def test_yaw_torque_error_calibrates_torque_scale_not_izz(tmp_path):
    from ardumorph import surrogate

    d = example("quad10")
    ka = np.array([1.0, 1.0, 0.72])
    hover_log(tmp_path / "yaw_err.bin", d, ka=ka, tau=1.0)
    out, _ = calibrate.calibrate(d, tmp_path / "yaw_err.bin")
    ixx, iyy, izz = out["mass"]["inertia_kgm2"]
    assert izz <= ixx + iyy
    assert out["prop"]["torque_scale"] != pytest.approx(1.0, abs=0.05)
    v = analyze(parse_spec(out))
    assert v.min.ka == pytest.approx(analyze(parse_spec(d)).min.ka * ka, rel=0.05)
    model = surrogate.load()
    _, outside = surrogate.encode(np.array([v.min.invariants, v.max.invariants]), model["lo"], model["hi"])
    assert not outside.any()


@pytest.mark.parametrize("hover, xy", [(1.0, 1.0), (1.0, 0.7), (1.3, 1.0), (0.85, 0.7)])
def test_a_yaw_response_that_the_log_does_not_show_changes_no_propeller_torque(monkeypatch, hover, xy):
    """Before, a log with "cannot tell" on yaw wrote torque_scale = 0.57 into the specification; a good log of the same vehicle gave 0.89.
    The errors of roll, pitch and thrust must not go into the torque either: Izz follows Ixx and Iyy."""
    d = example("quad10")
    v = analyze(parse_spec(d))
    measured = lambda misfit: calibrate.Measured(hover=v.min.hover * hover, ka=np.array([xy, xy, 0.3]), tau=1.0, misfit=np.array([0.1, 0.35, misfit]))
    monkeypatch.setattr(calibrate, "measure", lambda _v, _log: measured(0.5))
    out, m = calibrate.calibrate(d, "unused.bin")
    assert "torque_scale" not in out["prop"] and any("yaw response" in w for w in m.warnings)
    ratio = np.array(out["mass"]["inertia_kgm2"]) / v.min.inertia
    assert ratio[2] == pytest.approx(math.sqrt(ratio[0] * ratio[1]), rel=0.02)


def test_a_payload_that_the_measured_thrust_does_not_lift_becomes_smaller(monkeypatch):
    """Before, the whole calibration was lost: "the vehicle cannot lift". The hover itself was good."""
    d = example("quad10")
    d["mass"]["max_kg"] = 2.9
    v = analyze(parse_spec(d))
    monkeypatch.setattr(calibrate, "measure", lambda _v, _log: calibrate.Measured(hover=v.min.hover * 1.2, ka=np.ones(3), tau=1.0))
    out, m = calibrate.calibrate(d, "unused.bin")
    assert 1.5 < out["mass"]["max_kg"] < 2.9 and d["mass"]["max_kg"] == 2.9
    v = analyze(parse_spec(out))
    assert 1.2 <= physics.pack_ends(v, v.max).twr_empty < 1.35  # the largest one that still climbs at the end of the pack
    assert "2.9 kg" in m.warnings[-1] and "largest payload" in m.warnings[-1]


def test_a_measured_torque_that_takes_the_last_thrust_lowers_the_payload(monkeypatch):
    """quad10 in the gust plant: the measured thrust lifted the maximum weight, then the measured torque changed the motor speed, and
    the calibration refused its own specification: "hover throttle at 2.10 kg (mass.max_kg) is 0.69"."""
    d = example("quad10")
    v = analyze(parse_spec(d))
    monkeypatch.setattr(calibrate, "measure", lambda _v, _log: calibrate.Measured(hover=v.min.hover * 1.44, ka=np.ones(3), tau=1.0))
    out, m = calibrate.calibrate(d, "unused.bin")
    assert 1.5 < out["mass"]["max_kg"] < d["mass"]["max_kg"]
    assert sum("largest payload" in w for w in m.warnings) == 1 and "2.1 kg" in m.warnings[-1]
    analyze(parse_spec(out))


def test_calibration_rejects_torque_scale_outside_limit(monkeypatch):
    d = example("quad10")
    v0 = analyze(parse_spec(d))
    # roll/pitch at 1.6x (inertia scale 0.625), yaw at 0.6x -> torque_scale ~ 0.375 < 0.5
    monkeypatch.setattr(calibrate, "measure", lambda _v, _log: calibrate.Measured(hover=v0.min.hover, ka=np.array([1.6, 1.6, 0.6]), tau=1.0))
    with pytest.raises(calibrate.LogError, match="propeller torque"):
        calibrate.calibrate(d, "unused.bin")


def test_helicopter_calibration_finds_the_inertia_error(tmp_path):
    """A helicopter's low-frequency rate response is ka / damping, and both scale with 1 / inertia: the fit must scale them
    together. Before, it scaled ka only and found 1.06 for a 1.3 roll error in SITL."""

    d = example("heli500")
    err = np.array([1.3, 0.8, 1.2])
    hover_log(tmp_path / "heli.bin", d, ka=err, tau=1.0)
    out, m = calibrate.calibrate(d, tmp_path / "heli.bin")
    assert m.ka == pytest.approx(err, rel=0.06)
    v0, v1 = analyze(parse_spec(d)), analyze(parse_spec(out))
    assert v1.min.inertia == pytest.approx(v0.min.inertia / err, rel=0.06)



def test_tandem_calibration_corrects_roll_and_yaw_and_keeps_the_pitch(tmp_path):
    """In SITL the pitch fit of a tandem read 1.42 for a correct specification: the pitch stays, and the user gets a message."""
    d = example("heli_tandem")
    hover_log(tmp_path / "heli.bin", d, ka=np.array([1.3, 0.8, 1.2]), tau=1.0)
    out, m = calibrate.calibrate(d, tmp_path / "heli.bin")
    assert m.ka[[0, 2]] == pytest.approx([1.3, 1.2], rel=0.06) and m.ka[1] == 1.0
    assert any("pitch inertia of a tandem" in w for w in m.warnings)
    v0, v1 = analyze(parse_spec(d)), analyze(parse_spec(out))
    assert v1.min.inertia[1] == pytest.approx(v0.min.inertia[1], rel=1e-3)


def test_calibration_uses_the_longest_flight_of_a_log_with_two_flights(tmp_path):
    """A short hop with a payload (the authority is 0.6 of the hover flight), 20 s on the ground, then the calibration hover.
    The calibration must use the calibration hover only, not the time from the first takeoff to the last landing."""
    d = example("quad10")
    vehicle = analyze(parse_spec(d))
    plant = tune.axis_plants(vehicle, vehicle.min)
    params = predict(parse_spec(d), iters=20).tuned["min"]

    def fly(ka, seconds, seed):
        true = plant.replace(ka=plant.ka * ka, tau_m=plant.tau_m * TAU, tau_z=plant.tau_z * TAU)
        n = int(seconds / sim.DT)
        spectrum = np.fft.rfft(np.random.default_rng(seed).normal(size=(3, n)))
        f = np.fft.rfftfreq(n, sim.DT)
        stick = np.fft.irfft(spectrum * ((f > 0.5) & (f < 8)), n)
        stick *= 0.5 / stick.std(axis=1, keepdims=True)
        _, error, command, gyro = sim.rollout(true, sim.discretize(true), params, np.cumsum(stick, 1) * sim.DT, stick, np.zeros((3, n)), np.zeros((3, n)))
        return error, command, gyro, n

    hop, cal = fly(KA * 0.6, 20.0, 2), fly(KA, 40.0, 1)
    ground = int(20.0 / sim.DT)
    n = hop[3] + ground + cal[3]
    t = np.arange(n) * sim.DT + 1.0
    join = lambda a, b: np.concatenate([a, np.zeros(ground), b])
    throttle = join(np.full(hop[3], vehicle.max.hover), np.full(cal[3], vehicle.min.hover))
    columns = {"TimeUS": t * 1e6}
    for axis, (des, rate, out) in enumerate(logs._RATE.values()):
        columns |= {des: np.degrees(join(hop[0][axis] + hop[2][axis], cal[0][axis] + cal[2][axis])),
                    rate: np.degrees(join(hop[2][axis], cal[2][axis])), out: join(hop[1][axis], cal[1][axis])}
    columns |= {"ADes": 0 * t, "A": 0 * t, "AOut": throttle, "AOutSlew": throttle}
    write_log(tmp_path / "two.bin", {k: columns[k] for k in RATE.split(",")})
    _, m = calibrate.calibrate(d, tmp_path / "two.bin")
    assert m.hover == pytest.approx(vehicle.min.hover, abs=0.01)
    assert m.ka == pytest.approx(KA, rel=0.05)


@pytest.mark.parametrize(("name", "use_att"), [("quadplane", True), ("tiltrotor", True), ("wing45", False), ("quad10", True)])
def test_the_attitude_target_is_used_on_vehicles_that_hover_level(monkeypatch, name, use_att):
    """A QuadPlane or a tiltrotor hovers level, so ATT is in the hover frame: the tilt filter and the pilot angle target
    apply. Only a tailsitter hovers in another frame. Before, every vehicle with a wing lost the ATT path."""

    d = example(f"{name}")
    seen = []

    def stop(log, use_att=True, loop_hz=400.0):
        seen.append(use_att)
        raise calibrate.LogError("stop")

    monkeypatch.setattr(calibrate.logs, "read_params", lambda log: {})
    monkeypatch.setattr(calibrate, "_flight", stop)
    with pytest.raises(calibrate.LogError, match="stop"):
        calibrate.measure(analyze(parse_spec(d)), "unused.bin")
    assert seen == [use_att]


@pytest.mark.parametrize(("damping", "windy"), [((0.5, 1.1, 0.0), False), ((11.5, 4.6, 0.0), True)], ids=["calm", "5 m/s"])
def test_the_air_on_the_rotors_and_the_wings_does_not_hide_the_motor_lag(tmp_path, damping, windy):
    """The air damps the motion of a vehicle with a wing in hover, and more in wind. The fit took this for a fast motor: SITL gave
    0.52 to 0.78 of the true lag in calm air, and the calibration refused the tiltrotor example."""
    d, path = example("tiltrotor"), tmp_path / "hover.bin"
    hover_log(path, d, servo_yaw=True, ka=np.ones(3), tau=1.0, damping=damping)
    m = calibrate.measure(analyze(parse_spec(d)), path)
    assert m.tau == pytest.approx(1.0, abs=0.08) and m.ka[:2] == pytest.approx([1.0, 1.0], abs=0.08)
    assert any("less wind" in w for w in m.warnings) == windy


@pytest.mark.filterwarnings("ignore:invalid value")  # the response of an axis with no movement at all is 0 / nan
def test_a_hover_without_yaw_movement_still_calibrates_the_other_axes(tmp_path):
    """A VTOL turns slowly in hover: 2 of 11 SITL hovers had no clear yaw movement, and the calibration refused the log."""
    d, path = example("quad10"), tmp_path / "hover.bin"
    hover_log(path, d, yaw=0.0)
    out, m = calibrate.calibrate(d, path)
    assert m.ka[:2] == pytest.approx(KA[:2], rel=0.08) and m.tau == pytest.approx(TAU, rel=0.12)
    assert m.ka[2] == 1.0 and any("yaw response" in w and "yaw stick" in w for w in m.warnings)


def test_the_hover_trim_shows_a_cg_that_is_not_on_the_centre_line(tmp_path):
    """In a level hover the CG is at the centre of the thrust. In cruise, only the torque of the propellers controls the roll of a
    motors-only tailsitter: in SITL, the tandem example with its CG 18 mm to the left hovered well, then rolled over in cruise."""
    d, path = example("tandem"), tmp_path / "hover.bin"
    hover_log(path, d, ka=np.ones(3), tau=1.0)
    out, m = calibrate.calibrate(d, path)
    assert np.abs(m.balance).max() < 2e-3 and not any("centre line" in w for w in m.warnings)
    hover_log(path, d, ka=np.ones(3), tau=1.0, trim=(0.03, 0.0, 0.0))  # a constant roll to the right: the CG is on the left
    out, m = calibrate.calibrate(d, path)
    assert m.balance[1] < -7e-3 and abs(m.balance[0]) < 2e-3
    warning = next(w for w in m.warnings if "centre line" in w)
    assert "to the left of the centre line" in warning and "to the right" in warning


def test_the_balance_includes_the_cg_trim_of_the_script(tmp_path):
    """A frame without an ArduPilot matrix (no [frame]) has the CG trim of the script: it moves the CG error from the roll output into the
    throttle factors, so the roll output alone shows a CG on the centre line."""
    d, path = example("tandem"), tmp_path / "hover.bin"
    del d["frame"]
    vehicle = analyze(parse_spec(d))
    hover_log(path, d, ka=np.ones(3), tau=1.0, trim=(0.03, 0.0, 0.0))
    untrimmed = calibrate.measure(vehicle, path).balance
    assert untrimmed[1] < -7e-3
    hover_log(path, d, ka=np.ones(3), tau=1.0)
    rows = [(int(t * 1e6), 0.03 / (2 * vehicle.min.hover), 0.0) for t in np.arange(1.0, 41.0, 0.1)]
    path.write_bytes(path.read_bytes() + _pack_message(61, "AMRF", "Qff", ["TimeUS", "CgR", "CgP"], rows))
    out, m = calibrate.calibrate(d, path)
    assert m.balance == pytest.approx(untrimmed, abs=2e-3) and any("centre line" in w for w in m.warnings)


def test_the_balance_warning_is_about_the_centre_line_not_the_cg_of_the_specification(tmp_path):
    """The side limit is from the centre line. A specification with its battery to one side has its own CG error."""
    d, path = example("wing45"), tmp_path / "hover.bin"
    mass = parse_spec(d).battery_mass
    d["battery"]["position_m"] = [*parse_spec(d).battery_position[:1], -0.010 * d["mass"]["min_kg"] / mass, *parse_spec(d).battery_position[2:]]
    vehicle = analyze(parse_spec(d))
    assert vehicle.min.cg[1] == pytest.approx(-0.010, abs=1e-4)
    hover_log(path, d, ka=np.ones(3), tau=1.0)  # equal outputs on the left and the right: the true CG is on the centre line
    _, m = calibrate.calibrate(d, path)
    assert m.balance[1] == pytest.approx(0.010, abs=2e-3) and not any("centre line" in w for w in m.warnings)
    arms = np.array([r.position[1] for r in vehicle.spec.rotors])
    roll = -0.010 * vehicle.min.hover * len(arms) / (vehicle.factors[:, 0] @ arms)  # the true CG is where the specification says
    hover_log(path, d, ka=np.ones(3), tau=1.0, trim=(roll, 0.0, 0.0))
    _, m = calibrate.calibrate(d, path)
    assert abs(m.balance[1]) < 2e-3 and any("mm to the left of the centre line" in w and "to the right, and" in w for w in m.warnings)


def test_the_balance_is_the_centre_of_the_thrust_not_of_the_motor_outputs():
    """Two strong motors in front and two weak ones behind: equal thrust needs a lower output in front."""
    d = example("quad10")
    d.pop("frame", None)
    d["motors"] = [m | {"thrust_max_n": 14.0 if m["position_m"][0] > 0 else 9.0} for m in d["motors"]]
    vehicle = analyze(parse_spec(d))
    arms = np.array([r.position[0] for r in vehicle.spec.rotors]) - vehicle.min.cg[0]
    low, high = -0.3, 0.3  # the pitch output of a level hover: the thrust moment about the CG is zero
    for _ in range(40):
        pitch = 0.5 * (low + high)
        x = vehicle.demand(np.array([0.0, pitch, 0.0]), vehicle.min.hover)
        moment = arms @ np.array([p.thrust(d) for p, d in zip(vehicle.props, x)])
        low, high = (pitch, high) if moment < 0 else (low, pitch)
    outputs = zip((fields[2] for fields in logs._RATE.values()), (0.0, pitch, 0.0))
    flight = {name: np.full(9, value) for name, value in outputs} | {"AOut": np.full(9, vehicle.min.hover), "t": np.arange(9.0)}
    assert calibrate._balance(vehicle, flight, vehicle.min.hover, None) == pytest.approx([0.0, 0.0], abs=1e-3)


def test_calibration_of_a_tailsitter_without_a_level_trim_does_not_stop_in_the_balance_check(tmp_path, monkeypatch):
    from ardumorph.spec import SpecError

    d, path = example("tandem"), tmp_path / "hover.bin"
    hover_log(path, d, ka=np.ones(3), tau=1.0)

    def no_trim(_vehicle):
        raise SpecError("no level trim")

    monkeypatch.setattr(calibrate, "side_limit", no_trim)
    calibrate.calibrate(d, path)  # the tune gives this error


def test_a_slow_controller_loop_may_log_below_90_hz(tmp_path):
    d = example("quad10")
    d["controller"] = {"loop_hz": 50}
    hover_log(tmp_path / "fast.bin", d)
    rate = logs.read(tmp_path / "fast.bin", ("RATE",))["RATE"]
    step = int(round(1 / (np.median(np.diff(rate["t"])) * 50)))
    columns = {"TimeUS": rate["t"][::step] * 1e6} | {name: rate[name][::step] for name in RATE.split(",")[1:]}
    write_log(tmp_path / "slow.bin", columns)
    out, _ = calibrate.calibrate(d, tmp_path / "slow.bin")  # LogError: "only 50 samples each second" before the fix
    assert out["controller"]["loop_hz"] == 50
    with pytest.raises(calibrate.LogError, match="samples each second"):
        calibrate.calibrate(example("quad10"), tmp_path / "slow.bin")  # the same log is too slow for a 400 Hz loop


def test_a_spec_with_a_tau_s_on_every_motor_is_calibrated_for_the_sport_profile(monkeypatch):
    raw = example("quad10")
    raw["motors"] = [m | {"tau_s": 0.03} for m in raw["motors"]]
    v0 = analyze(parse_spec(raw))
    monkeypatch.setattr(calibrate, "measure", lambda _v, _log: calibrate.Measured(hover=v0.min.hover, ka=np.ones(3), tau=1.5))
    out, _ = calibrate.calibrate(raw, "unused.bin")
    assert all(m["tau_s"] == pytest.approx(0.045) for m in out["motors"])
    predict(parse_spec(out), iters=20, profile="sport")  # ValueError: the sport profile needs a calibrated specification


def test_a_steady_hover_lean_above_5_degrees_still_gives_the_hover_throttle(tmp_path):
    """A constant lean (steady wind or CG trim) makes the 20th percentile of the tilt equal to its minimum: the strict
    test left no sample and the hover throttle was NaN."""
    d = example("quad10")
    hover_log(tmp_path / "base.bin", d, seconds=30.0)
    t_att = np.arange(1.0, 31.0, 0.01)
    att_rows = [(int(ti * 1e6), 0.0, 6.0, 0.0, 0.0) for ti in t_att]
    log_path = tmp_path / "lean.bin"
    log_path.write_bytes((tmp_path / "base.bin").read_bytes() + _pack_message(52, "ATT", "Qffff", ["TimeUS", "DesRoll", "Roll", "DesPitch", "Pitch"], att_rows))
    _, hover, _ = calibrate._flight(log_path, use_att=True)
    assert hover == pytest.approx(analyze(parse_spec(d)).min.hover, abs=0.01)


def test_a_canted_frame_calibrates_the_yaw_error_in_izz_not_in_torque_scale(tmp_path):
    """A V-tail quad makes about 90 percent of its yaw moment with canted thrust: prop.torque_scale must stay 1."""
    d = example("quad5")
    d["frame"] |= {"type": 4, "size_m": 0.45}
    d.pop("motors")
    hover_log(tmp_path / "vtail.bin", d, ka=np.array([1.0, 1.0, 1.15]), tau=1.0)  # Izz 13 percent below the model
    out, _ = calibrate.calibrate(d, tmp_path / "vtail.bin")
    assert out.get("prop", {}).get("torque_scale", 1.0) == pytest.approx(1.0, abs=0.02)
    assert analyze(parse_spec(out)).min.ka[2] == pytest.approx(1.15 * analyze(parse_spec(d)).min.ka[2], rel=0.05)


def _add_bat(path, resistance, steady=False, seed=3, nan_every=0):
    """BAT rows at 10 Hz after the RATE rows: a pack with a drifting open-circuit voltage, the sag R I and sensor noise.
    steady: a hover with no current variation."""
    rng = np.random.default_rng(seed)
    t = np.arange(0.0, 41.0, 0.1)
    current = 20.0 + (0.05 * rng.normal(size=len(t)) if steady else 4 * np.sin(2 * np.pi * 0.7 * t) + 3 * np.sin(2 * np.pi * 1.9 * t + 1) + 0.3 * rng.normal(size=len(t)))
    volt = 16.0 - 0.01 * t - resistance * current + 0.02 * rng.normal(size=len(t))  # 0.01 V/s: the pack drains while it hovers
    if nan_every:
        current[::nan_every] = np.nan
    rows = [(int(a * 1e6), 0, v, v + 0.1, i) for a, v, i in zip(t, volt, current)]
    path.write_bytes(path.read_bytes() + _pack_message(51, "BAT", "QBfff", ["TimeUS", "Inst", "Volt", "VoltR", "Curr"], rows))


def test_calibration_finds_the_battery_resistance(tmp_path):
    """Volt against Curr with a time trend: the drift of the open-circuit voltage does not bias the slope."""
    d = example("quad10")
    hover_log(tmp_path / "hover.bin", d)
    _add_bat(tmp_path / "hover.bin", 0.012)
    out, m = calibrate.calibrate(d, tmp_path / "hover.bin")
    assert m.battery_ohm == pytest.approx(0.012, rel=0.15)
    assert out["battery"]["resistance_mohm"] == pytest.approx(12.0, rel=0.15)


def test_a_steady_hover_does_not_identify_the_battery_resistance(tmp_path):
    d = example("quad10")
    hover_log(tmp_path / "hover.bin", d)
    _add_bat(tmp_path / "hover.bin", 0.012, steady=True)
    out, m = calibrate.calibrate(d, tmp_path / "hover.bin")
    assert m.battery_ohm is None and "resistance_mohm" not in out["battery"]


def test_a_log_without_battery_rows_changes_nothing_about_the_battery(tmp_path):
    d = example("quad10")
    hover_log(tmp_path / "hover.bin", d)
    out, m = calibrate.calibrate(d, tmp_path / "hover.bin")
    assert m.battery_ohm is None and out["battery"] == d["battery"]


def test_a_resistance_that_the_user_gave_stays_and_the_measured_one_is_reported(tmp_path, capsys):
    from ardumorph import cli, spec

    d = example("quad10")
    d["battery"]["resistance_mohm"] = 30.0
    hover_log(tmp_path / "hover.bin", d)
    _add_bat(tmp_path / "hover.bin", 0.012)
    out, m = calibrate.calibrate(d, tmp_path / "hover.bin")
    assert out["battery"]["resistance_mohm"] == 30.0 and m.battery_ohm == pytest.approx(0.012, rel=0.15)
    (tmp_path / "in.toml").write_text(spec.to_toml(d), encoding="utf-8")
    cli.main(["calibrate", str(tmp_path / "in.toml"), str(tmp_path / "hover.bin"), "-o", str(tmp_path / "new.toml")])
    assert "battery resistance 12" in capsys.readouterr().out
    assert tomllib.loads((tmp_path / "new.toml").read_text())["battery"]["resistance_mohm"] == 30.0


def test_the_battery_resistance_changes_the_report_and_not_the_gains():
    d = example("quad10")
    low, high = (predict(parse_spec(d | {"battery": d["battery"] | {"resistance_mohm": r}}), iters=20) for r in (5.0, 40.0))
    assert low.values == high.values and low.report != high.report


@pytest.mark.parametrize("bat_ok", [True, False])
def test_battery_samples_that_are_not_numbers_are_left_out(tmp_path, bat_ok):
    """The firmware logs BAT.Curr = NaN without a current sensor. A few such samples must not hide the resistance, and a log with
    only such samples (a voltage-only monitor) gives no resistance and no error."""
    d = example("quad10")
    hover_log(tmp_path / "hover.bin", d)
    _add_bat(tmp_path / "hover.bin", 0.012, nan_every=20 if bat_ok else 1)
    m = calibrate.calibrate(d, tmp_path / "hover.bin")[1]
    assert m.battery_ohm == (pytest.approx(0.012, rel=0.15) if bat_ok else None)


def test_a_helicopter_without_a_battery_table_ignores_the_battery_rows(monkeypatch):
    """[battery] is optional for a helicopter and its model does not use it. Before: KeyError 'battery' after the fit."""
    d = example("heli500")
    assert "battery" not in d
    v = analyze(parse_spec(d))
    monkeypatch.setattr(calibrate, "measure", lambda _v, _log: calibrate.Measured(hover=v.min.hover, ka=np.ones(3), tau=1.0, battery_ohm=0.012))
    out, _ = calibrate.calibrate(d, "unused.bin")
    assert "battery" not in out


def test_a_calibration_flight_at_the_site_does_not_count_the_site_twice(monkeypatch):
    """A log of a vehicle that agrees with the specification, flown at 2000 m. Before, the thin air went into prop.thrust_max_n and the
    inertia, and the site warning then took it off the gains a second time."""
    from ardumorph import physics

    d = {**example("quad10"), "site": {"altitude_m": 2000}}
    v = analyze(parse_spec(d))
    air = physics.at_site(v)
    ka = air.min.ka / v.min.ka * physics.density_correction(v.spec)
    monkeypatch.setattr(calibrate, "measure", lambda vehicle, log: calibrate.Measured(air.min.learned_hover, ka, 1.0, (), None))
    out, _ = calibrate.calibrate(d, "x.bin")
    after = analyze(parse_spec(out))
    assert out["prop"]["thrust_max_n"] == pytest.approx(v.prop.k_t * v.prop.omega(1.0) ** 2, rel=0.005)
    assert after.min.ka == pytest.approx(v.min.ka, rel=0.01)


def test_the_yaw_of_a_tailsitter_comes_from_its_elevons():
    """In the propeller wash the elevons give two thirds of the hover yaw. The yaw error of the log then goes to Izz, not to the propeller torque."""
    from ardumorph import calibrate

    biplane = example("tailsitter")
    motors = {k: x for k, x in biplane.items() if k not in ("surfaces", "vtol")}
    assert not calibrate._yaw_from_motor_torque(analyze(parse_spec(biplane)))
    assert calibrate._yaw_from_motor_torque(analyze(parse_spec(motors)))


def test_a_forgotten_payload_and_the_log_of_another_vehicle_give_a_warning(tmp_path):
    """A hover with 0.5 kg more than mass.min_kg gave a thrust 0.69 times too low and gains that were too high, with no message about the weight."""
    d = example("quad10")
    heavy = d | {"mass": d["mass"] | {"min_kg": 1.45}}
    hover_log(tmp_path / "heavy.bin", heavy, ka=np.ones(3), tau=1.0)
    assert any("Was the payload off?" in w for w in calibrate.calibrate(d, tmp_path / "heavy.bin")[1].warnings)
    hover_log(tmp_path / "right.bin", d, ka=np.ones(3), tau=1.0)
    assert not any("payload" in w for w in calibrate.calibrate(d, tmp_path / "right.bin")[1].warnings)
    v = analyze(parse_spec(d))
    logged = {"FRAME_CLASS": 2.0, "FRAME_TYPE": 1.0, "MOT_BAT_VOLT_MAX": 25.2}
    texts = calibrate._logged_plant(v, logged, v.min.hover, 1 / 400)[2]
    assert sum("FRAME_CLASS" in w or "battery.cells" in w for w in texts) == 2
    assert calibrate._logged_plant(v, {"FRAME_CLASS": 1.0, "FRAME_TYPE": 1.0, "MOT_BAT_VOLT_MAX": 16.8}, v.min.hover, 1 / 400)[2] == ()


@pytest.mark.parametrize("name,hover,scale", [("quad5", 0.036, 1.44), ("quad5", 0.045, 1.30), ("quad5", 0.06, 1.12)])
def test_the_thrust_scale_is_correct_at_a_low_hover_throttle(monkeypatch, name, hover, scale):
    """The thrust curve does not go through zero at a low throttle. The earlier repeated correction did not converge there: 0.80 in place of 1.30."""
    d = example(name)
    d["mass"]["max_kg"] = d["mass"]["min_kg"]
    v = analyze(parse_spec(d))
    monkeypatch.setattr(calibrate, "measure", lambda *_: calibrate.Measured(hover, np.ones(3), 1.0))
    out, _ = calibrate.calibrate(d, None)
    assert out["prop"]["thrust_max_n"] / (v.prop.k_t * v.prop.omega(1.0) ** 2) == pytest.approx(scale, abs=0.015)
    assert out["calibrated"] is True  # the app then knows that the inertia and the thrust are from a flight


def _params(path, rows):
    """PARM rows (time in s, name, value) at the end of a log."""
    path.write_bytes(path.read_bytes() + _pack_message(52, "PARM", "QNf", ["TimeUS", "Name", "Value"], [(int(t * 1e6), n.encode().ljust(16, b"\0"), v) for t, n, v in rows]))


def test_a_flight_without_voltage_compensation_or_with_another_thrust_curve_gives_a_warning(tmp_path):
    """MOT_BAT_VOLT_MAX is 0 in a new ArduPilot: the throttle of the log is then that of the pack voltage, not of the full pack."""
    d = example("quad10")
    v = analyze(parse_spec(d))
    log = tmp_path / "a.bin"
    hover_log(log, d)
    base = log.read_bytes()
    good = [(1.0, "BATT_MONITOR", 4), (1.0, "MOT_BAT_VOLT_MAX", 16.8), (1.0, "MOT_THST_EXPO", v.prop.expo)]

    def texts(*rows):
        log.write_bytes(base)
        _params(log, [*good, *rows])
        return " ".join(calibrate.measure(v, log).warnings)

    assert "compensation" not in texts() and "MOT_THST_EXPO" not in texts()
    assert "voltage compensation was off" in texts((1.1, "BATT_MONITOR", 0))
    assert "voltage compensation was off" in texts((1.1, "MOT_BAT_VOLT_MAX", 0))
    assert "MOT_THST_EXPO" in texts((1.1, "MOT_THST_EXPO", v.prop.expo - 0.2))
    assert "MOT_SPIN_MIN" in texts((1.1, "MOT_SPIN_MIN", 0.02))
    assert "voltage compensation was off" not in texts((60.0, "BATT_MONITOR", 0))  # after the landing


def gusty_log(path, d, seed, gust=1.0, stick_deg=10.0, att_hz=400, large_deg=0.0):
    """The pilot moves one stick at a time for 8 s in a hover of 40 s, as docs/flight-test.md says, and gusts turn the vehicle all the time (rad/s^2 RMS).
    The log has the pilot target (ATT.DesRoll and DesPitch), as in ALT_HOLD. The vehicle is that of the specification times KA and TAU."""
    vehicle = analyze(parse_spec(d))
    plant = tune.axis_plants(vehicle, vehicle.min)
    true = plant.replace(ka=plant.ka * KA, tau_m=plant.tau_m * TAU, tau_z=plant.tau_z * TAU)
    n, rng = int(40 / sim.DT), np.random.default_rng(seed)
    t, f = np.arange(n) * sim.DT, np.fft.rfftfreq(n, sim.DT)

    def band(low, high):
        x = np.fft.irfft(np.fft.rfft(rng.normal(size=(3, n))) * ((f > low) & (f < high)) / np.maximum(f, low), n)
        return x / x.std(axis=1, keepdims=True)

    turns = np.stack([(t > start) & (t < start + 8) for start in (4, 16, 28)])
    angle = np.radians(stick_deg) * band(0.5, 6.0) * turns
    angle[:2] += np.radians(large_deg) * np.clip(1 - np.abs(t - 37) / 0.5, 0, 1)  # one large roll and pitch movement, 1 s before the landing
    params = predict(parse_spec(d), iters=20).tuned["min"]
    angle_error, error, command, gyro = sim.rollout(true, sim.discretize(true), params, angle, np.gradient(angle, sim.DT, axis=1), gust * band(0.2, 5.0), np.zeros((3, n)))
    deg, columns = np.degrees, {"TimeUS": (t + 1) * 1e6}
    for axis, (des, rate, out) in enumerate(logs._RATE.values()):
        columns |= {des: deg(error[axis] + gyro[axis]), rate: deg(gyro[axis]), out: command[axis]}
    throttle = np.where(t < 1.0, 0.0, vehicle.min.hover)
    columns |= {"ADes": 0 * t, "A": 0 * t, "AOut": throttle, "AOutSlew": throttle}
    write_log(path, {k: columns[k] for k in RATE.split(",")})
    flown = deg(angle - angle_error)
    rows = [(int((s + 1) * 1e6), *map(float, x)) for s, *x in zip(t, deg(angle[0]), flown[0], deg(angle[1]), flown[1], deg(angle[2]), flown[2])]
    path.write_bytes(path.read_bytes() + _pack_message(52, "ATT", "Qffffff", ["TimeUS", "DesRoll", "Roll", "DesPitch", "Pitch", "DesYaw", "Yaw"], rows[::400 // att_hz]))


@pytest.mark.parametrize("seed", [1, 3])
def test_strong_gusts_between_the_stick_movements_do_not_change_the_calibration(tmp_path, seed):
    """With ATT at 10 Hz the reference is the rate target, and that has the answer of the angle controller to the wind. In the part of the hover
    where the stick of an axis does not move, the log has only that: here it gave an authority of 0.75 to 0.79 times the true one."""
    d, path = example("quad10"), tmp_path / "hover.bin"
    gusty_log(path, d, seed, gust=20.0, att_hz=10)
    m = calibrate.measure(analyze(parse_spec(d)), path)
    assert m.ka[:2] / KA[:2] == pytest.approx([1.0, 1.0], abs=0.17) and m.tau / TAU == pytest.approx(1.0, abs=0.17)


@pytest.mark.parametrize("att_hz", [400, 10])
def test_one_large_stick_movement_does_not_hide_the_others(tmp_path, att_hz):
    """Gentle stick movements, and one large movement before the landing. Only the large one is above STICK_SHARE of the largest: with that part
    alone, the calibration refused a log in almost calm air and named the wind."""
    d, path = example("quad10"), tmp_path / "hover.bin"
    gusty_log(path, d, 1, stick_deg=5.0, att_hz=att_hz, large_deg=45.0)
    m = calibrate.measure(analyze(parse_spec(d)), path)
    assert m.ka[:2] / KA[:2] == pytest.approx([1.0, 1.0], abs=0.05) and m.tau / TAU == pytest.approx(1.0, abs=0.05)


def test_the_response_of_an_axis_comes_from_the_part_with_its_stick_movement():
    dt, target = 0.01, np.zeros(4000)
    target[1000:1500] = 10 * np.sin(np.arange(500) * 0.1)
    target += 0.5 * np.sin(np.arange(4000) * 0.03)  # the wind, through the angle controller
    part = calibrate._stick_time(target, dt)
    margin = int(calibrate.STICK_MARGIN / dt)
    assert part.start == pytest.approx(1000 - margin, abs=10) and part.stop == pytest.approx(1500 + margin, abs=30)


@pytest.mark.parametrize("att_hz", [400, 10])
def test_wind_that_hides_the_stick_movement_is_not_a_missing_stick_movement(tmp_path, att_hz):
    """Before, the message for a pilot who moved the stick was: not sufficient roll movement. More stick movement does not remove the wind."""
    d, path = example("quad10"), tmp_path / "hover.bin"
    gusty_log(path, d, 1, gust=60.0, stick_deg=4.0, att_hz=att_hz)
    with pytest.raises(calibrate.LogError, match="the stick moved, but the wind hides the response"):
        calibrate.calibrate(d, path)
