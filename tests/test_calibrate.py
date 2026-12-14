"""Calibration from a dataflash log of a simulated hover with known errors in the specification."""

import struct
import tomllib

import numpy as np
import pytest

from ardumorph import calibrate, logs, sim, tune
from ardumorph.physics import analyze
from ardumorph.predict import predict
from ardumorph.spec import parse_spec

from test_predict import SPEC

RATE = "TimeUS,RDes,R,ROut,PDes,P,POut,YDes,Y,YOut,ADes,A,AOut,AOutSlew"
KA, TAU = np.array([1.25, 0.8, 1.1]), 1.5  # the true vehicle over the specification


def write_log(path, columns: dict, name="RATE", number=50):
    """A dataflash file with one message type of float columns. columns: TimeUS and the other columns of `name`, in order."""
    fmt = "Q" + "f" * (len(columns) - 1)
    row = struct.Struct("<" + fmt)
    head = struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, number, 3 + row.size, name.encode(), fmt.encode(), ",".join(columns).encode())
    rows = np.column_stack(list(columns.values()))
    path.write_bytes(head + b"".join(b"\xa3\x95" + bytes([number]) + row.pack(int(r[0]), *r[1:]) for r in rows))


def hover_log(path, d, seconds=40.0):
    """Hover with random stick movement on all axes, flown by the model of the true vehicle."""
    vehicle = analyze(parse_spec(d))
    plant = tune.axis_plants(vehicle, vehicle.min)
    true = plant.replace(ka=plant.ka * KA, tau_m=plant.tau_m * TAU, tau_z=plant.tau_z * TAU)
    n = int(seconds / sim.DT)
    spectrum = np.fft.rfft(np.random.default_rng(1).normal(size=(3, n)))
    f = np.fft.rfftfreq(n, sim.DT)
    stick = np.fft.irfft(spectrum * ((f > 0.5) & (f < 8)), n)
    stick *= 0.5 / stick.std(axis=1, keepdims=True)  # rad/s
    params = predict(parse_spec(d), iters=20).tuned["min"]
    _, error, command, gyro = sim.rollout(true, sim.discretize(true), params, np.cumsum(stick, 1) * sim.DT, stick, np.zeros((3, n)), np.zeros((3, n)))
    t = np.arange(n) * sim.DT + 1.0
    throttle = np.where(t < 2.0, 0.0, vehicle.min.hover)
    deg = np.degrees
    columns = {"TimeUS": t * 1e6}
    for axis, (des, rate, out) in enumerate(logs._RATE.values()):
        columns |= {des: deg(error[axis] + gyro[axis]), rate: deg(gyro[axis]), out: command[axis]}
    columns |= {"ADes": 0 * t, "A": 0 * t, "AOut": throttle, "AOutSlew": throttle}
    write_log(path, {k: columns[k] for k in RATE.split(",")})


def test_the_log_reader_reads_what_was_written(tmp_path):
    t = np.arange(5) * 0.0025
    write_log(tmp_path / "a.bin", {"TimeUS": t * 1e6, "RDes": t + 1, "R": -t})
    out = logs.read(tmp_path / "a.bin", ("RATE",))["RATE"]
    assert np.allclose(out["t"], t) and np.allclose(out["RDes"], t + 1) and np.allclose(out["R"], -t)


def test_calibration_finds_the_errors_of_the_specification(tmp_path):
    d = tomllib.loads(SPEC.read_text())
    hover_log(tmp_path / "hover.bin", d)
    out, m = calibrate.calibrate(d, tmp_path / "hover.bin")
    assert m.ka == pytest.approx(KA, rel=0.05)
    assert m.tau == pytest.approx(TAU, rel=0.1)
    assert m.hover == pytest.approx(analyze(parse_spec(d)).min.hover)
    # the calibrated specification has the measured authority
    assert analyze(parse_spec(out)).min.ka == pytest.approx(analyze(parse_spec(d)).min.ka * KA, rel=0.05)


def test_a_log_without_flight_gives_a_clear_error(tmp_path):
    t = np.arange(100) * 0.0025
    write_log(tmp_path / "ground.bin", {k: t * 1e6 if k == "TimeUS" else 0 * t for k in RATE.split(",")})
    with pytest.raises(calibrate.LogError, match="no flight"):
        calibrate.calibrate(tomllib.loads(SPEC.read_text()), tmp_path / "ground.bin")


def test_the_calibrate_command_writes_the_calibrated_specification(tmp_path, capsys):
    from ardumorph import cli

    hover_log(tmp_path / "hover.bin", tomllib.loads(SPEC.read_text()))
    cli.main(["calibrate", str(SPEC), str(tmp_path / "hover.bin"), "-o", str(tmp_path / "new.toml")])
    new = tomllib.loads((tmp_path / "new.toml").read_text())
    assert new["motor"]["tau_s"] > 0 and len(new["mass"]["inertia_kgm2"]) == 3
    assert "Make the final tune" in capsys.readouterr().out


def test_calibration_ignores_long_ground_idle(tmp_path):
    d = tomllib.loads(SPEC.read_text())
    vehicle = analyze(parse_spec(d))
    plant = tune.axis_plants(vehicle, vehicle.min)
    true = plant.replace(ka=plant.ka * KA, tau_m=plant.tau_m * TAU, tau_z=plant.tau_z * TAU)
    idle_s, hover_s = 35.0, 25.0
    n_idle, n_hover = int(idle_s / sim.DT), int(hover_s / sim.DT)
    n = n_idle + n_hover
    spectrum = np.fft.rfft(np.random.default_rng(1).normal(size=(3, n_hover)))
    f = np.fft.rfftfreq(n_hover, sim.DT)
    stick = np.fft.irfft(spectrum * ((f > 0.5) & (f < 8)), n_hover)
    stick *= 0.5 / stick.std(axis=1, keepdims=True)
    params = predict(parse_spec(d), iters=20).tuned["min"]
    _, error, command, gyro = sim.rollout(true, sim.discretize(true), params, np.cumsum(stick, 1) * sim.DT, stick, np.zeros((3, n_hover)), np.zeros((3, n_hover)))
    t = np.arange(n) * sim.DT + 1.0
    throttle = np.concatenate([np.full(n_idle, 0.08), np.full(n_hover, vehicle.min.hover)])  # armed idle > 0.05 for longer than the flight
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
    d = tomllib.loads(SPEC.read_text())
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
    d = tomllib.loads(SPEC.read_text())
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

