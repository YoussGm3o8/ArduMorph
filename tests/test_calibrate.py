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
