"""The test flight measures a known loop correctly: the chirp design and the estimator together, in gyro noise and a gust."""

import math
from pathlib import Path

import numpy as np
import pytest
from conftest import example

from ardumorph import logs, sim, tune, validate
from ardumorph.physics import analyze
from ardumorph.predict import predict
from ardumorph.spec import parse_spec

DT = tune.DT
GUST_TIME = 0.5  # s: correlation time of the gust torque of sitl.Rough


def flight(plant, params, gust_accel, band, magnitude, seconds, seed):
    """Fly one axis [1] in time: rate PID and angle P against a SYSID mixer chirp, a gust and gyro noise. gust_accel: rad/s^2 RMS. Returns AxisData."""
    f_start, f_stop = band
    n, rng = int(seconds / DT), np.random.default_rng(seed)
    t = np.arange(n) * DT
    ratio = math.log(f_stop / f_start)
    fade = np.clip(np.minimum(t / 2.0, (seconds - t) / 1.0), 0, 1)
    hold = 2 / f_start  # s: the firmware (AP_Math chirp) stays at the start frequency for two cycles, then it sweeps
    sweep = (seconds - hold) / ratio
    phase = np.where(t < hold, t - hold, sweep * (np.exp(np.maximum(t - hold, 0) / sweep) - 1))
    chirp = magnitude * fade * np.sin(2 * math.pi * f_start * phase)
    decay = math.exp(-DT / GUST_TIME)
    kick, noise = math.sqrt(1 - decay**2) * rng.normal(size=n), 0.03 * rng.normal(size=n)
    gust = 0.0
    d = sim.discretize(plant)
    a, old, new, steps = d.a[0], d.b_old[0], d.b_new[0], int(d.steps[0])
    kp, ki, kd, fltd, flte, angle_p = params[0, :6]
    f_t, f_e, f_d = (float(np.asarray(sim.alpha(np.array([hz])))[0]) if hz > 0 else 1.0 for hz in (plant.fltt_hz[0], flte, fltd))
    x, sent = np.zeros(sim.N_STATES), np.zeros(n + steps + 2)
    target = error = slope = integral = 0.0
    pid, out = np.zeros(n), np.zeros(n)
    for k in range(n):
        target += f_t * (-angle_p * x[sim.TH_] - target)
        last, error = error, error + f_e * (target - x[sim.L_] - error)
        slope += f_d * ((error - last) / DT - slope)
        integral += ki * error * DT
        pid[k] = kp * error + integral + kd * slope
        out[k] = pid[k] + chirp[k]
        sent[k + steps + 1] = np.clip(out[k], -plant.sat[0], plant.sat[0])
        gust = decay * gust + kick[k]
        x = a @ x + old * sent[k] + new * sent[k + 1] + d.b_dist[0] * gust_accel * gust + d.b_noise[0] * noise[k]
    return logs.AxisData(t, 0 * t, 0 * t, pid, out)


TUNES = {"quad5": (0.02144, 0.2681, 0.0009476, 65.5, 0.0, 5.93), "hexa15": (0.1986, 0.7797, 0.02731, 11.97, 0.0, 3.507)}


def known_loop(name, gain=1.0):
    """Roll of an example at maximum mass with a tune of predict (rate P, I and D times gain): plant [1], parameters [1, 6], true margins, chirp."""
    v = analyze(parse_spec(example(name)))
    plant = tune.axis_plants(v, v.max)[:1]
    params = np.array([TUNES[name]])
    params[:, :3] *= gain
    pm, gm, stable = tune.margins(sim.loop_gain(plant, params, sim.plant_response(sim.discretize(plant), tune.Z), tune.Z))
    assert stable.all()
    f_start, f_stop, seconds = validate.chirp_band(validate.crossover(v, params[:, 0])[0])
    gust = 0.05 * 0.15 * v.max.mass * 9.81 * v.arm_length / float(v.max.inertia[0])  # rad/s^2: the gust of sitl.Rough
    magnitude = validate.chirp_magnitude({"ATC_RAT_RLL_P": params[0, 0], "ATC_ANG_RLL_P": params[0, 5]}, v.max, 0)
    return plant, params, float(pm[0]), float(gm[0]), (gust, (f_start, f_stop), magnitude, seconds)


@pytest.mark.parametrize("name", ["quad5", "hexa15"])
def test_a_known_loop_reads_its_true_margins_in_noise(name):
    """Rate gains times 1.6: the margins are near the limits. A gain margin of 13 dB at the low end of the band reads up to 3 dB low."""
    plant, params, pm_true, gm_true, chirp = known_loop(name, 1.6)
    read = np.array([validate.chirp_margins(flight(plant, params, *chirp, seed), chirp[1]) for seed in range(3)])
    assert abs(read[:, 0] - pm_true).max() < 3.0
    assert abs(read[:, 1] - gm_true).max() < 1.0


@pytest.mark.parametrize("name, gain", [("quad5", 2.87), ("hexa15", 2.944)])
def test_a_bad_loop_reads_as_a_failure(name, gain):
    plant, params, pm_true, gm_true, chirp = known_loop(name, gain)
    assert pm_true == pytest.approx(25.0, abs=1.0)
    for seed in range(3):
        pm, gm = validate.chirp_margins(flight(plant, params, *chirp, seed), chirp[1])
        assert pm == pytest.approx(pm_true, abs=3.0)  # not NaN: a bad loop is measured, and it is below the limit


def test_the_low_gain_margin_of_a_weak_airframe_is_in_the_band():
    """A low authority puts the lowest gain margin at 0.30 of the design crossover, on the low side. A chirp that starts at 0.2 of
    the crossover (analysis band from 0.3) did not see it and read 17 dB for 9.8 dB. A reading can be too low (up to 3 dB here), not too high."""
    plant, params, _, _, chirp = known_loop("hexa15")
    plant = plant.replace(ka=plant.ka * 0.7)
    gm_true = float(tune.margins(sim.loop_gain(plant, params, sim.plant_response(sim.discretize(plant), tune.Z), tune.Z))[1][0])
    assert gm_true == pytest.approx(9.8, abs=0.2)
    for seed in range(5):
        assert gm_true - 3.5 < validate.chirp_margins(flight(plant, params, *chirp, seed), chirp[1])[1] < gm_true + 1.0


def test_the_attitude_error_wraps_the_yaw(monkeypatch):
    t = np.arange(100) * 0.1
    att = {"t": t, "DesRoll": 0 * t + 1.0, "Roll": 0 * t, "DesPitch": 0 * t, "Pitch": 0 * t, "DesYaw": 0 * t + 359.0, "Yaw": 0 * t + 1.0}
    monkeypatch.setattr(logs, "read", lambda log, names: {"ATT": att})
    assert validate.attitude_error("log", (2.0, 8.0)) == pytest.approx([1.0, 0.0, 2.0])


def test_the_sitl_command_prints_the_attitude_error_of_a_multirotor(monkeypatch, capsys):
    """Before, the list of roll, pitch and yaw stopped the command with a TypeError after the flight."""
    from ardumorph import cli

    monkeypatch.setattr(validate, "run", lambda *a: {"drop_climb_m": 0.31, "attitude_max": [0.5, 0.25, 1.0]})
    cli.main(["sitl", str(Path(__file__).parent.parent / "examples" / "quad10.toml")])
    assert "drop_climb_m: 0.310" in (out := capsys.readouterr().out) and "attitude_max: 0.500, 0.250, 1.000" in out


def test_the_test_flight_does_not_ask_for_more_tilt_than_qhover_gives():
    """The cruise tilt of the tandem is 84 deg, and QHOVER stops at 80 deg. Before, the flight waited for 84 deg, missed the
    point and did not measure its margins."""
    p = predict(parse_spec(example("tandem")), iters=20)
    limit = p.values["ATC_ANGLE_MAX"]
    fastest = p.speed[-1].trims[0]
    assert math.degrees(-fastest.pitch) > limit == 80.0
    assert math.degrees(validate._flown_tilt(p, fastest)) == pytest.approx(79.0)
    slow = p.speed[1].trims[0]
    assert validate._flown_tilt(p, slow) == -slow.pitch
