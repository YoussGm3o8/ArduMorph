"""The firmware replica check: with logs that the model itself made, the replica error is zero at any loop rate."""

import math
from types import SimpleNamespace

import numpy as np
import pytest
from conftest import example

from ardumorph import logs, sim, tune, validate
from ardumorph.predict import predict
from ardumorph.spec import parse_spec


@pytest.mark.parametrize("loop_hz, fast, every", [(400, False, 1), (200, False, 1), (800, True, 2)])
def test_the_replica_of_a_model_flight_has_no_error(monkeypatch, loop_hz, fast, every):
    """Before, replica_error used the 400 Hz controller for the model: at 200 Hz it gave an error with a perfect replica.
    With controller.fast_rate the rate loop runs faster than the log (SCHED_LOOP_RATE): every is the loop steps per log row."""
    d = example("quad10")
    d["controller"] = {"loop_hz": loop_hz, "fast_rate": fast, "gyro_rate_hz": 4000.0}
    p = predict(parse_spec(d), iters=20)
    v, dt = p.vehicle, p.vehicle.dt
    n = int(4.0 / dt)
    t = np.arange(n) * dt
    target = 0.5 * np.sin(2 * math.pi * 1.5 * t)

    def axis_data(_log, name, _window):
        axis = logs.AXES.index(name)
        case = "max" if _window == "max" else "min"
        plant = tune.axis_plants(v, v.max if case == "max" else v.min, delay=validate.SITL_DELAY)[axis:axis + 1]
        params = p.tuned[case][axis:axis + 1].copy()
        params[:, 5] = 1e-6
        zero = np.zeros((1, n))
        gyro = sim.rollout(plant, sim.discretize(plant, dt), params, zero, target[None], zero, zero, dt=dt)[3][0]
        k = slice(None, None, every)
        return logs.AxisData(t[k], target[k], gyro[k], 0 * t[k], 0 * t[k])

    def open_loop(data, band):  # the measured response is the model response at the vehicle loop rate
        case, axis = data.t[0], int(data.t[1])
        freq = np.geomspace(2.0, 30.0, 40)
        z = np.exp(2j * math.pi * freq * dt)
        mass = v.max if case == 0 else v.min
        one = tune.axis_plants(v, mass, delay=validate.SITL_DELAY)[axis:axis + 1]
        params = p.tuned["max" if case == 0 else "min"][axis:axis + 1]
        return freq, sim.loop_gain(one, params, sim.plant_response(sim.discretize(one, dt), z), z, dt)[0]

    real_axis_data = axis_data
    marks = {f"doublet_{c}": c for c in ("max", "min")}
    for c, k in (("max", 0), ("min", 1)):
        for i, name in enumerate(logs.AXES):
            marks[f"chirp_{c}_{name}"] = (k, i, 2.0, 30.0)

    def any_axis_data(log, name, window):
        if isinstance(window, tuple):  # a chirp: t holds the case and the axis for open_loop
            return logs.AxisData(np.array([window[0], window[1]], float), *(np.zeros(2),) * 4)
        return real_axis_data(log, name, window)

    monkeypatch.setattr(logs, "axis_data", any_axis_data)
    monkeypatch.setattr(logs, "open_loop", open_loop)
    out = validate.replica_error(p, {"log": None, "marks": marks})
    assert out["replica_step_error"] < (1e-6 if every == 1 else 1e-3)  # a coarser log is interpolated onto the loop steps
    assert out["replica_gain_error_db"] < 1e-6 and out["replica_phase_error_deg"] < 1e-6


def test_the_point_model_of_a_wing_flight_uses_the_loop_rate():
    """validate._point_model gives the model margins of a SITL chirp. Before, it used the 400 Hz grid and z of tune.Z at
    every loop rate: at 200 Hz the hover pitch margin of wing45 was 62.0 deg in place of 60.1 deg."""
    from ardumorph import coupled, flight

    d = example("wing45")
    d["controller"] = {"loop_hz": 200}
    p = predict(parse_spec(d), iters=40)
    sp = p.speed[0]
    plant, _, loop = validate._point_model(p, p.vehicle.min, sp.trims[0], sp.params[0])
    dt = 1 / 200.0
    z = tune._grid(dt)[1]
    eff = coupled.effective(coupled.coupled(plant, [flight.altitude_hold(p.vehicle, sp.trims[0], pos_p=float(p.values.get("Q_P_D_POS_P", flight.POS_P)),
                                                          vel_p=float(p.values.get("Q_P_D_VEL_P", flight.VEL_P)))], z, dt=dt), plant, sp.params[0], z, dt=dt)
    assert np.allclose(loop, sim.loop_gain(plant, sp.params[0], eff, z, dt=dt))


def test_the_heli_replica_check_uses_the_gains_that_fly(monkeypatch):
    """The adapter holds a helicopter at lambda = 0: the minimum-mass gains fly at every mass. Before, the replica check
    compared the maximum-mass segment with the maximum-mass gains, which never fly."""
    p = predict(parse_spec(example("heli500")), iters=40)
    used = []
    t = np.arange(0, 2, 0.0025)
    monkeypatch.setattr(logs, "axis_data", lambda *a: SimpleNamespace(t=t, rate_target=np.sin(t), rate=np.sin(t)))
    monkeypatch.setattr(logs, "open_loop", lambda *a: (np.array([1.0, 2.0]), np.array([1 + 0j, 1 + 0j])))
    monkeypatch.setattr(sim, "rollout", lambda one, d, params, *a, **k: (used.append(params[0].copy()), None, None, np.zeros((1, len(t))))[-1:] * 4)
    monkeypatch.setattr(sim, "loop_gain", lambda one, params, *a, **k: (used.append(params[0].copy()), np.ones((1, 2)))[1])
    marks = {f"doublet_{c}": (0, 1) for c in ("max", "min")} | {f"chirp_{c}_{a}": (0, 1, 1, 2) for c in ("max", "min") for a in logs.AXES}
    validate.replica_error(p, {"log": "x", "marks": marks})
    low = p.tuned["min"]
    assert used and all(any(np.allclose(u[:5], row[:5]) for row in low) for u in used)  # column 5: the angle P, off in the rollout
    monkeypatch.setattr(logs, "open_loop", lambda *a: (np.array([1.0, 2.0]), np.full(2, np.nan + 0j)))  # noise hides the whole band
    assert np.isnan(validate.replica_error(p, {"log": "x", "marks": marks})["replica_gain_error_db"])  # it was 0: a perfect replica


def test_a_ground_contact_in_a_transition_is_a_crash(tmp_path, monkeypatch):
    """Before, only the altitude at the end counted: a vehicle that hit the ground and climbed again passed."""
    class Fake:
        is_pure_plane, payload, sim_time, on_tick, lowest = False, 0.4, 0.0, None, 20.0

        def __init__(self, *_, **__):
            self.rc, self.texts, self.alt, self.airframe = [1500] * 8, [], 60.0, SimpleNamespace(vel=np.zeros(3))

        def __enter__(self):
            return self

        def __exit__(self, *_):
            return False

        def pump(self, seconds):
            for alt in (60.0, self.lowest, 60.0):
                self.sim_time += seconds / 3
                self.alt = alt
                if self.on_tick:
                    self.on_tick()

        def __getattr__(self, name):
            return lambda *_, **__: "x.bin"

    monkeypatch.setattr(validate.sitl, "Sitl", Fake)
    monkeypatch.setattr(validate, "hover_chirps", lambda *_: [])
    monkeypatch.setattr(validate, "cruise_chirps", lambda *_: [])
    p = SimpleNamespace(vehicle=None, values={}, script="")
    assert not validate.plane_flight(p, tmp_path)["crashed"]
    monkeypatch.setattr(Fake, "lowest", 0.0)
    flown = validate.plane_flight(p, tmp_path)
    assert flown["crashed"]
    monkeypatch.setattr(validate.logs, "read", lambda *_: {})
    assert validate.measure_plane(p, flown)["payload_kg"] == 0.4
