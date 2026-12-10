"""Layer 2 checks: the frequency-domain cost equals the time-domain replica, and tuned loops meet the margins."""

from pathlib import Path

import numpy as np
import pytest

from ardumorph import sim, tune
from ardumorph.physics import analyze
from ardumorph.spec import load_spec

EXAMPLES = Path(__file__).parent.parent / "examples"


@pytest.fixture(scope="module")
def plants():
    v = analyze(load_spec(EXAMPLES / "quad10.toml"))
    return tune.Plant.cat([tune.axis_plants(v, v.min), tune.axis_plants(v, v.max)])


def test_plant_response_equals_the_direct_solve(plants):
    """sim.plant_response solves block by block (sim.BLOCKS): it must give the solve of (z I - a) x = input."""
    d = sim.discretize(tune.robust_cases(plants))
    z = np.exp(1j * np.array([0.003, 0.05, 0.4, 1.5, 3.0]))
    n = d.steps[:, None, None]
    zc = z[None, :, None]
    rhs = np.stack(np.broadcast_arrays(d.b_old[:, None] * zc ** -(n + 1) + d.b_new[:, None] * zc**-n, d.b_dist[:, None], d.b_noise[:, None]), -1)
    x = np.linalg.solve(zc[..., None] * np.eye(9) - d.a[:, None], rhs)
    r = sim.plant_response(d, z)
    for name, state, column in (("u_gyro", sim.L_, 0), ("u_angle", sim.TH_, 0), ("d_gyro", sim.L_, 1), ("d_angle", sim.TH_, 1), ("n_gyro", sim.L_, 2)):
        assert getattr(r, name) == pytest.approx(x[:, :, state, column], rel=1e-9), name


def test_shape_equals_the_firmware_steps(plants):
    """sim.shape (plain floats) against the same steps with sim.sqrt_controller."""
    command = np.broadcast_to(0.3 * (np.arange(800) > 10), (len(plants), 800))
    angle = rate = np.zeros(len(plants))
    for k in range(800):
        angle = angle + rate * sim.DT
        desired = sim.sqrt_controller(command[:, k] - angle, 1 / sim.INPUT_TC, plants.acc_max)
        rate = np.clip(desired, rate - plants.acc_max * sim.DT, rate + plants.acc_max * sim.DT)
    shaped_angle, shaped_rate = sim.shape(plants, command)
    assert shaped_angle[:, -1] == pytest.approx(angle, rel=1e-12) and shaped_rate[:, -1] == pytest.approx(rate, rel=1e-12, abs=1e-12)


def rollout_cost(p, params):
    """The cost of tune.performance without noise, from a time rollout."""
    angle, rate, gust = tune.scenarios(p)
    zero = np.zeros_like(angle)
    d = sim.discretize(p)
    total = 0.0
    for shaped_angle, shaped_rate, dist in ((angle, rate, zero), (zero, zero, gust)):
        angle_err, rate_err, u, _ = sim.rollout(p, d, params, shaped_angle, shaped_rate, dist, zero)
        total = total + (tune.W_ANGLE * (angle_err / tune.ANGLE_STEP) ** 2
                         + tune.W_RATE * (rate_err * sim.INPUT_TC / tune.ANGLE_STEP) ** 2).sum(1) / tune.REF_STEPS
        step = np.diff(u, axis=1, prepend=0.0)
        total = total + tune.W_JITTER * (step**2).sum(1) / tune.REF_STEPS
    return total


def test_frequency_cost_equals_rollout_cost(plants, monkeypatch):
    monkeypatch.setattr(tune, "GYRO_NOISE", 0.0)
    # small signals: the frequency form has no saturation and no sqrt-controller limit
    monkeypatch.setattr(tune, "ANGLE_STEP", tune.ANGLE_STEP / 20)
    monkeypatch.setattr(tune, "GUST", tune.GUST / 20)
    params = tune.tune(plants, iters=150).params
    frequency = tune.performance(tune.problem(plants), params)
    assert rollout_cost(plants, params) == pytest.approx(frequency, rel=0.02)


def test_tuned_loops_meet_margins_and_improve(plants):
    start = tune.check(plants, tune.initial_guess(plants))
    result = tune.tune(plants, iters=200)
    assert result.ok.all()
    assert (result.pm >= tune.PM_LIMIT).all() and (result.gm >= tune.GM_LIMIT).all()
    assert (result.cost < start.cost).all()
    lo, hi = tune.bounds(plants.yaw)
    assert ((result.params >= lo * 0.9999) & (result.params <= hi * 1.0001)).all()


def test_the_gradient_on_a_device_is_the_same(plants):
    """The PyTorch gradient with the problem on a device (the GPU path of the training)."""
    pytest.importorskip("torch")
    q = tune.problem(plants, np.array([3, 4, 5, 0, 1, 2]))
    lo, hi = tune.bounds(plants.yaw)
    z = tune.encode(tune.initial_guess(plants) * np.array([2.5, 1, 1, 1, 1, 1]), lo, hi)
    assert tune._backward(tune._on_device(q, "cpu"), z, hi, "cpu") == pytest.approx(tune._backward(q, z, hi, "cpu"))


@pytest.mark.parametrize("scale", [[1, 1, 1, 1, 1, 1], [2.5, 1, 1, 1, 1, 1], [0.4, 1, 1, 1, 1, 1], [6, 1, 1, 1, 1, 1],
                                   [1, 1, 3, 1, 1, 1], [1, 1, 1, 1, 1, 3]])
def test_the_hand_gradient_equals_the_gradient_of_pytorch(plants, scale):
    """tune._step against autograd, row by row. The points make each penalty active: phase, gain, the cross case,
    and a negative signed gain margin (P x 6). Roll, pitch and yaw rows have different fixed parameters."""
    pytest.importorskip("torch")
    q = tune.problem(plants, np.array([3, 4, 5, 0, 1, 2]))
    lo, hi = tune.bounds(plants.yaw)
    z = tune.encode(tune.initial_guess(plants) * np.array(scale), lo, hi)
    now, loss, gradient = tune._step(q, tune._fold(q), tune.decode(z, hi), hi)
    exact = tune.check(plants, tune.decode(z, hi), q=q)
    assert loss == pytest.approx(tune._loss(q, tune.decode(z, hi)), rel=1e-10)
    for name in ("pm", "gm", "pm_cross", "gm_cross", "ok", "cost"):
        assert getattr(now, name) == pytest.approx(getattr(exact, name), rel=1e-10), name
    torch = tune._backward(q, z, hi, "cpu")
    for row, expected in zip(gradient, torch):
        assert row == pytest.approx(expected, rel=1e-7, abs=1e-9 * np.abs(expected).max())


def test_unstable_loop_is_detected(plants):
    params = tune.initial_guess(plants)
    params[:, 0] *= 30  # rate P far too high
    assert not tune.check(plants, params).ok.any()
    q = tune.problem(plants)
    assert (tune.worst_margins(plants, params, q.robust, soft=2.0, signed=True)[1] < 0).any()


def test_signed_margins_solve_large_inertia_payload():
    from ardumorph import predict, spec

    d = {
        "name": "wide_pay", "frame": {"class": 1, "type": 1, "size_m": 0.9},
        "mass": {"min_kg": 2.0, "max_kg": 7.0, "payload_position_m": [0.0, 0.0, 0.35], "payload_size_m": [0.6, 0.6, 0.15]},
        "motor": {"kv": 340, "stator_diameter_mm": 41, "stator_height_mm": 14},
        "prop": {"diameter_in": 18, "pitch_in": 6.0, "blades": 2}, "battery": {"cells": 6},
    }
    p = predict.predict(spec.parse_spec(d), iters=200)
    assert all((pm >= tune.PM_CROSS_LIMIT).all() and (gm >= tune.GM_CROSS_LIMIT).all() for pm, gm in p.checks.values())
    assert p.checks["minimum mass"][0].min() >= tune.PM_LIMIT and p.checks["maximum mass"][0].min() >= tune.PM_LIMIT
