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
    x = np.linalg.solve(zc[..., None] * np.eye(sim.N_STATES) - d.a[:, None], rhs)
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
    # the frequency form is periodic over its horizon: a slow yaw integrator tail makes the two differ by a few percent
    assert rollout_cost(plants, params) == pytest.approx(frequency, rel=0.05)


def test_tuned_loops_meet_margins_and_improve(plants):
    start = tune.check(plants, tune.initial_guess(plants))
    result = tune.tune(plants, iters=200)
    assert result.ok.all()
    assert (result.pm >= tune.PM_LIMIT).all() and (result.gm >= tune.GM_LIMIT).all()
    assert (result.cost < start.cost).all()
    lo, hi = tune.bounds(plants.yaw)
    assert ((result.params >= lo * 0.9999) & (result.params <= hi * 1.0001)).all()


def test_the_last_bits_of_a_gradient_do_not_change_the_tune(plants, monkeypatch):
    """Another processor gives other last bits. They must not add up over the steps."""
    want = tune.tune(plants, iters=100).params
    exact, rng = tune._step, np.random.default_rng(0)

    def other_processor(*args):
        now, x, g = exact(*args)
        return now, x, g * (1 + 1e-12 * rng.standard_normal(g.shape))

    monkeypatch.setattr(tune, "_step", other_processor)
    assert np.array_equal(tune.tune(plants, iters=100).params, want)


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
    p = predict.predict(spec.parse_spec(d), iters=300)  # the default; six robust cases: 200 steps stop 1 deg short at middle mass
    assert all((pm >= tune.PM_CROSS_LIMIT).all() and (gm >= tune.GM_CROSS_LIMIT).all() for pm, gm in p.checks.values())
    assert p.checks["minimum mass"][0].min() >= tune.PM_LIMIT and p.checks["maximum mass"][0].min() >= tune.PM_LIMIT


def _fd_grad(q: tune.Problem, z: np.ndarray, hi: np.ndarray, eps: float = 1e-6) -> np.ndarray:
    """Central finite-difference gradient of tune._loss wrt optimizer variables z."""
    grad = np.zeros_like(z)
    for j in range(z.shape[1]):
        dz = np.zeros_like(z)
        dz[:, j] = eps
        lp = tune._loss(q, tune.decode(z + dz, hi))
        lm = tune._loss(q, tune.decode(z - dz, hi))
        grad[:, j] = (lp - lm) / (2 * eps)
    return np.where(hi > 0, grad, 0.0)


def test_ff_and_stiffness_match_rollout_and_finite_differences(plants, monkeypatch):
    """Frequency cost with non-zero FF and pitch stiffness matches rollout, and _step gradient matches finite differences."""
    p = plants[:2].replace(
        damping=np.array([2.0, 4.0]),
        stiffness=np.array([0.0, 18.0]),
        path_rate=np.array([0.0, 5.0]),
        ff=np.array([0.005, 0.01]),
        notch_hz=np.array([0.0, 0.0]),
    )
    q = tune.problem(p)
    cases = len(tune.robust_cases(p).ka) // len(p)
    q.robust_ff = np.tile(p.ff, cases) * np.repeat([1.0, 0.8, 1.2] + [1.0] * (cases - 3), len(p))
    lo, hi = tune.bounds(p.yaw)
    z = tune.encode(tune.initial_guess(p) * np.array([1.2, 1.0, 1.0, 1.0, 1.0, 1.0]), lo, hi)
    params = tune.decode(z, hi)
    _, loss, grad = tune._step(q, tune._fold(q), params, hi)
    assert loss == pytest.approx(tune._loss(q, params), rel=1e-10)
    fd = _fd_grad(q, z, hi)
    for row, expected in zip(grad, fd):
        assert row == pytest.approx(expected, rel=1e-5, abs=1e-7 * max(1.0, np.abs(expected).max()))

    # Verify frequency cost with FF + stiffness matches time-domain rollout
    monkeypatch.setattr(tune, "GYRO_NOISE", 0.0)
    monkeypatch.setattr(tune, "ANGLE_STEP", tune.ANGLE_STEP / 20)
    monkeypatch.setattr(tune, "GUST", tune.GUST / 20)
    q_nom = tune.problem(p)
    res = tune.tune(p, iters=120, q=q_nom)
    assert res.ok.all()
    assert rollout_cost(p, res.params) == pytest.approx(tune.performance(q_nom, res.params), rel=0.02)


def test_step_gradient_non_default_dt_and_yaw_d(plants):
    """Analytic _step gradient matches finite differences at dt != 1/400 and with yaw D enabled (M7.5)."""
    dt = 1.0 / 200.0
    p = plants[:3].replace(tau_z=np.array([0.0, 0.0, 0.02]))
    q = tune.problem(p, dt=dt)
    lo, hi = tune.bounds(p.yaw, yaw_d=True)
    z = tune.encode(tune.initial_guess(p, dt) * np.array([1.5, 1.0, 1.2, 1.0, 1.0, 1.0]), lo, hi)
    params = tune.decode(z, hi)
    _, loss, grad = tune._step(q, tune._fold(q), params, hi)
    assert loss == pytest.approx(tune._loss(q, params), rel=1e-10)
    fd = _fd_grad(q, z, hi)
    for row, expected in zip(grad, fd):
        assert row == pytest.approx(expected, rel=1e-5, abs=1e-7 * max(1.0, np.abs(expected).max()))


def test_nyquist_quadrant_one_non_integrating_loop_is_stable():
    """A low-gain Quadrant-I rate damper (|L(0)| < 1, no integrator) is Nyquist-stable."""
    w = 2 * np.pi * np.geomspace(0.01, 50.0, 200)
    s = 1j * w
    # Weathercock yaw plant s / (s^2 + 2*zeta*wn*s + wn^2) with proportional damper gain K = 0.4
    wn, zeta, k = 4.0, 0.2, 0.4
    loop = (k * s / (s**2 + 2 * zeta * wn * s + wn**2))[None, :]
    pm, gm, stable = tune.margins(loop)
    assert bool(stable[0])
    assert pm[0] >= 60.0 and gm[0] >= 60.0


def test_zero_notch_bypasses_notch_filter(plants):
    """notch_hz == 0 disables the harmonic notch so plant_response matches a notchless gyro path."""
    p0 = plants[:1].replace(notch_hz=np.array([0.0]))
    p_hi = plants[:1].replace(notch_hz=np.array([450.0]))
    z = np.exp(1j * 2 * np.pi * np.array([5.0, 20.0, 60.0]) * sim.DT)
    r0 = sim.plant_response(sim.discretize(p0), z)
    r_hi = sim.plant_response(sim.discretize(p_hi), z)
    # At 5-60 Hz, a 450 Hz notch has negligible effect; notch_hz=0 must match it closely without low-freq dip
    assert np.abs(r0.u_gyro) == pytest.approx(np.abs(r_hi.u_gyro), rel=0.02)


def test_grid_preserves_physical_horizons_at_50hz():
    """H2: _grid(dt) at 50 Hz keeps 10.24 s / 2.0 s physical horizons instead of inflating by 8x."""
    *_, steps, ref_steps = tune._grid(1.0 / 50.0)
    assert steps == 512 and ref_steps == 100


def test_fast_rate_outer_angle_delay_and_delay_robustness(plants, monkeypatch):
    """H5/H6: fast dt keeps 400 Hz outer angle delay in controller/rollout/grad and >= 5 ms extra delay."""
    dt = 1.0 / 2000.0
    p = plants[:3]
    rc = tune.robust_cases(p, dt)
    assert np.allclose(rc.delay[3 * len(p):4 * len(p)] - p.delay, tune.EXTRA_DELAY)  # the fourth case: extra delay
    assert tune.EXTRA_DELAY >= 0.005

    # Analytic _step gradient matches finite differences at fast dt with multi-step angle delay
    q = tune.problem(p, dt=dt)
    lo, hi = tune.bounds(p.yaw)
    z = tune.encode(tune.initial_guess(p, dt) * np.array([1.2, 1.0, 1.0, 1.0, 1.0, 1.0]), lo, hi)
    params = tune.decode(z, hi)
    _, loss, grad = tune._step(q, tune._fold(q), params, hi)
    assert loss == pytest.approx(tune._loss(q, params), rel=1e-10)
    fd = _fd_grad(q, z, hi)
    for row, expected in zip(grad, fd):
        assert row == pytest.approx(expected, rel=1e-5, abs=1e-7 * max(1.0, np.abs(expected).max()))

    # Frequency-domain performance matches time-domain rollout at fast dt (1000 Hz -> angle_steps=2)
    dt_fast = 1.0 / 1000.0
    monkeypatch.setattr(tune, "GYRO_NOISE", 0.0)
    monkeypatch.setattr(tune, "ANGLE_STEP", tune.ANGLE_STEP / 20)
    monkeypatch.setattr(tune, "GUST", tune.GUST / 20)
    qf = tune.problem(p, dt=dt_fast)
    res = tune.tune(p, iters=60, q=qf)
    angle, rate, gust = tune.scenarios(p, dt_fast)
    zero = np.zeros_like(angle)
    d = sim.discretize(p, dt_fast)
    ref_steps = tune._grid(dt_fast)[11]
    total = 0.0
    for sa, sr, dist in ((angle, rate, zero), (zero, zero, gust)):
        ae, re, u, _ = sim.rollout(p, d, res.params, sa, sr, dist, zero, dt=dt_fast)
        total = total + (tune.W_ANGLE * (ae / tune.ANGLE_STEP) ** 2
                         + tune.W_RATE * (re * sim.INPUT_TC / tune.ANGLE_STEP) ** 2).sum(1) / ref_steps
        total = total + tune.W_JITTER * (tune.DT / dt_fast) ** 2 * (np.diff(u, axis=1, prepend=0.0) ** 2).sum(1) / ref_steps
    assert total == pytest.approx(tune.performance(qf, res.params), rel=0.02)



def test_plant_response_with_a_blade_flap_equals_the_direct_solve():
    """The flap couples thrust, rate and angle into one 3 x 3 block of sim.BLOCKS_FLAP."""
    v = analyze(load_spec(EXAMPLES / "heli500.toml"))
    p = tune.robust_cases(tune.Plant.cat([tune.axis_plants(v, v.min), tune.axis_plants(v, v.max)]))
    d = sim.discretize(p)
    z = np.exp(1j * np.array([0.003, 0.05, 0.4, 1.5, 3.0]))
    n = d.steps[:, None, None]
    zc = z[None, :, None]
    rhs = np.stack(np.broadcast_arrays(d.b_old[:, None] * zc ** -(n + 1) + d.b_new[:, None] * zc**-n, d.b_dist[:, None], d.b_noise[:, None]), -1)
    x = np.linalg.solve(zc[..., None] * np.eye(sim.N_STATES) - d.a[:, None], rhs)
    r = sim.plant_response(d, z)
    for name, state, column in (("u_gyro", sim.L_, 0), ("u_angle", sim.TH_, 0), ("d_gyro", sim.L_, 1), ("d_angle", sim.TH_, 1), ("n_gyro", sim.L_, 2)):
        assert getattr(r, name) == pytest.approx(x[:, :, state, column], rel=1e-9), name


def test_signed_gain_margin_ignores_a_segment_that_crosses_the_positive_real_axis():
    """A segment with one end at Re < 0 that crosses the positive real axis is no phase crossing: it must not count as the
    first one. Before, the true first crossing (at -2: +6.02 dB) counted as the second and had the sign of an unstable side."""
    loop = np.array([[-0.1 + 1j, 2 - 0.1j, 1 + 0.5j, -2 + 0.5j, -2 - 0.5j]])
    assert tune.margins(loop, signed=True)[1] == pytest.approx([20 * np.log10(2.0)])


def test_both_mass_cases_get_the_same_yaw_structure():
    """The script interpolates ATC_RAT_YAW_FLTE. With the filter off (0) at one mass only, its cutoff near this mass was less than 1 Hz."""
    v = analyze(load_spec(Path(__file__).parent.parent / "examples" / "tailsitter.toml"))
    p = tune.Plant.cat([tune.axis_plants(v, v.min), tune.axis_plants(v, v.max)])
    assert tune._yaw_d(p)[[2, 5]].all() and not tune._yaw_d(p)[[0, 1, 3, 4]].any()
    lead = np.where(p.yaw, p.tau_m * np.array([1, 1, 0.9, 1, 1, 0.6]), 0.0)
    assert tune._yaw_d(p.replace(tau_z=lead))[[2, 5]].all()
    assert not tune._yaw_d(p.replace(tau_z=np.where(p.yaw, 1.5 * p.tau_m, 0.0))).any()
