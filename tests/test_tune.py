"""Layer 2 checks: the frequency-domain cost equals the time-domain replica, and tuned loops meet the margins."""

from pathlib import Path

import pytest
import torch

from ardumorph import sim, tune
from ardumorph.physics import analyze
from ardumorph.spec import load_spec

EXAMPLES = Path(__file__).parent.parent / "examples"


@pytest.fixture(scope="module")
def plants():
    v = analyze(load_spec(EXAMPLES / "quad10.toml"))
    return tune.Plant.cat([tune.axis_plants(v, v.min), tune.axis_plants(v, v.max)])


def rollout_cost(p, params):
    """The cost of tune.performance without noise, from a time rollout."""
    angle, rate, gust = tune.scenarios(p)
    zero = torch.zeros_like(angle)
    d = sim.discretize(p)
    total = 0.0
    for shaped_angle, shaped_rate, dist in ((angle, rate, zero), (zero, zero, gust)):
        angle_err, rate_err, u, _ = sim.rollout(p, d, params, shaped_angle, shaped_rate, dist, zero)
        total = total + (tune.W_ANGLE * (angle_err / tune.ANGLE_STEP) ** 2
                         + tune.W_RATE * (rate_err * sim.INPUT_TC / tune.ANGLE_STEP) ** 2).sum(1) / tune.REF_STEPS
        step = torch.diff(u, dim=1, prepend=torch.zeros(len(p), 1))
        total = total + tune.W_JITTER * step.pow(2).sum(1) / tune.REF_STEPS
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


def test_unstable_loop_is_detected(plants):
    params = tune.initial_guess(plants)
    params[:, 0] *= 30  # rate P far too high
    assert not tune.check(plants, params).ok.any()
