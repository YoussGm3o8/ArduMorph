"""Predict pipeline checks with the shipped surrogate model."""

from pathlib import Path

import pytest
import torch

from ardumorph import export, params, surrogate, tune
from ardumorph.predict import MAIDEN_FACTOR, predict
from ardumorph.spec import load_spec

SPEC = Path(__file__).parent.parent / "examples" / "quad10.toml"
ITERS = 150


def inside_limits(checks):
    for name, (pm, gm) in checks.items():
        pm_limit, gm_limit = (tune.PM_CROSS_LIMIT, tune.GM_CROSS_LIMIT) if "gains at" in name else (tune.PM_LIMIT, tune.GM_LIMIT)
        if not ((pm >= pm_limit).all() and (gm >= gm_limit).all()):
            return False
    return True


@pytest.fixture(scope="module")
def prediction():
    model = surrogate.load()
    model["spread_limit"] = float("inf")  # the test does not depend on the spread of the shipped model
    return predict(load_spec(SPEC), model, iters=ITERS)


def test_every_flight_case_meets_the_margin_limits(prediction):
    assert len(prediction.checks) == 9  # five flight cases and four cross cases
    assert inside_limits(prediction.checks)
    assert not prediction.maiden


def test_outputs_are_consistent(prediction):
    params.check(prediction.values)
    v = prediction.vehicle
    low = export.scheduled(v, v.min, prediction.tuned["min"])
    high = export.scheduled(v, v.max, prediction.tuned["max"])
    assert low.items() <= prediction.values.items()  # the parameter file holds the minimum-mass set
    assert "local DATA = {" in prediction.script and "Motors_dynamic" in prediction.script
    for table, case in (("low", low), ("high", high)):
        line = next(x for x in prediction.script.splitlines() if x.strip().startswith(f"{table} = "))
        for name, value in case.items():
            assert f"{name} = {value:.6g}" in line
    assert f"u_max = {v.max.hover:.6g}" in prediction.script
    assert "## Stability margins" in prediction.report and "Maiden factor" not in prediction.report


def test_maiden_factor_outside_the_training_cohort(prediction):
    model = surrogate.load()
    model["spread_limit"] = -1.0  # every vehicle is now out of distribution
    maiden = predict(load_spec(SPEC), model, iters=ITERS)
    assert maiden.maiden and "Maiden factor" in maiden.report
    for case in ("min", "max"):
        lo, _ = tune.bounds(torch.tensor([False, False, True]))
        scale = torch.tensor([MAIDEN_FACTOR, MAIDEN_FACTOR**2, 1.0, 1.0, 1.0, MAIDEN_FACTOR])
        assert torch.allclose(maiden.tuned[case], torch.maximum(prediction.tuned[case] * scale, lo), rtol=1e-3)
    assert inside_limits(maiden.checks)
