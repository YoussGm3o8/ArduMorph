"""Predict pipeline checks with the shipped surrogate model."""

import math
from pathlib import Path

import pytest
import torch

from ardumorph import export, params, surrogate, tune
from ardumorph.predict import MAIDEN_FACTOR, predict
from ardumorph.spec import load_spec

EXAMPLES = Path(__file__).parent.parent / "examples"
SPEC = EXAMPLES / "quad10.toml"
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


def test_wing_prediction_has_an_airspeed_schedule():
    prediction = predict(load_spec(EXAMPLES / "wing45.toml"), iters=150)
    speed = prediction.speed
    assert speed[0].airspeed == 0 and speed[-1].airspeed == pytest.approx(prediction.vehicle.spec.wing.cruise)
    sensors = [p.sensor for p in speed]
    assert all(b > a for a, b in zip(sensors, sensors[1:]))
    assert any(b.airspeed - a.airspeed < 1.0 for a, b in zip(speed, speed[1:]))  # two points close together: one on each side of the stall
    for name, (pm, gm) in prediction.checks.items():
        short_time = "gains at" in name or name.startswith("through")
        pm_limit, gm_limit = (tune.PM_CROSS_LIMIT, tune.GM_CROSS_LIMIT) if short_time else (tune.PM_LIMIT, tune.GM_LIMIT)
        assert (pm >= pm_limit).all() and (gm >= gm_limit).all(), name
    # less motor authority at cruise: the roll rate P is higher than in hover
    assert speed[-1].low["ATC_RAT_RLL_P"] > 1.2 * speed[0].low["ATC_RAT_RLL_P"]
    assert prediction.values.items() >= speed[0].low.items()
    data = prediction.script.split("local UPDATE_HZ")[0]
    assert data.count("{airspeed = ") == len(speed) - 1 and "mass_ratio = " in data
    names = export.firmware_values(prediction.vehicle, prediction.values)
    assert names["Q_A_ANGLE_MAX"] == pytest.approx(-math.degrees(speed[-1].trims[1].pitch), abs=0.5) and "Q_A_RAT_RLL_P" in names
    assert "## Forward flight" in prediction.report and "through the stall" in prediction.report


def test_a_guard_cut_on_a_correct_vehicle_keeps_margin(prediction):
    """The oscillation guard can operate on noise. The smallest guard factor of ardumorph.lua must not make the vehicle oscillate."""
    assert 'power = term == "I" and 2 or 1' in prediction.script and "GUARD_MIN = 0.4" in prediction.script
    both = torch.cat([prediction.tuned["min"], prediction.tuned["max"]])
    plant = surrogate.plants_of([prediction.vehicle])
    cut = both * torch.tensor([0.4, 0.4**2, 0.4, 1.0, 1.0, 0.4])
    cut[:, 5] = cut[:, 5].clamp(min=tune.BOUNDS_RP[5][0])
    assert tune.check(plant, cut).pm.min() > tune.PM_CROSS_LIMIT
    plain = both * torch.tensor([0.4, 0.4, 0.4, 1.0, 1.0, 1.0])  # the guard of the first edition
    assert tune.check(plant, plain).pm.min() < tune.PM_CROSS_LIMIT
