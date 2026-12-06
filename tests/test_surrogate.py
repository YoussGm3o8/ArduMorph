"""Surrogate checks: vehicle sampler, dimensionless groups, encoding, and a small training run."""

import numpy as np
import pytest
import torch

from ardumorph import aero, surrogate, tune
from ardumorph.physics import mass_properties
from ardumorph.spec import SpecError


@pytest.fixture(scope="module")
def vehicles():
    return surrogate.sample_vehicles(12, seed=3)


def bounded_guess(plant):
    """Parameters inside the bounds that change with the plant in every group; fixed parameters are 0."""
    guess = tune.initial_guess(plant)
    guess[:, 2] *= 0.5 + plant.sat  # the plain guess has D / (P tau) = 1 for all plants
    lo, hi = tune.bounds(plant.yaw)
    return torch.where(hi > 0, torch.maximum(torch.minimum(guess, hi), lo), 0.0)


def test_sampler_is_deterministic_and_gives_flyable_vehicles(vehicles):
    again = surrogate.sample_vehicles(12, seed=3)
    assert torch.equal(surrogate.invariants_of(vehicles), surrogate.invariants_of(again))
    assert not torch.equal(surrogate.invariants_of(vehicles), surrogate.invariants_of(surrogate.sample_vehicles(12, seed=4)))
    for v in vehicles:
        assert 0 < v.min.hover <= v.max.hover <= 0.6875
        assert (v.min.invariants > 0).all() and (v.max.invariants > 0).all()
    assert len(surrogate.plants_of(vehicles)) == 12 * 6
    assert surrogate.invariants_of(vehicles).shape == (24, 7)


def test_dimensionless_round_trip(vehicles):
    plant = surrogate.plants_of(vehicles)
    params = bounded_guess(plant)
    groups = surrogate.to_dimensionless(params, plant)
    assert torch.allclose(surrogate.from_dimensionless(groups, plant), params, rtol=1e-4, atol=1e-9)
    # the first group is crossover times thrust lag: it does not change with the scale of authority
    scaled = plant.replace(ka=plant.ka * 10)
    slow = params.clone()
    slow[:, :3] /= 10
    assert torch.allclose(surrogate.to_dimensionless(slow, scaled), groups, atol=1e-4)


def test_encode_maps_cohort_bounds_to_unit_range():
    lo, hi = torch.full((7,), 0.1), torch.full((7,), 10.0)
    mu, outside = surrogate.encode(torch.stack([lo, hi, torch.ones(7)]), lo, hi)
    assert torch.allclose(mu, torch.tensor([[-1.0], [1.0], [0.0]]).expand(3, 7), atol=1e-6)
    assert not outside.any()
    far = torch.ones(7)
    far[2] = 50.0
    mu, outside = surrogate.encode(far[None], lo, hi)
    assert outside.all() and mu.max() == 1.0


def test_small_training_run_and_prediction(vehicles, tmp_path):
    plant = surrogate.plants_of(vehicles)
    data = {
        "invariants": surrogate.invariants_of(vehicles).view(-1, 2, 7),
        "targets": surrogate.to_dimensionless(bounded_guess(plant), plant).view(-1, 2, 3, 6),
        "ok": torch.tensor([True] * 11 + [False]),
    }
    model = surrogate.train(data, epochs=20, progress=lambda message: None)
    assert model["vehicles"] == 11 and len(model["state"]) == surrogate.ENSEMBLE

    torch.save(model, tmp_path / "model.pt")
    model = surrogate.load(tmp_path / "model.pt")  # the file loads with weights_only=True
    two = vehicles[:2]
    two_plant = surrogate.plants_of(two)
    params, outside = surrogate.predict(model, surrogate.invariants_of(two), two_plant)
    lo, hi = tune.bounds(two_plant.yaw)
    assert params.shape == (12, 6) and outside.shape == (4,) and outside.dtype == torch.bool
    assert ((params >= lo * 0.9999) & (params <= hi * 1.0001)).all()
    assert (params[two_plant.yaw][:, 2:4] == 0).all() and (params[~two_plant.yaw][:, 4] == 0).all()

    with pytest.raises(FileNotFoundError):
        surrogate.load(tmp_path / "missing.pt")


def test_random_wing_spec_is_a_valid_spec():
    from ardumorph.spec import parse_spec

    rng = np.random.default_rng(3)
    for _ in range(20):
        d = surrogate.sample_wing_spec(rng)
        spec = parse_spec(d)
        assert spec.wing is not None and 30 <= np.degrees(spec.wing.incidence) <= 70
        assert spec.wing.mass < spec.mass_min and spec.wing.cruise > 0
        try:
            cgs = [mass_properties(spec, payload)[1] for payload in (0.0, spec.mass_max - spec.mass_min)]
        except SpecError:
            continue
        chord = spec.wing.area / spec.wing.span
        behind = [(cg - spec.wing.position) @ aero.wing_axes(spec.wing)[0] / chord for cg in cgs]
        assert 0.049 < min(behind) < 0.201  # the wing is behind the centre of gravity at the two masses
