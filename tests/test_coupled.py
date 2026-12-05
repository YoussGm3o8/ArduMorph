"""Three-axis loop model: it must give the single-axis model when the axes are independent."""

from pathlib import Path

import numpy as np
import pytest
import torch

from ardumorph import coupled, flight, sim, tune
from ardumorph.physics import analyze
from ardumorph.spec import load_spec

EXAMPLES = Path(__file__).parent.parent / "examples"
PARAMS = torch.tensor([[0.08, 0.6, 0.004, 22.0, 0.0, 4.5], [0.06, 0.5, 0.003, 22.0, 0.0, 4.5], [0.6, 0.5, 0.0, 0.0, 15.0, 6.0]])


@pytest.fixture(scope="module")
def wing45():
    return analyze(load_spec(EXAMPLES / "wing45.toml"))


def test_independent_axes_give_the_single_axis_plant(wing45):
    plant = tune.axis_plants(wing45, wing45.min)
    a, b = np.zeros((8, 8)), np.zeros((8, 4))
    b[3:6, :3] = np.diag(plant.ka.numpy())  # rate' = ka * command: the hover model of sim.py
    trim = flight.Trim(0.0, 0.0, 0.0, 0.0, wing45.min.hover, np.zeros(3), a, b)
    single = sim.plant_response(sim.discretize(plant), tune.Z)
    eff = coupled.effective(coupled.coupled(plant, [trim], tune.Z), plant, PARAMS, tune.Z)
    for name in ("u_gyro", "u_angle", "d_gyro", "d_angle", "n_gyro"):
        assert torch.allclose(getattr(eff, name), getattr(single, name), rtol=2e-3, atol=1e-6), name


def test_other_loops_change_the_plant_in_forward_flight(wing45):
    trim = flight.trim(wing45, 14.0)
    plant = coupled.point_plants(wing45, wing45.min, trim)
    assert plant.ka[0] < 0.8 * wing45.min.ka[0]  # less roll authority than in hover
    c = coupled.coupled(plant, [trim], tune.Z)
    eff = coupled.effective(c, plant, PARAMS, tune.Z)
    alone = c.u_gyro[0, :, 0, 0]  # roll with the pitch and yaw loops open
    k = int(torch.argmin((tune.FREQ_HZ - 1.0).abs()))
    assert abs(eff.u_gyro[0, k] / alone[k] - 1) > 0.2  # the yaw loop changes the roll plant at 1 Hz
    k = int(torch.argmin((tune.FREQ_HZ - 40.0).abs()))
    assert abs(eff.u_gyro[0, k] / alone[k] - 1) < 0.02  # not at 40 Hz
    pm, gm, _ = tune.margins(sim.loop_gain(plant, PARAMS, eff, tune.Z))
    assert (pm > 20).all() and (gm > 3).all()


def test_stability_of_the_three_loops(wing45):
    # independent axes: the same answer as the single-axis test of tune.margins, for stable and for unstable gains
    plant = tune.axis_plants(wing45, wing45.min)
    a, b = np.zeros((8, 8)), np.zeros((8, 4))
    b[3:6, :3] = np.diag(plant.ka.numpy())
    hover = flight.Trim(0.0, 0.0, 0.0, 0.0, wing45.min.hover, np.zeros(3), a, b)
    response = sim.plant_response(sim.discretize(plant), tune.Z)
    tuned = tune.tune(plant, iters=120).params
    for scale, expected in ((1.0, True), (12.0, False)):
        gains = tuned * torch.tensor([scale, 1, 1, 1, 1, 1.0])
        single = tune.margins(sim.loop_gain(plant, gains, response, tune.Z))[2]
        assert bool(single.all()) == expected
        together = coupled.stable(coupled.coupled(plant, [hover], coupled.ZS), plant, gains, coupled.unstable_poles([hover]))
        assert bool(together[0]) == expected

    # forward flight: the airframe alone is unstable (slow modes); the loops make it stable; very high gains do not
    trim = flight.trim(wing45, 14.0)
    assert coupled.unstable_poles([trim])[0] > 0
    plant = coupled.point_plants(wing45, wing45.min, trim)
    c = coupled.coupled(plant, [trim], coupled.ZS)
    poles = coupled.unstable_poles([trim])
    assert not coupled.stable(c, plant, tuned * 1e-4, poles)[0]
    assert coupled.stable(c, plant, tuned, poles)[0]  # the hover gains fly at this airspeed in SITL
    assert not coupled.stable(c, plant, tuned * torch.tensor([30.0, 1, 1, 1, 1, 1]), poles)[0]


def test_tune_in_forward_flight(wing45):
    points = [(case, flight.trim(wing45, speed, payload)) for case, payload in ((wing45.min, 0.0), (wing45.max, wing45.spec.mass_max - wing45.spec.mass_min))
              for speed in (0.0, 14.0)]
    coupling = coupled.Coupling(wing45, points, pair=[2, 3, 0, 1])
    q = coupling.problem()
    result = tune.tune(coupling.plant, iters=150, q=q)
    assert result.ok.all(), (result.pm, result.gm, result.pm_cross, result.gm_cross)
    assert (result.pm >= tune.PM_LIMIT).all() and (result.gm >= tune.GM_LIMIT).all()
    again = tune.check(coupling.plant, result.params, q=q)
    assert torch.allclose(again.pm, result.pm, atol=1e-3) and again.ok.all()
    # roll at minimum mass: less authority at 14 m/s, so a higher rate P than in hover
    assert result.params[3, 0] > result.params[0, 0]
