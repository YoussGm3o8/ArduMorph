"""Three-axis loop model: it must give the single-axis model when the axes are independent."""

import dataclasses
from pathlib import Path

import numpy as np
import pytest

from ardumorph import coupled, flight, sim, tune
from ardumorph.physics import analyze
from ardumorph.spec import load_spec

EXAMPLES = Path(__file__).parent.parent / "examples"
PARAMS = np.array([[0.08, 0.6, 0.004, 22.0, 0.0, 4.5], [0.06, 0.5, 0.003, 22.0, 0.0, 4.5], [0.6, 0.5, 0.0, 0.0, 15.0, 6.0]])


@pytest.fixture(scope="module")
def wing45():
    return analyze(load_spec(EXAMPLES / "wing45.toml"))


def test_independent_axes_give_the_single_axis_plant(wing45):
    plant = tune.axis_plants(wing45, wing45.min)
    a, b = np.zeros((8, 8)), np.zeros((8, 4))
    b[3:6, :3] = np.diag(plant.ka)  # rate' = ka * command: the hover model of sim.py
    trim = flight.Trim(0.0, 0.0, 0.0, 0.0, wing45.min.hover, np.zeros(3), a, b)
    single = sim.plant_response(sim.discretize(plant), tune.Z)
    eff = coupled.effective(coupled.coupled(plant, [trim], tune.Z), plant, PARAMS, tune.Z)
    for name in ("u_gyro", "u_angle", "d_gyro", "d_angle", "n_gyro"):
        assert np.allclose(getattr(eff, name), getattr(single, name), rtol=2e-3, atol=1e-6), name


def test_other_loops_change_the_plant_in_forward_flight(wing45):
    trim = flight.trim(wing45, 14.0)
    plant = coupled.point_plants(wing45, wing45.min, trim)
    assert plant.ka[0] < 0.8 * wing45.min.ka[0]  # less roll authority than in hover
    c = coupled.coupled(plant, [trim], tune.Z)
    eff = coupled.effective(c, plant, PARAMS, tune.Z)
    alone = c.u_gyro[0, :, 0, 0]  # roll with the pitch and yaw loops open
    k = int(np.argmin(np.abs(tune.FREQ_HZ - 1.0)))
    assert abs(eff.u_gyro[0, k] / alone[k] - 1) > 0.2  # the yaw loop changes the roll plant at 1 Hz
    k = int(np.argmin(np.abs(tune.FREQ_HZ - 40.0)))
    assert abs(eff.u_gyro[0, k] / alone[k] - 1) < 0.02  # not at 40 Hz
    pm, gm, _ = tune.margins(sim.loop_gain(plant, PARAMS, eff, tune.Z))
    assert (pm > 20).all() and (gm > 3).all()


def test_stability_of_the_three_loops(wing45):
    # independent axes: the same answer as the single-axis test of tune.margins, for stable and for unstable gains
    plant = tune.axis_plants(wing45, wing45.min)
    a, b = np.zeros((8, 8)), np.zeros((8, 4))
    b[3:6, :3] = np.diag(plant.ka)
    hover = flight.Trim(0.0, 0.0, 0.0, 0.0, wing45.min.hover, np.zeros(3), a, b)
    response = sim.plant_response(sim.discretize(plant), tune.Z)
    tuned = tune.tune(plant, iters=120).params
    for scale, expected in ((1.0, True), (12.0, False)):
        gains = tuned * np.array([scale, 1, 1, 1, 1, 1.0])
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
    assert not coupled.stable(c, plant, tuned * np.array([30.0, 1, 1, 1, 1, 1]), poles)[0]


def test_rigid_body_rates_equal_the_direct_solve(wing45):
    """coupled._rates by the eigenvectors, and by a solve when they are not independent (a Jordan block)."""
    t = flight.trim(wing45, 14.0)
    s = np.log(coupled.ZS[::50]) / sim.DT
    jordan = np.zeros((8, 8))
    jordan[3, 4] = 1.0  # the roll rate integrates the pitch rate: two equal eigenvalues, one eigenvector
    for a in (t.a, jordan):
        rhs = np.zeros((8, 6))
        rhs[:, :3], rhs[3:6, 3:] = t.b[:, :3], np.eye(3)
        expected = np.linalg.solve(s[:, None, None] * np.eye(8) - a, rhs)[:, 3:6]
        assert coupled._rates(dataclasses.replace(t, a=a), s, True) == pytest.approx(expected, rel=1e-9, abs=1e-12 * np.abs(expected).max())


def test_tune_in_forward_flight(wing45):
    points = [(case, flight.trim(wing45, speed, payload)) for case, payload in ((wing45.min, 0.0), (wing45.max, wing45.spec.mass_max - wing45.spec.mass_min))
              for speed in (0.0, 14.0)]
    coupling = coupled.Coupling(wing45, points, pair=[2, 3, 0, 1])
    q = coupling.problem()
    result = tune.tune(coupling.plant, iters=150, q=q)
    assert result.ok.all(), (result.pm, result.gm, result.pm_cross, result.gm_cross)
    assert (result.pm >= tune.PM_LIMIT).all() and (result.gm >= tune.GM_LIMIT).all()
    again = tune.check(coupling.plant, result.params, q=q)
    assert np.allclose(again.pm, result.pm, atol=1e-3) and again.ok.all()
    # roll at minimum mass: less authority at 14 m/s, so a higher rate P than in hover
    assert result.params[3, 0] > result.params[0, 0]


@pytest.fixture(scope="module", params=["symmetric", "all axes", "tandem"])
def forward_flight(wing45, request):
    """A symmetric wing: the step works on roll-yaw and pitch apart. With a small roll-pitch coupling: on all three axes,
    on one flight condition at a time, in threads. Tandem: two wings in a row, symmetric, with the downwash of the front wing."""
    v = analyze(load_spec(EXAMPLES / "tandem.toml")) if request.param == "tandem" else wing45
    points = [(case, flight.trim(v, speed, payload)) for case, payload in ((v.min, 0.0), (v.max, v.spec.mass_max - v.spec.mass_min))
              for speed in (0.0, 14.0)]
    coupling = coupled.Coupling(v, points, pair=[2, 3, 0, 1])
    if request.param == "all axes":
        for c in (coupling.nominal, coupling.robust):
            for x in (c.u_gyro, c.u_angle, c.d_gyro, c.d_angle):
                x[..., 0, 1] += 0.05 * x[..., 0, 0]
                x[..., 1, 0] += 0.05 * x[..., 1, 1]
        monkeypatch = pytest.MonkeyPatch()
        monkeypatch.setattr(coupled, "CHUNK", 1)
        q = coupling.problem()
        monkeypatch.undo()
        return coupling, q
    return coupling, coupling.problem()


@pytest.mark.parametrize("scale", [[1, 1, 1, 1, 1, 1], [2.5, 1, 1, 1, 1, 1], [0.4, 1, 1, 1, 1, 1], [1, 1, 3, 1, 1, 1], [1, 1, 1, 1, 1, 3]])
def test_the_coupled_hand_gradient_equals_the_gradient_of_pytorch(forward_flight, scale):
    """Coupling._step against the effective plants and autograd. At 14 m/s the wing couples roll and yaw."""
    pytest.importorskip("torch")
    coupling, q = forward_flight
    lo, hi = tune.bounds(coupling.plant.yaw)
    z = tune.encode(tune.initial_guess(coupling.plant) * np.array(scale), lo, hi)
    now, loss, gradient = q.step(tune.decode(z, hi), hi)
    exact = tune.check(coupling.plant, tune.decode(z, hi), q=dataclasses.replace(q, step=None), contour=False)  # the slow path
    assert loss == pytest.approx(tune._loss(q, tune.decode(z, hi)), rel=1e-10)
    for name in ("pm", "gm", "pm_cross", "gm_cross", "ok", "cost"):
        assert getattr(now, name) == pytest.approx(getattr(exact, name), rel=1e-10), name
    torch = tune._backward(q, z, hi, "cpu")
    for row, expected in zip(gradient, torch):
        assert row == pytest.approx(expected, rel=1e-7, abs=1e-9 * np.abs(expected).max())


def test_coupled_propagates_custom_dt():
    import tomllib
    from ardumorph import export
    from ardumorph.spec import parse_spec

    d = tomllib.loads((EXAMPLES / "wing45.toml").read_text())
    d["controller"] = {"loop_hz": 200}
    v = analyze(parse_spec(d))
    assert v.dt == pytest.approx(1 / 200.0)
    points = [(case, flight.trim(v, speed, payload)) for case, payload in ((v.min, 0.0), (v.max, v.spec.mass_max - v.spec.mass_min))
              for speed in (0.0, 14.0)]
    coupling = coupled.Coupling(v, points, pair=[2, 3, 0, 1])
    assert coupling.dt == pytest.approx(1 / 200.0)
    q = coupling.problem()
    result = tune.tune(coupling.plant, iters=120, q=q)
    assert result.ok.all(), (result.pm, result.gm)
    again = tune.check(coupling.plant, result.params, q=q)
    assert np.allclose(again.pm, result.pm, atol=1e-3)
    fw = export.firmware_values(v, export.fixed(v) | export.scheduled(v, v.min, result.params[:3]))
    assert fw["SCHED_LOOP_RATE"] == 200



def test_the_coupled_cost_has_the_loop_rate_scale_of_the_single_axis_cost():
    """tune.py scales the gyro noise by DT / dt and the command slew by (DT / dt)^2, so the cost does not depend on the loop
    rate. Before, Coupling._step did not: at 200 Hz the coupled loss was not the loss of tune._loss."""
    import tomllib

    from ardumorph.spec import parse_spec

    d = tomllib.loads((EXAMPLES / "wing45.toml").read_text())
    d["controller"] = {"loop_hz": 200}
    v = analyze(parse_spec(d))
    points = [(case, flight.trim(v, speed, payload)) for case, payload in ((v.min, 0.0), (v.max, v.spec.mass_max - v.spec.mass_min))
              for speed in (0.0, 14.0)]
    coupling = coupled.Coupling(v, points, pair=[2, 3, 0, 1])
    q = coupling.problem()
    _, hi = tune.bounds(coupling.plant.yaw)
    params = tune.initial_guess(coupling.plant)
    _, loss, _ = q.step(params, hi)
    assert loss == pytest.approx(tune._loss(q, params), rel=1e-10)
