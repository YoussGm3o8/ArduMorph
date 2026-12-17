"""Plant model of the tuner (ardumorph.sim)."""

from pathlib import Path

import numpy as np

from ardumorph import sim


def test_heli_plant_has_the_flapping_of_the_sitl_rotor():
    """Single-rotor heli roll and pitch: servo lag, then the tip-path plane with the flapping lag, driven back by the body rate
    (sitl._HeliRotor): rate / command = ka / ((tau_s s + 1)(tau_f s^2 + s + damping)). The flap and the hub make a
    resonance near 7 Hz on heli500 that a single lumped lag does not have."""
    from ardumorph import physics, tune
    from ardumorph.spec import load_spec

    v = physics.analyze(load_spec(Path(__file__).parent.parent / "examples/heli500.toml"))
    p = tune.axis_plants(v, v.min)[:1].replace(delay=np.zeros(1), gyro_hz=np.full(1, 1000.0), notch_hz=np.zeros(1))
    assert p.tau_flap is not None and 0 < p.tau_flap[0] < p.tau_m[0]
    dt = 1 / 4000
    f = np.array([1.0, 3.0, 5.0, 7.0, 10.0])
    r = sim.plant_response(sim.discretize(p, dt), np.exp(2j * np.pi * f * dt)).u_gyro[0]
    s = 2j * np.pi * f
    tau_s, tau_f, ka, damp = p.tau_m[0] - p.tau_flap[0], p.tau_flap[0], p.ka[0], p.damping[0]
    exact = ka / ((tau_s * s + 1) * (tau_f * s**2 + s + damp))
    gyro = (2 * np.pi * 1000) ** 2 / (s**2 + np.sqrt(2) * 2 * np.pi * 1000 * s + (2 * np.pi * 1000) ** 2)
    assert np.abs(20 * np.log10(np.abs(r / (exact * gyro)))).max() < 0.3
    assert np.abs(np.angle(r / (exact * gyro), deg=True)).max() < 5
    lumped = ka / ((p.tau_m[0] * s + 1) * (s + damp))
    assert 20 * np.log10(np.abs(exact[3] / lumped[3])) > 3  # the resonance that the lumped model missed
