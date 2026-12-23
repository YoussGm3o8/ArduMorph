"""The SITL plant with errors that the tuner does not know (sitl.Rough). No SITL binary is necessary."""

import math
from pathlib import Path

import numpy as np
import pytest
from conftest import example

from ardumorph import physics, sitl
from ardumorph.spec import load_spec, parse_spec

ROOT = Path(__file__).parent.parent


def test_rough_plant_has_the_drawn_errors_and_the_stated_noise():
    vehicle = physics.analyze(load_spec(ROOT / "examples" / "quad10.toml"))
    clean = sitl.Airframe(vehicle, 0.0)
    noise = sitl.Airframe(vehicle, 0.0, rough=sitl.Rough(seed=10, vibration=0.0, airframe=False))
    full, again = (sitl.Airframe(vehicle, 0.0, rough=sitl.Rough(seed=10)) for _ in range(2))

    assert noise.prop == clean.prop and np.array_equal(noise.inertia, clean.inertia)
    assert 1 <= noise.flex_hz * vehicle.arm_length / physics.FLEX_HZ_M <= 2
    assert full.prop.k_t != clean.prop.k_t and full.prop.k_t == again.prop.k_t
    ratios = []
    for seed in range(200):
        inertia = sitl.Airframe(vehicle, 0.0, rough=sitl.Rough(seed=seed)).inertia
        a, b, c = np.linalg.eigvalsh(inertia)
        assert 0 < a and c <= a + b  # a rigid body
        ratios.append(np.log(inertia.diagonal() / clean.inertia.diagonal()))
    assert np.std(ratios, axis=0) == pytest.approx([0.14, 0.14, 0.10], abs=0.03)  # roll, pitch, yaw

    samples = []
    for _ in range(4000):  # on the ground: the gyro has noise only
        noise.step(np.full(16, 1000), 1 / 1000)
        samples.append(noise.gyro)
    # 0.03 rad/s for one 400 Hz sample: the same density at the 1000 Hz of the gyro
    assert np.std(samples, axis=0) == pytest.approx(0.03 * np.sqrt(1000 / 400), rel=0.06)


@pytest.mark.parametrize("name", ["heli500", "plane"])
def test_the_rough_plant_runs_without_lift_rotors(name):
    """A helicopter and a plane have no lift rotors: the gyro noise works and the rotor tone is absent. Before, the tone
    divided by the number of rotors (ZeroDivisionError), so no perturbed plant of these frames could fly."""
    vehicle = physics.analyze(load_spec(ROOT / "examples" / f"{name}.toml"))
    af = sitl.Airframe(vehicle, 0.0, rough=sitl.Rough(seed=3))
    for _ in range(20):
        af.step(np.full(16, 1500.0), 1 / 1200)
    assert np.isfinite(af.gyro).all() and np.any(af.gyro != 0)


def test_a_centered_vtail_moves_its_halves_on_the_two_vtail_channels():
    """A V-tail on one centered wing (position y = 0, dihedral): the left half is VTAIL_LEFT (79), the right half
    VTAIL_RIGHT (80), as the firmware mixes them. Before, the whole tail was on channel 80: no differential, no yaw."""

    from ardumorph.spec import parse_spec

    raw = example("plane")
    raw["wings"] = [raw["wings"][0], {"span_m": 0.65, "area_m2": 0.11, "incidence_deg": 0.0, "dihedral_deg": 38.0,
                                      "position_m": [-0.68, 0.0, -0.05], "mass_kg": 0.08}]
    raw["surfaces"] = [{"type": "aileron", "wing": 0, "span_fraction": [0.55, 0.95], "chord_fraction": 0.22, "max_deg": 20.0, "tau_s": 0.04},
                       {"type": "ruddervator", "wing": 1, "span_fraction": [0.15, 0.95], "chord_fraction": 0.30, "max_deg": 25.0, "tau_s": 0.04}]
    af = sitl.Airframe(physics.analyze(parse_spec(raw)), 0.0)
    pwm = np.full(16, 1500.0)
    pwm[af.servo_functions[79]] = 1900.0  # the left half only
    for _ in range(400):
        _, deltas = af._step_actuators(pwm, 1 / 1200)
    d_cl = deltas[1][0]
    item = next(i for i in af._surface_items if i["kind"] == "ruddervator")
    assert np.abs(d_cl[item["left_mask"] > 0]).min() > 0.01
    assert np.all(d_cl[item["right_mask"] > 0] == 0)


def test_a_vehicle_that_touches_the_ground_with_a_lean_settles_on_its_landing_gear():
    """Before, the plant held the lean. After a hop with a CG error, the quadplane stayed at 18 deg on the ground, the controller wound
    up against it, and the vehicle did not take off again."""
    air = sitl.Airframe(physics.analyze(parse_spec(example("quadplane"))), 0.0)
    air.quat = np.array([math.cos(0.15), math.sin(0.1), math.sin(0.1), 0.0])
    air.quat /= np.linalg.norm(air.quat)
    lean = lambda: math.degrees(math.acos(min(1.0, sitl._rotation(air.quat)[2, 2])))
    before = lean()
    air.step(np.full(16, 1000.0), 1e-3)
    assert before > 15 and np.abs(air.gyro[:2]).max() > 0.1  # the gyro sees the motion
    for _ in range(3000):
        air.step(np.full(16, 1000.0), 1e-3)
    assert lean() < 0.5 and air.pos[2] == 0.0


@pytest.mark.parametrize("gust", [0.0, 0.05])
def test_a_plane_on_the_runway_keeps_its_nose_down_in_gusts(gust):
    """The CG is ahead of the main wheels, so the weight holds the nose down. Without it, the gusts turned the nose up step by step: in 2 of
    3 SITL take-offs the plane stood on its tail at 4 m/s with full throttle."""
    vehicle = physics.analyze(load_spec(ROOT / "examples" / "plane.toml"))
    plant = sitl.Airframe(vehicle, 0.0, rough=sitl.Rough(seed=10220, gust=gust))
    pwm = np.full(16, 1500.0)
    pwm[plant.servo_functions[70]] = 1000.0  # idle, the elevator is neutral
    for _ in range(8000):
        plant.step(pwm, 1e-3)
    w, x, y, z = plant.quat
    assert abs(math.degrees(math.asin(2 * (w * y - z * x)))) < 1.0


@pytest.mark.parametrize("name", ["quad5", "wing45", "plane", "quadplane", "heli500"])
@pytest.mark.parametrize("big", [1e160, math.inf, math.nan])
def test_a_plant_that_diverges_gives_nan_and_no_error(name, big):
    """The functions of math stop with an error where numpy gives inf: a tune that diverges in upset.check must fail the check, not stop predict."""
    af = sitl.Airframe(physics.analyze(parse_spec(example(name))), 0.0, rough=sitl.Rough(seed=1))
    af.pos[2], af.omega[:], af.vel[:] = -50.0, big, big
    with np.errstate(all="ignore"):
        for _ in range(50):
            af.step([1700.0, 1300.0, 1600.0] + 13 * [1500.0], 0.0025)
            af.json()
    assert not np.isfinite(af.pos).all()
