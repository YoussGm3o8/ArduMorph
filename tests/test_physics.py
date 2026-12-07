"""Layer 1 checks against closed-form cases (paper Phase 1: error < 2 %)."""

import copy
import math
import tomllib
from pathlib import Path

import numpy as np
import pytest

from ardumorph.physics import G, analyze, effectiveness, mass_properties, mixer_factors
from ardumorph.spec import SpecError, load_spec, parse_spec

EXAMPLES = sorted(Path(__file__).parent.parent.glob("examples/*.toml"))


def layout(positions, spins, **frame):
    """A vehicle with point-mass rotors only, so inertia has a closed form."""
    d = dict(
        prop=dict(diameter_in=10, pitch_in=4.5, blades=2, mass_kg=0.01),
        motor=dict(kv=920, resistance_ohm=0.12, no_load_current_a=0.5, mass_kg=0.09, stator_diameter_mm=22),
        battery=dict(cells=4, mass_kg=0.4, position_m=[0, 0, 0], size_m=[1e-6] * 3),
        mass=dict(min_kg=0.4 + 0.1 * len(positions) + 0.2, max_kg=1.5, arm_kg=0.0, body_size_m=[1e-6] * 3,
                  payload_position_m=[0, 0, 0], payload_size_m=[1e-6] * 3),
        motors=[dict(position_m=list(p), spin=s) for p, s in zip(positions, spins)],
    )
    if frame:
        d["frame"] = frame
    return parse_spec(d)


def ring(n, radius, start_deg=0.0):
    ang = np.radians(start_deg + 360 / n * np.arange(n))
    return [(radius * math.cos(a), radius * math.sin(a), 0.0) for a in ang]


GEOMETRIES = {
    "quad_x": (ring(4, 0.25, 45), ["ccw", "cw", "ccw", "cw"]),
    "quad_plus": (ring(4, 0.25), ["cw", "ccw", "cw", "ccw"]),
    "hexa": (ring(6, 0.3, 30), ["cw", "ccw"] * 3),
    "octa": (ring(8, 0.4, 22.5), ["cw", "ccw"] * 4),
    "deadcat": ([(0.12, 0.2, 0), (-0.18, 0.15, 0), (-0.18, -0.15, 0), (0.12, -0.2, 0)], ["ccw", "cw", "ccw", "cw"]),
    "x8_coax": (ring(4, 0.3, 45) + [(x, y, 0.08) for x, y, _ in ring(4, 0.3, 45)],
                ["ccw", "cw", "ccw", "cw", "cw", "ccw", "cw", "ccw"]),
}


@pytest.mark.parametrize("name", GEOMETRIES)
def test_mixer_makes_pure_axis_moments(name):
    spec = layout(*GEOMETRIES[name])
    v = analyze(spec)
    b = effectiveness(spec, v.prop, v.min.cg, v.derate)
    wrench = b @ v.factors  # column j = moment and force from the factor pattern of axis j
    scale = np.abs(np.diag(wrench))
    off_diagonal = np.abs(wrench - np.diag(np.diag(wrench))) / scale[None, :]
    assert off_diagonal.max() < 0.02
    assert np.abs(v.factors[:, :3]).max() == pytest.approx(0.5)
    assert v.factors[:, 3].max() == pytest.approx(1.0)
    # hover thrust equals weight
    lift = b[3] @ v.prop.thrust(v.min.hover * v.factors[:, 3])
    assert lift == pytest.approx(v.min.mass * G, rel=0.02)


@pytest.mark.parametrize("name", ["quad_x", "quad_plus", "hexa", "octa"])
def test_inertia_of_point_mass_ring(name):
    positions, spins = GEOMETRIES[name]
    spec = layout(positions, spins)
    _, cg, inertia = mass_properties(spec, 0.0)
    n, r, m = len(positions), np.hypot(*positions[0][:2]), 0.1
    assert np.allclose(cg, 0, atol=1e-9)
    assert np.diag(inertia) == pytest.approx([n * m * r * r / 2, n * m * r * r / 2, n * m * r * r], rel=0.02)


def test_standard_frame_order_is_checked():
    positions, spins = GEOMETRIES["quad_x"]
    with pytest.raises(SpecError, match="does not match frame"):
        analyze(layout(positions, spins, **{"class": 1, "type": 1}))
    good = [(0.18, 0.18, 0), (-0.18, -0.18, 0), (0.18, -0.18, 0), (-0.18, 0.18, 0)]
    v = analyze(layout(good, ["ccw", "ccw", "cw", "cw"], **{"class": 1, "type": 1}))
    assert np.allclose(np.abs(v.factors[:, :3]), 0.5)


def test_payload_changes_mass_case():
    v = analyze(layout(*GEOMETRIES["quad_x"]))
    assert v.max.hover > v.min.hover
    assert v.max.twr < v.min.twr


def test_measured_thrust_calibrates_model():
    d = copy.deepcopy(GEOMETRIES["quad_x"])
    spec = layout(*d)
    spec.thrust_max = 9.0
    from ardumorph.physics import propulsion
    prop = propulsion(spec)
    assert prop.k_t * prop.omega(1.0) ** 2 == pytest.approx(9.0, rel=1e-3)


def test_vehicle_that_cannot_hover_is_rejected():
    spec = layout(*GEOMETRIES["quad_x"])
    spec.mass_max = 30.0
    with pytest.raises(SpecError, match="cannot lift"):
        analyze(spec)


@pytest.mark.parametrize("path", EXAMPLES, ids=lambda p: p.stem)
def test_examples_load(path):
    v = analyze(load_spec(path))
    assert 0 < v.min.hover < v.max.hover
    assert np.all(v.min.invariants > 0)


def test_measured_inertia():
    spec = load_spec(EXAMPLES[0])
    mass, cg, model = mass_properties(spec, 0.0)
    payload = spec.mass_max - spec.mass_min
    full = mass_properties(spec, payload)[2]
    spec.inertia = np.diag(model).copy()  # the modelled values change nothing
    np.testing.assert_allclose(mass_properties(spec, payload)[2], full, rtol=1e-9, atol=1e-12)
    spec.inertia = np.diag(model) * 1.2
    np.testing.assert_allclose(np.diag(mass_properties(spec, 0.0)[2]), np.diag(model) * 1.2)
    # the payload adds the same inertia
    np.testing.assert_allclose(mass_properties(spec, payload)[2] - full, model * 0.2, atol=1e-12)

    spec.inertia = np.diag(model) * 1000  # wrong unit
    with pytest.raises(SpecError, match="times the model value"):
        mass_properties(spec, 0.0)
    d = tomllib.loads(EXAMPLES[0].read_text(encoding="utf8"))
    d["mass"]["inertia_kgm2"] = (np.diag(model) * 1.2).tolist()
    np.testing.assert_allclose(np.diag(mass_properties(parse_spec(d), 0.0)[2]), np.diag(model) * 1.2)
