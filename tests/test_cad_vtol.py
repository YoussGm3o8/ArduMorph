"""STEP import of a tiltrotor whose parts have no useful names. The vehicle is made here, in CAD axes with the nose along +Y."""

import math
import tomllib
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from conftest import example

from ardumorph import cad, gazebo_export, look
from ardumorph.physics import analyze
from ardumorph.spec import SpecError, parse_spec, to_toml

D = 0.33  # m, propeller diameter
LEAN = 67.5  # deg, the front motors in the CAD file: between hover and cruise


def turn(deg, axis):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array({"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis])


def propeller(mirrored=False, diameter=D, pitch=0.15):
    """Two blades and a hub about +z. mirrored: the second blade is a mirror image, as in a CAD file that only has to look right."""
    blades = look.blades(diameter, pitch, 2, 1)
    if mirrored:
        one = blades[: len(blades) // 2]
        blades = np.concatenate([one, (one * (-1, 1, 1))[:, ::-1]])
    return np.concatenate([blades, look.turned([(-0.006, 0.001), (-0.006, 0.012), (0.006, 0.012), (0.006, 0.001)])])


def tiltrotor(lean=LEAN):
    """The parts, and where the hover position of the front propellers is: the hinge is in the middle of the mount."""
    parts = []

    def add(mesh, at=(0, 0, 0), about=np.eye(3)):
        parts.append(cad.Part("Part 1", (), mesh @ about.T + at, (0.6, 0.6, 0.6)))

    forward = turn(-lean, "x")
    for x in (-0.25, 0.25):
        hinge = np.array([x, 0.42, 0.0])
        add(propeller(mirrored=True), hinge + forward @ (0, 0, 0.04), forward)
        add(look.turned([(-0.03, 0.02), (-0.01, 0.02)]), hinge + forward @ (0, 0, 0.04), forward)  # motor
        add(look.block((0.03, 0.03, 0.02)), hinge, forward)  # mount
        add(look.block((0.01, 0.30, 0.01)), (x, 0.23, -0.02))  # boom
    add(propeller(mirrored=True), (0, -0.20, 0.03))
    add(look.turned([(-0.03, 0.02), (-0.01, 0.02)]), (0, -0.20, 0.03))
    line = np.array([[x, 0.15, -0.02] for x in np.linspace(0.6, -0.6, 9)])
    add(look.wing(line, np.array([0, 1.0, 0]), 0.18))
    line = np.array([[x, -0.52, -0.02] for x in np.linspace(0.18, -0.18, 5)])
    add(look.wing(line, np.array([0, 1.0, 0]), 0.10))
    # a fin: 100 mm at the bottom, 40 mm at the top, 120 mm high, with a vertical trailing edge, on a clamp
    add(look.loft([np.array([[0.005, 0, z], [0, chord, z], [-0.005, 0, z]]) + (0, -0.55, 0) for z, chord in ((-0.01, 0.10), (0.11, 0.04))]))
    add(look.block((0.04, 0.08, 0.025)), (0, -0.50, -0.02))
    add(look.block((0.10, 0.40, 0.10)), (0, 0.18, 0))  # fuselage
    add(look.block((0.01, 0.65, 0.01)), (0, -0.25, -0.02))  # tail boom
    for x in (-0.1, 0.1):
        add(look.block((0.01, 0.2, 0.05)), (x, 0.2, -0.08))
    for y in np.linspace(-0.05, 0.25, 6):
        add(look.block((0.004, 0.17, 0.02)), (y, 0.12, -0.02))  # ribs: thin and long, but not propellers
    return tuple(parts)


@pytest.fixture
def drone(monkeypatch):
    monkeypatch.setattr(cad, "parts", lambda path: tiltrotor())
    return cad.read("drone.step")


@pytest.mark.parametrize("mirrored", [False, True])
def test_the_axis_of_a_propeller_with_mirrored_blades(mirrored):
    about = turn(-LEAN, "x") @ turn(25, "z")
    r = cad._rotor(propeller(mirrored) @ about.T + (1, 2, 3))
    assert abs(r.axis @ about[:, 2]) > math.cos(math.radians(0.5))
    assert r.position == pytest.approx([1, 2, 3], abs=0.004) and r.blades == 2 and r.diameter == pytest.approx(D, rel=0.03)


def test_propellers_without_a_name_are_found_by_their_twist(drone):
    assert len(drone.rotors) == 3 and drone.prop_in == pytest.approx(13, abs=0.3)
    assert drone.tilted == [math.isclose(abs(r.position[1]), 0.25, abs_tol=0.01) for r in drone.rotors]


def test_the_tilted_motors_go_up_about_their_hinge(drone):
    """The nose is where the motors tilt to. In hover each propeller is over its hinge, and its motor is below it."""
    assert drone.front_deg == pytest.approx(90, abs=0.5)
    front = [r for r, t in zip(drone.rotors, drone.tilted) if t]
    rear = next(r for r, t in zip(drone.rotors, drone.tilted) if not t)
    assert all(r.axis[2] > 0.9999 for r in drone.rotors)
    assert [r.position[0] - rear.position[0] for r in front] == pytest.approx([0.62, 0.62], abs=0.006)
    assert [r.position[2] - rear.position[2] for r in front] == pytest.approx([0.01, 0.01], abs=0.006)
    for r, t, parts in zip(drone.rotors, drone.tilted, drone.nacelles):
        assert len(parts) == (2 if t else 0)
        for p in parts:
            assert p.high[2] < r.position[2] + 0.002 and np.linalg.norm((p.high + p.low)[:2] / 2 - r.position[:2]) < 0.004


def test_the_wing_the_tail_and_the_fin(drone):
    wing, tail, fin = drone.wings
    assert wing["span_m"] == pytest.approx(1.2, rel=0.03) and wing["area_m2"] == pytest.approx(1.2 * 0.18, rel=0.06)
    assert tail["span_m"] == pytest.approx(0.36, rel=0.06) and tail["area_m2"] == pytest.approx(0.036, rel=0.12)
    assert fin["span_m"] == pytest.approx(0.12, rel=0.2) and fin["dihedral_deg"] == 90 and fin["area_m2"] == pytest.approx(0.0084, rel=0.2)
    assert fin["sweep_deg"] == pytest.approx(math.degrees(math.atan(0.75 * 0.06 / 0.12)), abs=6)  # the quarter chord goes aft
    assert wing["position_m"][0] - tail["position_m"][0] == pytest.approx(0.67, abs=0.012)  # the quarter chords
    assert abs(wing["dihedral_deg"]) < 1 and abs(wing["sweep_deg"]) < 2


def test_the_tiltrotor_goes_into_a_specification(drone):
    d = example("tricopter_tiltrotor")
    new = cad.apply(d, drone)
    spec = parse_spec(new)
    assert spec.frame_class == 7 and spec.vtol.tilt_mask == 3 and len(spec.wings) == 3
    front, rear = spec.rotors[0].position, spec.rotors[2].position
    assert spec.rotors[0].position[1] > 0 > spec.rotors[1].position[1]  # MOT_1 is the front right motor
    # the origin is the quarter chord of the wing (y 0.15 in the CAD file); the hinges are at 0.42 and the rear motor at -0.20
    assert front[0] == pytest.approx(0.27, abs=0.012) and rear[0] == pytest.approx(-0.35, abs=0.012)
    assert spec.wings[0].position[:2] == pytest.approx([0, 0], abs=0.002) and spec.wings[0].span == pytest.approx(1.2, rel=0.03)
    assert spec.wings[2].dihedral == pytest.approx(math.pi / 2)
    assert spec.wings[0].mass == pytest.approx(d["wings"][0]["mass_kg"] * spec.wings[0].area / d["wings"][0]["area_m2"], rel=0.01)
    assert analyze(spec).min.hover > 0
    assert tomllib.loads(to_toml(new)) == new and all(type(v) is float for v in new["motors"][2]["position_m"] + [new["motors"][2]["diameter_in"]])
    with pytest.raises(SpecError, match="3 hover motors"):
        cad.apply(example("quadplane"), drone)
    with pytest.raises(SpecError, match="tricopter_tiltrotor"):  # a vehicle without wings on the screen
        cad.apply(example("tricopter"), drone)


def test_gazebo_tilts_the_motor_with_its_propeller(drone, tmp_path):
    spec = parse_spec(cad.apply(example("tricopter_tiltrotor"), drone))
    plain, shown = gazebo_export.export(spec, tmp_path / "a"), gazebo_export.export(spec, tmp_path / "b", shape=drone)
    a, b = (ET.parse(p["model"]).getroot() for p in (plain, shown))
    for tag in ("inertial", "plugin", "joint"):
        assert [ET.tostring(e) for e in a.iter(tag)] == [ET.tostring(e) for e in b.iter(tag)]
    assert len(b.findall(".//link[@name='tilt_0_link']/visual")) == 1 and not b.findall(".//link[@name='tilt_2_link']/visual")
    folder = Path(shown["model"]).parent
    assert all((folder / u.text.removeprefix(f"model://{spec.name}/")).is_file() for u in b.iter("uri"))


def test_a_file_without_propellers_still_lists_the_parts(monkeypatch):
    monkeypatch.setattr(cad, "parts", lambda path: tuple(p for p in tiltrotor() if not cad._twisted(p.points)))
    with pytest.raises(SpecError, match="The largest parts"):
        cad.read("drone.step")


def test_the_cruise_motor_of_a_quadplane_is_a_part_of_the_body(monkeypatch, tmp_path):
    parts = [p for p in tiltrotor() if not cad._twisted(p.points)]
    for x, y in ((-0.3, 0.45), (0.3, 0.45), (-0.3, -0.15), (0.3, -0.15)):
        parts.append(cad.Part("Part 1", (), propeller() + (x, y, 0.03), (0.6, 0.6, 0.6)))
    parts.append(cad.Part("Part 1", (), propeller() @ turn(-90, "x").T + (0, 0.42, 0), (0.6, 0.6, 0.6)))
    monkeypatch.setattr(cad, "parts", lambda path: tuple(parts))
    g = cad.read("drone.step", front_deg=90)
    assert len(g.rotors) == 4 and not any(g.tilted) and "cruise motor" in cad.text(g)
    spec = parse_spec(cad.apply(example("quadplane"), g))
    assert sorted(round(float(r.position[0]), 1) for r in spec.rotors) == [-0.3, -0.3, 0.3, 0.3]
    root = ET.parse(gazebo_export.export(spec, tmp_path, shape=g)["model"]).getroot()
    assert not root.findall(".//link[@name='prop_cruise']/visual")  # the body shows it
