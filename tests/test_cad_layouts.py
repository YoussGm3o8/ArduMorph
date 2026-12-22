"""STEP import of multirotors that are made here: the layout, the names of the parts and the axes of the CAD file. No CAD library is necessary."""

import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from conftest import example, obj_points
from test_cad_vtol import turn

from ardumorph import cad, cli, gazebo_export, look
from ardumorph.physics import mass_properties
from ardumorph.spec import load_spec, parse_spec

INCH = 0.0254


def ring(count, arm, first=0.0):
    return [(arm * math.cos(a), arm * math.sin(a), 0.0) for a in math.radians(first) + 2 * math.pi * np.arange(count) / count]


def hub(diameter):
    return look.turned([(-0.02 * diameter, 0.001), (-0.02 * diameter, 0.05 * diameter), (0.02 * diameter, 0.05 * diameter), (0.02 * diameter, 0.001)])


def multirotor(at, inches=10.0, blades=3, phase=0.0, names="propeller", split=False, lean=0.0):
    """A body and a propeller at each place. split: the hub and each blade are parts. lean: deg, the propellers tilt out."""
    d = inches * INCH
    out = [cad.Part("frame", ("vehicle",), look.block((0.1, 0.06, 0.03)) - (0, 0, 0.05), (0.2, 0.2, 0.2))]
    for x, y, z in at:
        about = turn(math.degrees(math.atan2(y, x)) - 90, "z") @ turn(-lean, "x")
        mesh = look.blades(d, 0.45 * d, blades, 1) @ (about @ turn(phase, "z")).T
        for points in ([*np.split(mesh, blades), hub(d) @ about.T] if split else [np.concatenate([mesh, hub(d) @ about.T])]):
            out.append(cad.Part(names, ("vehicle",), points + (x, y, z), (0.1, 0.1, 0.1)))
    return out


@pytest.fixture
def read(monkeypatch):
    def run(parts, **how):
        monkeypatch.setattr(cad, "parts", lambda path: tuple(parts))
        return cad.read("drone.step", **how)
    return run


@pytest.mark.parametrize("phase", range(0, 120, 10))
def test_propellers_that_are_near_stay_separate(read, phase):
    """The boxes around two propellers can overlap when the propellers do not."""
    octa = read(multirotor(ring(8, 0.35), phase=phase))
    assert len(octa.rotors) == 8 and octa.frame["class"] == 3 and octa.prop_in == pytest.approx(10, abs=0.2)
    quad = read(multirotor(ring(4, 0.11), inches=5, phase=phase))
    assert len(quad.rotors) == 4 and quad.frame["class"] == 1 and quad.prop_in == pytest.approx(5, abs=0.1)


def test_the_two_propellers_of_a_tilted_coaxial_pair_stay_separate(read):
    g = read(multirotor([(x, y, z) for x, y, _ in ring(4, 0.3, 45) for z in (0, -0.05)], lean=15), front_deg=0)
    assert len(g.rotors) == 8 and g.prop_in == pytest.approx(10, abs=0.2)


@pytest.mark.parametrize("inches", [3, 10, 28])
@pytest.mark.parametrize("phase", [0, 35])
def test_the_blades_and_the_hub_are_one_propeller(read, inches, phase):
    g = read(multirotor(ring(4, 0.6 * inches * INCH * 1.5, 45), inches=inches, phase=phase, split=True))
    assert len(g.rotors) == 4 and g.blades == 3 and g.prop_in == pytest.approx(inches, rel=0.02)


def test_a_small_part_with_the_name_of_a_propeller_is_not_a_propeller(read):
    screw = cad.Part("prop M3", ("vehicle",), look.block((0.003, 0.003, 0.02)) - (0, 0, 0.09), (0.5, 0.5, 0.5))
    g = read([*multirotor(ring(4, 0.25, 45)), screw])
    assert len(g.rotors) == 4 and any(p.name == "prop M3" for p in g.body)


@pytest.mark.parametrize("name, is_one", [
    ("propeller <1>", True), ("Prop_CW", True), ("rotor 2", True), ("propulsion", False), ("prop guard", False), ("motor mount", False), ("propeller nut", False),
    ("Quadrotor", False), ("Multirotor v2", False), ("Tiltrotor", False), ("Propane tank", False), ("property", False), ("proportional", False),
    ("Guard for prop", False), ("rotor arm 1", False), ("rotor_arm", False), ("motor 1 propeller", True), ("arm 1 prop", True), ("Multirotor propeller", True),
    ("Product 4 prop", True)])
def test_the_names_of_propellers(name, is_one):
    assert bool(cad._is_propeller(name)) == is_one


@pytest.mark.parametrize("vehicle", ["Quadrotor", "5in prop quad", "Multirotor v2"])
def test_the_name_of_the_vehicle_does_not_name_its_parts(read, vehicle):
    parts = multirotor(ring(4, 0.25, 45), names="Part 1")
    for p in parts:
        p.path = (vehicle, "all")
    others = [cad.Part(name, ("x", "all"), look.block((0.02, 0.02, 0.02)) + at, (0, 0, 0)) for name, at in
              (("Propane tank", (0, 0, -0.2)), ("rotor arm 1", (0.2, 0, -0.1)), ("Guard for prop", (0, 0.2, -0.1)))]
    g = read([*parts, *others])  # no name tells the propellers: the twist of the blades finds them
    assert len(g.rotors) == 4 and g.prop_in == pytest.approx(10, abs=0.2)
    for p in (*parts, *others):
        p.path = (vehicle,)
    for p in parts[1:]:
        p.path = (vehicle, "propeller")
    parts.append(cad.Part("prop guard", (vehicle, "propeller"), look.block((0.3, 0.01, 0.01)) + (0.3, 0.177, 0), (0, 0, 0)))
    g = read([*parts, *others])
    assert len(g.rotors) == 4 and g.prop_in == pytest.approx(10, abs=0.2)


def test_a_name_with_only_digits_and_the_numbers_of_parts(read):
    parts = multirotor(ring(4, 0.25, 45), names="HQ 5045")
    assert len(read(parts, propellers="5045").rotors) == 4
    assert len(read(parts, propellers="2, 3 4,5").rotors) == 4


@pytest.mark.parametrize("vertical", [0, 1, 2])
def test_the_vertical_axis_comes_from_the_propellers_and_the_front_from_the_cad_x_axis(read, vertical):
    """The nose is at 0 deg: the CAD X axis, or Y when X is up."""
    first = np.eye(3)[int(vertical == 0)]
    cad_axes = np.stack([first, np.cross(np.eye(3)[vertical], first), np.eye(3)[vertical]], 1)
    parts = multirotor([(0.2, 0.2, 0), (0.2, -0.2, 0), (-0.2, 0.1, 0), (-0.2, -0.1, 0)], inches=6)  # the front is the wide side
    parts.append(cad.Part("mast", ("vehicle",), look.block((0.05, 0.05, 0.6)), (0, 0, 0)))  # the vehicle is not flat
    for p in parts:
        p.points = p.points @ cad_axes.T
    g = read(parts, front_deg=0)
    assert all(r.axis[2] > 0.999 for r in g.rotors)
    assert np.array([r.position[:2] for r in g.rotors]) == pytest.approx(np.array([(0.2, 0.2), (0.2, -0.2), (-0.2, 0.1), (-0.2, -0.1)]), abs=0.003)
    assert g.lowest == pytest.approx(-0.3, abs=0.005)


def test_a_coaxial_pair_turns_in_opposite_directions(read):
    at = [(x, y, z) for x, y, _ in ring(4, 0.3, 45) for z in (0, -0.05)]
    g = read(multirotor(at), front_deg=20)
    assert g.frame is None and len(g.motors) == 8
    for m in g.motors:
        other = next(o for o in g.motors if o is not m and np.linalg.norm(np.subtract(o["position_m"], m["position_m"])[:2]) < 0.01)
        assert {m["spin"], other["spin"]} == {"cw", "ccw"}


@pytest.mark.parametrize("count, first, cls, typ", [(4, 0, 1, 0), (4, 45, 1, 1), (6, 0, 2, 0), (6, 30, 2, 1), (8, 0, 3, 0), (8, 22.5, 3, 1), (3, 60, 7, 0)])
def test_the_command_prints_the_motors_that_it_writes(read, tmp_path, capsys, count, first, cls, typ):
    read(multirotor(ring(count, 0.5, first)), front_deg=0)
    base = gazebo_export.Path(__file__).parent.parent / "examples" / "quad10.toml"
    cli.main(["step", "drone.step", "--spec", str(base), "--front-deg", "0", "-o", str(tmp_path / "new.toml")])
    spec = load_spec(tmp_path / "new.toml")
    assert (spec.frame_class, spec.frame_type) == (cls, typ)
    lines = [line for line in capsys.readouterr().out.splitlines() if line.startswith("motor at")]
    assert lines == [f"motor at {[round(float(v), 4) for v in r.position]} m, spin {'ccw' if r.spin > 0 else 'cw'}" for r in spec.rotors]


def test_a_y6_with_equal_angles_uses_the_mix_of_ardupilot(read):
    """The factors of the Y6B mix balance the thrust, the roll, the pitch and the yaw of arms at 60, 180 and -60 deg. The motors have their real positions."""
    parts = multirotor([(x, y, z) for x, y, _ in ring(3, 0.3, 30) for z in (0, -0.06)])
    g = read(parts)
    assert g.frame == {"class": 5, "type": 10} and g.front_deg == pytest.approx(90, abs=0.5)
    spec = parse_spec(cad.apply(example("quad10"), g))
    assert (spec.frame_class, spec.frame_type) == (5, 10)
    from ardumorph.frames import STANDARD_FRAMES
    for r, (roll, pitch, yaw, _, _, lower, _) in zip(spec.rotors, STANDARD_FRAMES[5, 10], strict=True):
        assert r.position == pytest.approx([0.3 * pitch, -0.3 * math.sin(math.pi / 3) * roll, 0.06 * lower], abs=0.003) and r.spin == yaw
    mix = np.array([row[:3] for row in STANDARD_FRAMES[5, 10]])
    torque = np.array([[-r.position[1], r.position[0], r.spin, 1] for r in spec.rotors])
    effect = mix.T @ torque
    assert np.abs(effect[:, :3] - np.diag(np.diag(effect[:, :3]))).max() < 0.02 and np.abs(effect[:, 3]).max() < 1e-9 and (np.diag(effect) > 0).all()


@pytest.mark.parametrize("spacing", [0.05, 0.12])
def test_the_propellers_stay_on_their_motors_in_height(read, tmp_path, spacing):
    """A frame gives the lower motors a height of its own; the picture keeps the height of the STEP file."""
    parts = multirotor([(x, y, z) for x, y, _ in ring(4, 0.3, 45) for z in (0, -spacing)])
    shape = read(parts)
    d = cad.apply(example("quad10"), shape)
    d["mass"] |= {"min_kg": 2.0, "max_kg": 2.5}
    spec = parse_spec(d)
    model = gazebo_export.export(spec, tmp_path, shape=shape)["model"]
    root = ET.parse(model).getroot()
    for i, rotor in enumerate(spec.rotors):
        z = float(root.find(f".//link[@name='rotor_{i}']/pose").text.split()[2])
        points = obj_points(model.parent / "meshes" / f"rotor_{i}.obj")
        wanted = -spacing if rotor.position[2] > 0 else 0.0
        assert z + (points[:, 2].min() + points[:, 2].max()) / 2 == pytest.approx(wanted, abs=0.003)


def test_a_tilted_propeller_is_square_to_its_motor(read, tmp_path):
    shape = read(multirotor(ring(4, 0.3, 45), lean=15))
    assert shape.frame is None and all("axis" in m for m in shape.motors)
    spec = parse_spec(cad.apply(example("quad10"), shape))
    model = gazebo_export.export(spec, tmp_path, shape=shape)["model"]
    for i in range(4):
        assert np.ptp(obj_points(model.parent / "meshes" / f"rotor_{i}.obj")[:, 2]) < 0.06 * 10 * INCH


def test_the_values_of_the_old_frame_go(read):
    d = example("quad5")
    d["motor"]["tau_s"], d["mass"]["inertia_kgm2"] = 0.02, [0.002, 0.002, 0.003]
    new = cad.apply(d, read(multirotor(ring(4, 0.6, 45), inches=15)))
    assert "tau_s" not in new["motor"] and not {"inertia_kgm2", "arm_kg", "body_size_m"} & new["mass"].keys()
    plain = {"name": "x", "mass": {"min_kg": 0.65}, **{k: new[k] for k in ("frame", "motor", "prop")}, "battery": d["battery"]}
    assert mass_properties(parse_spec(new), 0)[2][2, 2] == pytest.approx(mass_properties(parse_spec(plain), 0)[2][2, 2])
    same = cad.apply(example("quad10"), read(multirotor(ring(4, 0.25, 45))))
    assert same["mass"] == example("quad10")["mass"]  # the same size: the measured values stay
