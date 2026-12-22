"""The look of the Gazebo model: visuals only, in the right place and size."""

import xml.etree.ElementTree as ET

import numpy as np
import pytest
from conftest import example, obj_points
from test_gazebo_export import _rpy_to_rot

from ardumorph import aero, gazebo_export, look
from ardumorph.spec import parse_spec

FLYABLE = ["quad10", "quad5", "hexa15", "x8_coax", "y6", "deadcat7", "tricopter", "bicopter", "heli500", "plane", "flying_wing", "quadplane", "tiltrotor", "wing45", "tandem", "tquad"]


def closed(t):
    """Each edge of the skin has a triangle on both sides, in opposite directions."""
    _, point = np.unique(np.round(t.reshape(-1, 3), 7), axis=0, return_inverse=True)
    corner = point.reshape(-1, 3)
    edges = {(int(f[k]), int(f[(k + 1) % 3])) for f in corner for k in range(3) if f[k] != f[(k + 1) % 3]}
    return all((b, a) in edges for a, b in edges)


def volume(t):
    return np.einsum("ti,ti", t[:, 0], np.cross(t[:, 1], t[:, 2])) / 6


def test_the_shapes_are_closed_and_face_out():
    for t in (look.block((0.2, 0.1, 0.05)), look.tube((0, 0, 0), (0.1, 0.2, 0.3), 0.02), look.turned([(0, 0.1), (0.1, 0.2)]), look.blades(0.25, 0.1, 2, 1), look.blades(0.25, 0.1, 3, -1)):
        assert closed(t) and volume(t) > 0
    box = look.block((0.2, 0.1, 0.05)).reshape(-1, 3)
    assert np.ptp(box, axis=0) == pytest.approx([0.2, 0.1, 0.05], rel=0.02)
    assert volume(look.tube((0, 0, 0), (0, 0, 1), 0.02)) == pytest.approx(0.02**2, rel=0.1)


@pytest.mark.parametrize("spin", [1, -1])
def test_the_blades_push_down_in_their_direction_of_rotation(spin):
    """Spin +1 is counterclockwise from above: the blade on +x moves to +y, and its leading edge there is the higher one."""
    p = look.blades(0.25, 0.12, 2, spin).reshape(-1, 3)
    p = p[(p[:, 0] > 0.06) & (p[:, 0] < 0.1)]
    ahead = p[:, 1] * spin
    assert p[ahead > np.quantile(ahead, 0.9), 2].mean() > p[ahead < np.quantile(ahead, 0.1), 2].mean() + 0.002
    assert np.abs(look.blades(0.25, 0.12, 2, spin)[..., 0]).max() == pytest.approx(0.125, abs=1e-6)


def test_the_picture_covers_each_side_of_the_battery_once():
    size = np.array([0.14, 0.045, 0.035])
    t = look.block(size, 0.25)
    places = look._texture_places(t, size, -size / 2)
    assert places.min() > -1e-6 and places.max() < 1 + 1e-6
    face = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    side = places[np.abs(face).argmax(1) == 1]
    assert side.min() < 0.05 and side.max() > 0.95


@pytest.mark.parametrize("name", FLYABLE)
def test_all_files_are_there_and_the_model_has_no_boxes_to_look_at(name, tmp_path):
    spec = parse_spec(example(name))
    written = gazebo_export.export(spec, tmp_path)
    folder, root = written["model"].parent, ET.parse(written["model"]).getroot()
    names = [v.get("name") for link in root.iter("link") for v in link.findall("visual")]
    assert len(names) == len(set(names))
    for visual in root.iter("visual"):
        assert visual.find("geometry/mesh") is not None
    files = {e.text for tag in ("uri", "albedo_map") for e in root.iter(tag)}
    assert files and all(f.startswith(f"model://{spec.name}/") and (folder / f.removeprefix(f"model://{spec.name}/")).is_file() for f in files)
    assert {f.name for f in (folder / "materials" / "textures").iterdir()} == ({"carbon.png"} if spec.wings or spec.heli else {"battery.png", "carbon.png"})
    for file in (folder / "meshes").glob("*.obj"):
        numbers = [line.split()[1:] for line in file.read_text().splitlines() if line[0] == "v"]
        assert np.isfinite(np.array([float(x) for row in numbers for x in row])).all(), file.name
    assert sum(f.stat().st_size for f in folder.rglob("*")) < 8e6


@pytest.mark.parametrize("name", [n for n in FLYABLE if n != "heli500"])
def test_each_propeller_is_on_its_motor_and_not_in_it(name, tmp_path):
    """The hub touches the end of the motor and no blade goes into it. The lower motor of a coaxial pair is over its propeller."""
    spec = parse_spec(example(name))
    folder = gazebo_export.export(spec, tmp_path)["model"].parent / "meshes"

    def heights(file):
        z = obj_points(folder / file)[:, 2]
        return z.min(), z.max()

    flipped = 0
    for i, rotor in enumerate(spec.rotors):
        propeller, tips, motor = (heights(f"rotor_{i}_{part}.obj") for part in ("blades", "tips", "motor"))
        blade = look.blades(rotor.prop_diameter or spec.prop_diameter, rotor.prop_pitch or spec.prop_pitch, 2, rotor.spin)[..., 2]
        if motor[0] > 0:
            flipped += 1
            motor, propeller, tips, blade = *((-b, -a) for a, b in (motor, propeller, tips)), -blade
        assert motor[1] == pytest.approx(propeller[0], abs=2e-5) and tips[0] > motor[1]
        assert blade.min() > motor[1]
        assert -motor[1] < 0.06 * spec.prop_diameter  # near it
    assert flipped == {"x8_coax": 4, "y6": 3}.get(name, 0)


@pytest.mark.parametrize("name", FLYABLE)
def test_the_battery_and_the_payload_do_not_float(name, tmp_path):
    spec = parse_spec(example(name))
    folder = gazebo_export.export(spec, tmp_path, payload=max(0.1, 0.5 * (spec.mass_max - spec.mass_min)))["model"].parent / "meshes"

    def box(part):
        p = obj_points(folder / f"{part}.obj")
        return p.min(0), p.max(0)

    body = [box(part) for part in ("body", "plates", "payload_mount") if (folder / f"{part}.obj").is_file()]
    for part in ("battery", "payload"):
        if part == "battery" and (spec.wings or spec.heli):
            continue  # it is in the smooth body
        low, high = box(part)
        assert any((low <= b[1] + 0.001).all() and (b[0] - 0.001 <= high).all() for b in body), part


CELL = 0.004  # m


def cells(t):
    """The numbers of the cubes with side CELL that the triangles t go through."""
    split = np.ceil(np.linalg.norm(t[:, [1, 2, 2]] - t[:, [0, 0, 1]], axis=2).max(1) / (0.5 * CELL)).astype(int).clip(1)
    split = 2 ** np.ceil(np.log2(split)).astype(int)
    out = []
    for k in np.unique(split):
        i, j = (g[np.add.outer(np.arange(k + 1), np.arange(k + 1)) <= k] / k for g in np.meshgrid(np.arange(k + 1), np.arange(k + 1), indexing="ij"))
        corner = t[split == k]
        points = corner[:, :1] + i[:, None] * (corner[:, 1:2] - corner[:, :1]) + j[:, None] * (corner[:, 2:] - corner[:, :1])
        out.append(np.unique(np.floor(points.reshape(-1, 3) / CELL).astype(np.int64) @ STEP))
    return np.unique(np.concatenate(out))


STEP = np.array([1 << 40, 1 << 20, 1])


def loose_parts(model):
    """The drawn parts that no chain of parts joins to the body: each gap is more than one or two cells."""
    parts = {}
    for link in ET.parse(model).getroot().iter("link"):
        pose = np.array((link.findtext("pose") or "0 0 0 0 0 0").split(), float)
        for visual in link.iter("visual"):
            if not visual.get("name").endswith("_disc"):
                corners = obj_points(model.parent / "meshes" / visual.findtext(".//uri").rsplit("/", 1)[1])
                parts[visual.get("name")] = cells((corners @ _rpy_to_rot(*pose[3:]).T + pose[:3]).reshape(-1, 3, 3))
    around = np.stack(np.meshgrid(*[(-1, 0, 1)] * 3), -1).reshape(-1, 3) @ STEP
    joined = [parts.pop("body" if "body" in parts else "plates")]
    for part in joined:
        near = np.unique(part + around[:, None])
        for name in [n for n, c in parts.items() if np.isin(c, near).any()]:
            joined.append(parts.pop(name))
    return sorted(parts)


@pytest.mark.parametrize("name", [*FLYABLE, "bicopter_tiltrotor", "tricopter_tiltrotor"])
def test_no_part_floats(name, tmp_path):
    """The model is one piece. Before, the wings of tandem, the skids below a smooth body and the camera were in the air."""
    assert loose_parts(gazebo_export.export(parse_spec(example(name)), tmp_path)["model"]) == []


@pytest.mark.parametrize("change", ["high wing", "tail without a fin", "two fins on the tail", "motors beyond the tips", "long tail"])
def test_no_part_floats_on_an_unusual_airframe(change, tmp_path):
    d = example("quadplane" if change != "motors beyond the tips" else "tandem")
    wing, tailplane, fin = (*d["wings"], None)[:3]
    if change == "high wing":
        wing["position_m"][2] = -0.25
    elif change == "motors beyond the tips":
        for m in d["motors"]:
            m["position_m"][1] *= 1.3
    elif change == "long tail":
        for w in (tailplane, fin):
            w["position_m"][0] -= 0.5
    elif change == "tail without a fin":
        tailplane["position_m"][2] = -0.25
        del d["wings"][2]
        d["surfaces"] = [s for s in d["surfaces"] if s["wing"] < 2]
    else:  # on the tips of the tailplane
        fin["position_m"][1] = 0.30
        d["wings"].append(fin | {"position_m": [-0.74, -0.30, -0.10]})
    assert loose_parts(gazebo_export.export(parse_spec(d), tmp_path)["model"]) == []


@pytest.mark.parametrize("name", ["plane", "flying_wing", "quadplane"])
def test_the_nose_propeller_is_ahead_of_the_wing(name, tmp_path):
    spec = parse_spec(example(name))
    written = gazebo_export.export(spec, tmp_path)
    folder = written["model"].parent / "meshes"

    def points(part):
        return obj_points(folder / f"{part}.obj")

    link = ET.parse(written["model"]).getroot().find("./model/link[@name='prop_cruise']/pose")
    blades = float(link.text.split()[0]) + points("prop_cruise_blades")[:, 2].min()  # z of the link is forward
    for part in ("wing_0", "body"):
        p = points(part)
        assert blades > p[np.abs(p[:, 1]) < 0.02 * spec.wings[0].span, 0].max(), part


def test_a_wing_is_where_the_aerodynamics_have_it(tmp_path):
    spec = parse_spec(example("flying_wing"))
    folder = gazebo_export.export(spec, tmp_path)["model"].parent
    points = obj_points(folder / "meshes" / "wing_0.obj")
    wing = spec.wings[0]
    tips = aero.span_points(wing, np.array([-0.5, 0.5])) * (1, -1, -1)
    chord = wing.area / wing.span
    for tip in tips:
        there = points[np.abs(points[:, 1] - tip[1]) < 0.02 * wing.span]
        assert there[:, 0].max() == pytest.approx(tip[0] + 0.25 * chord, abs=0.05 * chord) and there[:, 0].min() == pytest.approx(tip[0] - 0.75 * chord, abs=0.05 * chord)


def leads(points, radius, spin):
    """The edge of the blade on +x that is the first in the direction of rotation is the higher one."""
    p = points[(points[:, 0] > 0.5 * radius) & (points[:, 0] < 0.8 * radius) & (np.abs(points[:, 1]) < 0.4 * radius)]
    ahead = p[:, 1] * spin
    return p[ahead > np.quantile(ahead, 0.9), 2].mean() > p[ahead < np.quantile(ahead, 0.1), 2].mean()


def test_the_exported_blades_turn_with_their_joint(tmp_path):
    spec = parse_spec(example("quad10"))
    folder = gazebo_export.export(spec, tmp_path / "quad")["model"].parent / "meshes"
    assert {r.spin for r in spec.rotors} == {1, -1}
    for i, r in enumerate(spec.rotors):
        points = obj_points(folder / f"rotor_{i}_blades.obj")
        assert leads(points, spec.prop_diameter / 2, r.spin) and not leads(points, spec.prop_diameter / 2, -r.spin)
    spec = parse_spec(example("heli500"))
    model = gazebo_export.export(spec, tmp_path / "heli")["model"]
    root = ET.parse(model).getroot()
    for name, part in (("rotor_main", 1.0), ("rotor_tail", 0.22)):
        spin = np.sign(float(next(c for c in root.iter("control") if c.find("jointName").text == f"{name}_joint").find("multiplier").text))
        assert leads(obj_points(model.parent / "meshes" / f"{name}_blades.obj"), part * spec.heli.rotor_diameter / 2, spin), name


def test_a_wing_with_incidence_has_its_nose_up(tmp_path):
    d = example("quadplane")
    wing = d["wing"] if "wing" in d else d["wings"][0]
    wing |= {"incidence_deg": 6.0, "dihedral_deg": 0.0, "sweep_deg": 0.0}
    points = obj_points(gazebo_export.export(parse_spec(d), tmp_path)["model"].parent / "meshes" / "wing_0.obj")
    front, back = points[points[:, 0].argmax()], points[points[:, 0].argmin()]
    assert np.arctan2(front[2] - back[2], front[0] - back[0]) == pytest.approx(np.radians(6), abs=0.02)


def test_the_model_does_not_go_below_the_ground(tmp_path):
    for name in ("quad10", "plane", "quadplane", "heli500"):
        written = gazebo_export.export(parse_spec(example(name)), tmp_path / name)
        spawn = max(float(p.text.split()[2]) for p in ET.parse(written["world"]).getroot().findall("./world/include/pose"))
        base = ET.parse(written["model"]).getroot().find("./model/link[@name='base_link']")
        low = min(obj_points(written["model"].parent / "meshes" / f"{v.get('name')}.obj")[:, 2].min() for v in base.findall("visual"))
        assert -0.005 < low + spawn < 0.06, name
