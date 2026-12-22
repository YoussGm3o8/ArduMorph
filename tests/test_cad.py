"""STEP import. tests/data/quad.step: a 500 mm quad X with 10 inch propellers, its nose turned by 30 deg from the CAD X axis."""

import math
import os
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from conftest import example, obj_points

pytest.importorskip("cascadio", reason="needs the cad extra")

from ardumorph import app, cad, cli, gazebo_export  # noqa: E402
from ardumorph.physics import analyze  # noqa: E402
from ardumorph.spec import SpecError, load_spec, parse_spec  # noqa: E402

QUAD = Path(__file__).parent / "data" / "quad.step"


def stl(path):
    return np.frombuffer(path.read_bytes()[84:], dtype=[("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("more", "<u2")])["corners"].reshape(-1, 3)


def test_the_geometry_of_a_quad():
    g = cad.read(QUAD, front_deg=30)
    assert g.frame == {"class": 1, "type": 1, "size_m": pytest.approx(0.5, abs=0.002)}
    assert g.prop_in == pytest.approx(10.0, abs=0.1) and g.blades == 2
    assert len(g.rotors) == 4 and all(abs(r.axis[2] - 1) < 1e-6 for r in g.rotors)
    assert g.lowest == pytest.approx(-0.186, abs=0.003)  # landing gear below the propeller plane


def test_the_drag_area_is_the_shadow_of_the_leaned_body():
    cube = np.array([[[0, 0, 0], [0, 1, 0], [0, 0, 1]], [[0, 1, 0], [0, 1, 1], [0, 0, 1]]], float)  # a 1 m square plate across the wind
    across, up = np.array([0.0, 1, 0]), np.array([0.0, 0, 1])
    assert cad._silhouette(cube, across, up, 0.005) == pytest.approx(1.0, rel=0.02)
    assert cad._silhouette(np.concatenate([cube, cube + (3, 0, 0)]), across, up, 0.005) == pytest.approx(1.0, rel=0.02)  # one behind the other
    # nose down, the air comes from the front and from above: a plate behind and lower is in the shadow, one behind and higher is not
    back = np.array([-3.0, 0.0, -3 * math.tan(cad.DRAG_LEAN)])
    one = cad._drag_area(cube, 0.005)
    assert cad._drag_area(np.concatenate([cube, cube + back]), 0.005) == pytest.approx(one, rel=0.03)
    assert cad._drag_area(np.concatenate([cube, cube + back * (1, 1, -1)]), 0.005) == pytest.approx(2 * one, rel=0.03)
    # body 100 x 50 mm and its top 160 mm, gear 100 x 120 mm, arms and motors
    assert 0.018 < cad.read(QUAD, front_deg=30).drag_area < 0.045


def test_the_front_is_one_that_fits_a_frame_and_the_user_can_turn_it():
    g = cad.read(QUAD)
    assert g.frame["type"] == 1 and g.front_deg == pytest.approx(120, abs=0.5)
    assert cad.read(QUAD, front_deg=75).frame["type"] == 0  # the same motors, nose along an arm: a plus frame
    odd = cad.read(QUAD, front_deg=50)  # no standard frame: the motor positions stay
    assert odd.frame is None and len(odd.motors) == 4
    r = [math.hypot(*m["position_m"][:2]) for m in odd.motors]
    assert r == pytest.approx([0.25] * 4, abs=0.001) and sorted(m["spin"] for m in odd.motors) == ["ccw", "ccw", "cw", "cw"]


def test_the_motor_to_the_right_of_the_nose_is_on_the_right():
    """front_deg 30 and a motor at 45 + 30 deg in the CAD file, counterclockwise from above: it is front left, so y (right) is negative."""
    g = cad.read(QUAD, front_deg=30 - 20)
    front_left = max(g.motors, key=lambda m: m["position_m"][0] - m["position_m"][1])["position_m"]
    assert math.degrees(math.atan2(-front_left[1], front_left[0])) == pytest.approx(65, abs=0.5)


def test_the_step_values_go_into_a_specification_that_tunes():
    d = example("quad5")
    new = cad.apply(d, cad.read(QUAD, front_deg=30))
    assert "motors" not in new and new["prop"]["diameter_in"] == pytest.approx(10, abs=0.1) and new["mass"]["min_kg"] == d["mass"]["min_kg"]
    assert "thrust_max_n" not in new["prop"]  # it was for another propeller
    assert new["aero"]["body_drag_area_m2"] == pytest.approx(cad.read(QUAD, front_deg=30).drag_area, abs=1e-5)
    assert parse_spec(new).body_drag_area_given
    assert analyze(parse_spec(cad.apply(example("quad10"), cad.read(QUAD, front_deg=50)))).min.hover > 0
    with pytest.raises(SpecError, match="multirotor"):
        cad.apply(example("plane"), cad.read(QUAD))


def test_the_parts_are_listed_when_no_name_tells_the_propellers():
    with pytest.raises(SpecError, match="landing gear"):
        cad.read(QUAD, propellers="fan")
    number = {p.name: i for i, p in enumerate(cad.parts(QUAD), 1)}
    chosen = ",".join(str(number[f"propeller {i}"]) for i in (1, 2, 3, 4))
    assert cad.read(QUAD, propellers=chosen).frame["class"] == 1
    with pytest.raises(SpecError, match="not a STEP file"):
        cad.read(Path(__file__))


def test_a_path_and_a_temporary_folder_with_accents(tmp_path, monkeypatch):
    folder = tmp_path / "é"
    folder.mkdir()
    monkeypatch.setattr(tempfile, "tempdir", str(folder))
    copy = folder / "dröne.step"
    copy.write_bytes(QUAD.read_bytes().replace(b"Test quad", b"Quadrotor"))  # the vehicle has the name, not each part
    assert cad.read(copy).frame["class"] == 1
    assert [f.suffix for f in folder.glob("ardumorph_*")] == [".glb"]


def test_a_new_version_of_the_file_is_read(tmp_path, monkeypatch):
    monkeypatch.setattr(tempfile, "tempdir", str(tmp_path))
    file = tmp_path / "vehicle.step"
    file.write_bytes(QUAD.read_bytes())
    os.utime(file, ns=(10**18, 10**18))
    assert any(p.name == "landing gear" for p in cad.parts(file))
    file.write_bytes(QUAD.read_bytes().replace(b"landing gear", b"landing legs"))  # the same size
    os.utime(file, ns=(2 * 10**18, 2 * 10**18))
    assert any(p.name == "landing legs" for p in cad.parts(file))


def test_gazebo_shows_the_shape_and_the_physics_stay(tmp_path):
    shape = cad.read(QUAD, front_deg=30)
    spec = parse_spec(cad.apply(example("quad10"), shape))
    plain, shown = gazebo_export.export(spec, tmp_path / "a"), gazebo_export.export(spec, tmp_path / "b", shape=shape)
    a, b = (ET.parse(p["model"]).getroot() for p in (plain, shown))
    for tag in ("inertial", "plugin", "joint"):
        assert [ET.tostring(e) for e in a.iter(tag)] == [ET.tostring(e) for e in b.iter(tag)]
    folder = shown["model"].parent
    files = {u.text.removeprefix(f"model://{spec.name}/") for u in b.iter("uri")}
    assert files and all((folder / f).is_file() for f in files)
    for i in range(4):  # each propeller turns with its rotor: its mesh is about the rotor axis
        points = obj_points(folder / "meshes" / f"rotor_{i}.obj")
        assert np.hypot(points[:, 0], points[:, 1]).max() == pytest.approx(0.1275, abs=0.002)
        assert abs(points.mean(0)[:2]).max() < 0.003
    body = np.concatenate([stl(folder / f) for f in files if "body" in f])
    assert body[:, 0].max() > 0.17 and body[:, 2].min() == pytest.approx(-0.186, abs=0.003)
    with pytest.raises(ValueError, match="motor positions"):
        gazebo_export.export(parse_spec(example("quad5")), tmp_path / "c", shape=shape)


def test_the_landing_gear_is_on_the_ground(tmp_path):
    shape = cad.read(QUAD, front_deg=30)
    written = gazebo_export.export(parse_spec(cad.apply(example("quad10"), shape)), tmp_path, shape=shape)
    box = ET.parse(written["model"]).getroot().find("./model/link[@name='base_link']/collision")
    middle, height = float(box.find("pose").text.split()[2]), float(box.find("geometry/box/size").text.split()[2])
    assert middle - height / 2 == pytest.approx(shape.lowest, abs=0.001)
    pose = [p.text for p in ET.parse(written["world"]).getroot().iter("pose")]
    assert any(float(p.split()[2]) == pytest.approx(0.01 - shape.lowest, abs=0.002) for p in pose)


def test_the_module_can_be_the_first_import():
    r = subprocess.run([sys.executable, "-c", "import ardumorph.cad"], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_the_commands_and_the_app_function(tmp_path, capsys):
    base = Path(__file__).parent.parent / "examples" / "quad10.toml"
    cli.main(["step", str(QUAD), "--spec", str(base), "--front-deg", "30", "-o", str(tmp_path / "new.toml")])
    assert "4 propellers" in capsys.readouterr().out
    assert load_spec(tmp_path / "new.toml").frame_class == 1
    cli.main(["gazebo-export", str(tmp_path / "new.toml"), str(tmp_path / "gz"), "--step", str(QUAD), "--front-deg", "30"])
    assert list((tmp_path / "gz").rglob("*.stl"))
    r = app.step(example("quad10"), str(QUAD))
    assert r["spec"]["frame"]["class"] == 1 and r["front_deg"] == pytest.approx(120, abs=0.5) and "4 propellers" in r["text"]
    r = app.step(example("quad10"), str(QUAD), 30, "propeller")
    assert r["front_deg"] == 30
    assert "README.txt" in app.gazebo(r["spec"], str(tmp_path / "app"), str(QUAD), 30) and list((tmp_path / "app").rglob("body_0.stl"))
    app.gazebo(example("quad10"), str(tmp_path / "plain"))
    assert list((tmp_path / "plain").rglob("plates.obj"))
