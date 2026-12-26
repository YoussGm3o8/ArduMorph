"""Tests for Gazebo Harmonic physics-matched model export (no Gazebo runtime required)."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from conftest import example

from ardumorph import cli, gazebo_export, physics
from ardumorph.frames import motor_channels
from ardumorph.spec import load_spec, parse_spec

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


def _parse_vec(text: str) -> np.ndarray:
    return np.array([float(x) for x in text.strip().split()], dtype=float)


def _rpy_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _sdf_total_mass_properties(model_root: ET.Element) -> tuple[float, np.ndarray, np.ndarray]:
    """Sum mass, CG, and inertia tensor (in FLU model frame, about total CG) across all links."""
    parts = []
    for link in model_root.findall("./model/link"):
        pose_el = link.find("pose")
        l_pose = _parse_vec(pose_el.text) if pose_el is not None else np.zeros(6)
        l_pos, l_rot = l_pose[:3], _rpy_to_rot(*l_pose[3:])

        inert = link.find("inertial")
        assert inert is not None
        mass = float(inert.find("mass").text)
        ip_el = inert.find("pose")
        i_pose = _parse_vec(ip_el.text) if ip_el is not None else np.zeros(6)
        cg_world = l_pos + l_rot @ i_pose[:3]

        ie = inert.find("inertia")
        i_local = np.array([
            [float(ie.find("ixx").text), float(ie.find("ixy").text), float(ie.find("ixz").text)],
            [float(ie.find("ixy").text), float(ie.find("iyy").text), float(ie.find("iyz").text)],
            [float(ie.find("ixz").text), float(ie.find("iyz").text), float(ie.find("izz").text)],
        ])
        parts.append((mass, cg_world, l_rot @ i_local @ l_rot.T))

    total_mass = sum(p[0] for p in parts)
    total_cg = sum(p[0] * p[1] for p in parts) / total_mass
    total_i = sum(
        p[2] + p[0] * (float((p[1] - total_cg) @ (p[1] - total_cg)) * np.eye(3) - np.outer(p[1] - total_cg, p[1] - total_cg))
        for p in parts
    )
    return total_mass, total_cg, total_i


def _parse_param_file(path: Path) -> dict[str, float]:
    out = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        key, val = line.split(",", 1)
        out[key.strip()] = float(val.strip())
    return out


@pytest.mark.parametrize("name", ["tandem", "quad5", "plane"])
def test_a_propeller_loses_its_thrust_at_the_same_airspeed_as_in_the_plant(name, tmp_path):
    """Before, the blade angle was 0.3 rad for each propeller: the thrust of the tandem was zero at 23 m/s, not 34 m/s."""
    from ardumorph import aero

    spec = load_spec(EXAMPLES / f"{name}.toml")
    gazebo_export.export(spec, tmp_path)
    blade = next(p for p in ET.parse(next(tmp_path.rglob("model.sdf"))).iter("plugin")
                 if "LiftDrag" in p.get("name") and p.findtext("link_name").startswith(("rotor", "prop")))
    zero = math.tan(float(blade.findtext("a0"))) * abs(_parse_vec(blade.findtext("cp"))[0])  # m/s for each rad/s
    prop = physics.analyze(spec).prop if name != "plane" else aero.forward_prop(physics.analyze(spec))
    assert zero == pytest.approx(aero.ZERO_THRUST_ADVANCE * prop.pitch / (2 * math.pi), rel=1e-3)


@pytest.mark.parametrize("name", ["tandem", "plane"])
def test_the_drag_grows_with_the_airspeed_as_in_the_plant(name, tmp_path):
    """Before, the export had no body drag and the drag of a wing was zero at a zero angle of attack: the tandem flew at 28 m/s, not 16."""
    spec = load_spec(EXAMPLES / f"{name}.toml")
    gazebo_export.export(spec, tmp_path)
    plates = [p for p in ET.parse(next(tmp_path.rglob("model.sdf"))).iter("plugin") if "LiftDrag" in p.get("name") and float(p.findtext("cla")) == 0]
    flight = np.array([0.0, 0.0, 1.0] if name == "tandem" else [1.0, 0.0, 0.0])  # forward, left, up
    across = np.array([-1.0, 0.0, 0.0] if name == "tandem" else [0.0, 0.0, 1.0])
    for angle in (-0.2, 0.0, 0.1, 0.4):
        flow, drag_area = math.cos(angle) * flight - math.sin(angle) * across, 0.0
        for p in plates:  # LiftDrag.cc: no force without a forward axis along the velocity, and cd = |cda alpha|
            forward, upward = _parse_vec(p.findtext("forward")), _parse_vec(p.findtext("upward"))
            if forward @ flow > 0:
                drag_area += float(p.findtext("area")) * float(p.findtext("cda")) * abs(math.atan2(-(upward @ flow), forward @ flow))
        assert drag_area == pytest.approx(spec.body_drag_area + spec.cd0 * sum(w.area for w in spec.wings), rel=1e-4)


def test_a_stalled_wing_keeps_lift_up_to_90_degrees(tmp_path):
    """The simple LiftDrag system: lift and drag are linear after the stall. Before, the lift was zero from 45 deg, and a tailsitter sank in the transition."""
    gazebo_export.export(load_spec(EXAMPLES / "tandem.toml"), tmp_path)
    wing = next(p for p in ET.parse(next(tmp_path.rglob("model.sdf"))).iter("plugin") if "LiftDrag" in p.get("name") and p.findtext("link_name") == "base_link")
    cla, cda, stall, cla_stall, cda_stall = (float(wing.findtext(k)) for k in ("cla", "cda", "alpha_stall", "cla_stall", "cda_stall"))
    lift = lambda deg: cla * stall + cla_stall * (math.radians(deg) - stall)
    assert lift(45) > 0.35 and lift(90) == pytest.approx(0.0, abs=1e-3)
    assert cda * stall + cda_stall * (math.pi / 2 - stall) == pytest.approx(2.0, abs=1e-3)


@pytest.mark.parametrize("example,payload", [
    ("quad10.toml", 0.0),
    ("quad10.toml", 0.5),
    ("x8_coax.toml", 0.0),
    ("tricopter.toml", 0.0),
    ("tricopter_tiltrotor.toml", 0.0),
    ("heli500.toml", 0.0),
    ("wing45.toml", 0.0),
    ("tandem.toml", 0.0),
    ("plane.toml", 0.0),
    ("flying_wing.toml", 0.0),
    ("quadplane.toml", 0.0),
    ("tiltrotor.toml", 0.0),
])
def test_sdf_parses_and_mass_inertia_match(tmp_path, example, payload):
    spec = load_spec(EXAMPLES / example)
    paths = gazebo_export.export(spec, tmp_path, payload=payload)

    for key in ("model", "config", "world", "param", "readme"):
        assert paths[key].is_file()

    model_root = ET.parse(paths["model"]).getroot()
    world_root = ET.parse(paths["world"]).getroot()
    config_root = ET.parse(paths["config"]).getroot()
    assert model_root.tag == "sdf"
    assert world_root.tag == "sdf"
    assert config_root.tag == "model"

    exp_mass, exp_cg_frd, exp_i_frd = physics.mass_properties(spec, payload)
    exp_cg_flu = gazebo_export._flu(exp_cg_frd)
    exp_i_flu = gazebo_export._inertia_flu(exp_i_frd)

    got_mass, got_cg, got_i = _sdf_total_mass_properties(model_root)
    assert math.isclose(got_mass, exp_mass, rel_tol=1e-6)
    assert np.allclose(got_cg, exp_cg_flu, atol=1e-6)
    assert np.allclose(got_i, exp_i_flu, rtol=1e-5, atol=1e-7)


def test_quad10_motor_physics_and_channels(tmp_path):
    spec = load_spec(EXAMPLES / "quad10.toml")
    vehicle = physics.analyze(spec)
    paths = gazebo_export.export(spec, tmp_path)
    root = ET.parse(paths["model"]).getroot()

    # Check one control channel per motor in firmware motor order.
    ap_plugin = root.find("./model/plugin[@name='ArduPilotPlugin']")
    assert ap_plugin is not None
    controls = ap_plugin.findall("control")
    expected_channels = motor_channels(spec.frame_class, len(spec.rotors))
    assert len(controls) == len(spec.rotors)
    assert [int(c.attrib["channel"]) for c in controls] == expected_channels

    # Check blade LiftDrag constants match k_t and k_q, and motor VELOCITY PID matches BLDC model.
    lift_drags = [p for p in root.findall("./model/plugin") if p.attrib.get("name") == "gz::sim::systems::LiftDrag"]
    assert len(lift_drags) == 2 * len(spec.rotors)

    prop = vehicle.prop
    for i, (rotor, ctrl) in enumerate(zip(spec.rotors, controls)):
        link_name = f"rotor_{i}"
        blade_plugins = [p for p in lift_drags if p.findtext("link_name") == link_name]
        assert len(blade_plugins) == 2
        bp = blade_plugins[0]
        a0 = float(bp.findtext("a0"))
        cla = float(bp.findtext("cla"))
        cda = float(bp.findtext("cda"))
        area = float(bp.findtext("area"))
        rho = float(bp.findtext("air_density"))
        r_cp = abs(float(_parse_vec(bp.findtext("cp"))[0]))

        k_t_eff = rho * area * r_cp**2 * cla * a0
        k_q_eff = rho * area * r_cp**3 * cda * a0
        assert math.isclose(k_t_eff, vehicle.derate[i] * prop.k_t, rel_tol=1e-5)
        assert math.isclose(k_q_eff, prop.k_q, rel_tol=1e-5)

        # Rotor link izz == rotor_inertia.
        rlink = root.find(f"./model/link[@name='{link_name}']")
        assert math.isclose(float(rlink.find("inertial/inertia/izz").text), prop.rotor_inertia, rel_tol=1e-5)

        # Motor control parameters match BLDC equilibrium omega(duty).
        p_gain = float(ctrl.findtext("p_gain"))
        mult = float(ctrl.findtext("multiplier"))
        s_min = float(ctrl.findtext("servo_min"))
        s_max = float(ctrl.findtext("servo_max"))
        assert math.isclose(p_gain, 1.0 / (prop.kv**2 * prop.resistance), rel_tol=1e-5)
        assert (mult > 0) == (rotor.spin > 0)

        # Verify steady-state rotor speed at 50% duty matches prop.omega(0.5).
        pwm = 1500.0
        raw = max(0.0, min(1.0, (pwm - s_min) / (s_max - s_min)))
        omega_cmd = abs(mult) * raw
        # Solve k_q * w^2 + p_gain * w - p_gain * omega_cmd = 0
        w_sim = (-p_gain + math.sqrt(p_gain**2 + 4 * k_q_eff * p_gain * omega_cmd)) / (2 * k_q_eff)
        assert math.isclose(w_sim, float(prop.omega(0.5)), rel_tol=1e-5)


def test_param_file_has_no_rate_or_angle_gains(tmp_path):
    forbidden_prefixes = (
        "ATC_RAT_", "ATC_ANG_", "Q_A_RAT_", "Q_A_ANG_",
        "RLL_RATE_", "PTCH_RATE_", "RLL2SRV_", "PTCH2SRV_", "YAW2SRV_",
    )
    for fname in ("quad10.toml", "plane.toml", "quadplane.toml", "tiltrotor.toml"):
        spec = load_spec(EXAMPLES / fname)
        paths = gazebo_export.export(spec, tmp_path / spec.name)
        params = _parse_param_file(paths["param"])
        for name in params:
            assert not name.startswith(forbidden_prefixes), f"unexpected gain {name} in {fname}"

    q10_params = _parse_param_file(tmp_path / "quad10" / "quad10.param")
    assert q10_params["FRAME_CLASS"] == 1
    assert q10_params["FRAME_TYPE"] == 1
    assert q10_params["SERVO1_FUNCTION"] == 33
    assert q10_params["SERVO4_FUNCTION"] == 36


def test_winged_and_tiltrotor_elements(tmp_path):
    plane_spec = load_spec(EXAMPLES / "plane.toml")
    plane_paths = gazebo_export.export(plane_spec, tmp_path / "plane")
    plane_root = ET.parse(plane_paths["model"]).getroot()
    wing_ld = [
        p for p in plane_root.findall("./model/plugin")
        if p.attrib.get("name") == "gz::sim::systems::LiftDrag" and p.findtext("link_name") == "base_link"
    ]
    assert len(wing_ld) >= len(plane_spec.wings)
    ctrl_joints = [p.findtext("control_joint_name") for p in wing_ld if p.find("control_joint_name") is not None]
    assert len(ctrl_joints) >= 4  # left/right aileron + elevator + rudder

    tilt_spec = load_spec(EXAMPLES / "tiltrotor.toml")
    tilt_paths = gazebo_export.export(tilt_spec, tmp_path / "tiltrotor")
    tilt_root = ET.parse(tilt_paths["model"]).getroot()
    tilt_joints = [j for j in tilt_root.findall("./model/joint") if j.attrib["name"].startswith("tilt_")]
    assert len(tilt_joints) == 2  # tilt_mask = 5 -> 2 front rotors
    ap_plugin = tilt_root.find("./model/plugin[@name='ArduPilotPlugin']")
    tilt_ctrls = [c for c in ap_plugin.findall("control") if c.findtext("jointName", "").startswith("tilt_")]
    assert len(tilt_ctrls) == 2
    assert all(c.findtext("type") == "POSITION" for c in tilt_ctrls)
    for c in tilt_ctrls:
        assert float(c.findtext("offset")) == pytest.approx(-0.25, rel=1e-4)
        assert float(c.findtext("multiplier")) == pytest.approx(math.radians(120.0), rel=1e-4)

    fw_spec = load_spec(EXAMPLES / "flying_wing.toml")
    fw_paths = gazebo_export.export(fw_spec, tmp_path / "flying_wing")
    fw_ap = ET.parse(fw_paths["model"]).getroot().find("./model/plugin[@name='ArduPilotPlugin']")
    elevon_ctrls = [c for c in fw_ap.findall("control") if "elevon" in c.findtext("jointName", "")]
    assert len(elevon_ctrls) == 2
    assert all(float(c.findtext("multiplier")) < 0 for c in elevon_ctrls)


def test_tricopter_heli_tailsitter_and_non_matrix_elements(tmp_path):

    # Tricopter: 3 motors on MOT_1/2/4 + tail yaw servo on SERVO7 (fn 39).
    tri_paths = gazebo_export.export(load_spec(EXAMPLES / "tricopter.toml"), tmp_path / "tri")
    tri_root = ET.parse(tri_paths["model"]).getroot()
    tri_params = _parse_param_file(tri_paths["param"])
    assert tri_params["FRAME_CLASS"] == 7
    assert tri_params["SERVO7_FUNCTION"] == 39
    assert tri_params["MOT_YAW_SV_ANGLE"] == pytest.approx(30.0)
    assert any(j.attrib["name"].startswith("tail_yaw_") for j in tri_root.findall("./model/joint"))

    # Tricopter tiltrotor: Q_FRAME_CLASS = 7, Q_TILT_MASK = 3, two front tilt joints.
    tt_paths = gazebo_export.export(load_spec(EXAMPLES / "tricopter_tiltrotor.toml"), tmp_path / "tt")
    tt_root = ET.parse(tt_paths["model"]).getroot()
    tt_params = _parse_param_file(tt_paths["param"])
    assert tt_params["Q_FRAME_CLASS"] == 7 and tt_params["Q_TILT_MASK"] == 3
    assert len([j for j in tt_root.findall("./model/joint") if j.attrib["name"].startswith("tilt_")]) == 2

    # Helicopter: H1 swashplate, cyclic roll/pitch gimbal, collective, tail rotor, HeliRSC on SERVO8.
    heli_paths = gazebo_export.export(load_spec(EXAMPLES / "heli500.toml"), tmp_path / "heli")
    heli_root = ET.parse(heli_paths["model"]).getroot()
    heli_params = _parse_param_file(heli_paths["param"])
    assert heli_params["FRAME_CLASS"] == 6 and heli_params["H_SW_TYPE"] == 1 and heli_params["SERVO8_FUNCTION"] == 31
    joint_names = {j.attrib["name"] for j in heli_root.findall("./model/joint")}
    assert {"cyclic_roll_joint", "cyclic_pitch_joint", "collective_joint", "rotor_main_joint", "tail_pitch_joint", "rotor_tail_joint"} <= joint_names

    # Tailsitter (motor-only wing45): Q_TAILSIT_ENABLE = 2, Q_TRIM_PITCH = -45, pitched IMU frame.
    w45_paths = gazebo_export.export(load_spec(EXAMPLES / "wing45.toml"), tmp_path / "wing45")
    w45_root = ET.parse(w45_paths["model"]).getroot()
    w45_params = _parse_param_file(w45_paths["param"])
    assert w45_params["Q_TAILSIT_ENABLE"] == 2 and w45_params["Q_TRIM_PITCH"] == pytest.approx(-45.0)
    imu_pose = w45_root.findtext("./model/plugin[@name='ArduPilotPlugin']/modelXYZToAirplaneXForwardZDown")
    assert "-45" in imu_pose

    # Bicopter (10) exports with matched mass/inertia (SingleCopter and CoaxCopter: see test_frames_that_gazebo_cannot_fly_are_refused).
    base = {
        "mass": {"min_kg": 1.1, "max_kg": 1.3},
        "motor": {"kv": 1100, "stator_diameter_mm": 22, "stator_height_mm": 16},
        "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
        "battery": {"cells": 4},
    }
    for cls in (10,):
        mass = {"min_kg": 0.7, "max_kg": 0.8} if cls == 8 else {"min_kg": 1.1, "max_kg": 1.3}
        spec = parse_spec({**base, "name": f"cls{cls}", "mass": mass, "frame": {"class": cls, "type": 0, "size_m": 0.5}})
        paths = gazebo_export.export(spec, tmp_path / f"cls{cls}")
        root = ET.parse(paths["model"]).getroot()
        exp_m, exp_cg, exp_i = physics.mass_properties(spec, 0.0)
        got_m, got_cg, got_i = _sdf_total_mass_properties(root)
        assert math.isclose(got_m, exp_m, rel_tol=1e-6)
        assert np.allclose(got_cg, gazebo_export._flu(exp_cg), atol=1e-6)
        assert np.allclose(got_i, gazebo_export._inertia_flu(exp_i), rtol=1e-5, atol=1e-7)


def test_cli_gazebo_export(tmp_path):
    cli.main(["gazebo-export", str(EXAMPLES / "quad10.toml"), str(tmp_path), "--payload", "0.25"])
    assert (tmp_path / "quad10" / "model.sdf").is_file()
    assert (tmp_path / "quad10_world.sdf").is_file()
    assert (tmp_path / "quad10.param").is_file()
    assert (tmp_path / "README.txt").is_file()


@pytest.mark.parametrize("name,extra", [("single.toml", None), ("coax.toml", None), ("heli500.toml", {"dual_separation_m": 1.0})])
def test_frames_that_gazebo_cannot_fly_are_refused(tmp_path, name, extra):
    """Gazebo LiftDrag has no rotor downwash: SingleCopter and CoaxCopter vanes give no force in hover. The heli plugin has
    one head: a tandem helicopter would fly as one rotor. Before, the export wrote these models without a word."""
    import tomllib


    d = tomllib.loads((EXAMPLES / name).read_text())
    if extra:
        d = d | {"frame": {"class": 11, "type": 0}, "mass": {"min_kg": 4.0, "max_kg": 5.0}, "heli": d["heli"] | extra}
    with pytest.raises(ValueError, match="Gazebo"):
        gazebo_export.export(parse_spec(d), tmp_path)
    assert not any(tmp_path.iterdir())


def test_a_centered_vtail_has_a_left_and_a_right_joint():
    """One centered V-tail wing: the left half on VTAIL_LEFT (79), the right half on VTAIL_RIGHT (80), as the elevons.
    Before, the whole tail was one joint on 79: no differential, no yaw."""


    raw = example("plane")
    raw["wings"] = [raw["wings"][0], {"span_m": 0.65, "area_m2": 0.11, "incidence_deg": 0.0, "dihedral_deg": 38.0,
                                      "position_m": [-0.68, 0.0, -0.05], "mass_kg": 0.08}]
    raw["surfaces"] = [{"type": "aileron", "wing": 0, "span_fraction": [0.55, 0.95], "chord_fraction": 0.22, "max_deg": 20.0, "tau_s": 0.04},
                       {"type": "ruddervator", "wing": 1, "span_fraction": [0.15, 0.95], "chord_fraction": 0.30, "max_deg": 25.0, "tau_s": 0.04}]
    plan = [p for p in gazebo_export._surface_plan(parse_spec(raw)) if p["name"].startswith("ruddervator")]
    assert sorted((p["function"], p["side"]) for p in plan) == [(79, 1.0), (80, -1.0)]


def test_a_vectored_tiltrotor_with_a_tilting_rear_motor_has_the_firmware_tilt_functions(tmp_path):
    """tilt_type 2 with all three tricopter motors tilting: front left 75, front right 76, rear (centered) 45, as
    export.servo_functions. Before, Gazebo put every tilt joint on 75 or 76, so the rear joint followed the front left."""

    from ardumorph import export

    d = example("tricopter_tiltrotor")
    d["vtol"]["tilt_mask"] = 11
    s = parse_spec(d)
    from ardumorph.upload import read_param_file

    values = read_param_file(gazebo_export.export(s, tmp_path)["param"])
    got = {int(v) for k, v in values.items() if k.startswith("SERVO") and k.endswith("_FUNCTION")} & {45, 46, 47, 75, 76}
    want = {int(v) for k, v in export.servo_functions(s).items() if k.endswith("_FUNCTION")} & {45, 46, 47, 75, 76}
    assert want == {45, 75, 76} and got == want


@pytest.mark.parametrize("main_wing_surfaces", [True, False])
def test_a_centered_wing_with_dihedral_has_inward_lift_normals(tmp_path, main_wing_surfaces):
    """Positive dihedral raises both tips, so each half-wing normal leans in toward the centre line, as in aero.py. Before,
    the aileron panels leaned out (anhedral roll coupling) and a wing without surfaces was one plate leaned to one side."""


    raw = example("plane")
    raw["wings"][0]["dihedral_deg"] = 8.0
    if not main_wing_surfaces:
        raw["surfaces"] = [s for s in raw["surfaces"] if s["wing"] != 0]
        raw["surfaces"].append({"type": "elevon", "wing": 1, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 22.0, "tau_s": 0.04})
        raw["surfaces"] = [s for s in raw["surfaces"] if s["type"] != "elevator"]
    root = ET.parse(gazebo_export.export(parse_spec(raw), tmp_path / "m")["model"]).getroot()
    main_z = -float(raw["wings"][0]["position_m"][2])
    sloped = []
    for p in root.findall("./model/plugin"):
        if p.attrib.get("name") != "gz::sim::systems::LiftDrag" or p.findtext("link_name") != "base_link":
            continue
        cp, up = _parse_vec(p.findtext("cp")), _parse_vec(p.findtext("upward"))
        if abs(cp[0] - raw["wings"][0]["position_m"][0]) < 0.05 and abs(up[1]) > 1e-6:  # the incidence moves a tip a little in x
            sloped.append((cp, up))
    assert len(sloped) >= 2 and len(sloped) % 2 == 0  # mirrored halves
    for cp, up in sloped:
        assert cp[1] * up[1] < 0  # the normal leans toward the centre line
        assert up[1] == pytest.approx(-np.sign(cp[1]) * math.sin(math.radians(8.0)), rel=1e-6)
        assert cp[2] > main_z  # the half-wing centre is above the root


def test_the_gazebo_heli_cyclic_has_the_sitl_authority(tmp_path):
    """The firmware gives PWM = 1500 + 450 x output on H1, and the full blade cyclic at the output H_CYC_MAX / 4500 (sitl.py).
    Before, the gimbal gave 0.9 x cyclic_max per unit output and H_CYC_MAX was not in the file: half the cyclic of the tune's
    model for heli500 (H_CYC_MAX 2500)."""
    spec = load_spec(EXAMPLES / "heli500.toml")
    paths = gazebo_export.export(spec, tmp_path / "heli")
    params = _parse_param_file(paths["param"])
    assert params["H_CYC_MAX"] == round(spec.heli.cyc_max)
    ap = ET.parse(paths["model"]).getroot().find("./model/plugin[@name='ArduPilotPlugin']")
    for c in ap.findall("control"):
        if c.findtext("jointName") in ("cyclic_roll_joint", "cyclic_pitch_joint"):
            # angle = multiplier x ((PWM - 1000) / 1000 + offset) = multiplier x 0.45 x output
            per_output = abs(float(c.findtext("multiplier"))) * 0.45
            assert per_output == pytest.approx(spec.heli.cyclic_max * 4500 / spec.heli.cyc_max, rel=1e-4)


def test_the_tricopter_tail_servo_is_a_first_order_lag_with_a_light_nacelle(tmp_path):
    """The tail servo turns about the roll axis: its reaction torque goes into roll. Before, a 1e-3 kg m^2 nacelle and a stiff
    joint (p 15, d 0.25) gave a 20 to 23 Hz roll mode in Gazebo (roll gain margin 2.2 dB; SITL plant 13.4 dB). Now the joint
    is the servo lag of the specification: damping = p x tau_s, no derivative term (Gazebo: 14.1 dB)."""
    spec = load_spec(EXAMPLES / "tricopter.toml")
    root = ET.parse(gazebo_export.export(spec, tmp_path / "tri")["model"]).getroot()
    joint = next(j for j in root.findall("./model/joint") if j.attrib["name"].startswith("tail_yaw_"))
    link = next(lk for lk in root.findall("./model/link") if lk.attrib["name"] == joint.findtext("child"))
    control = next(c for c in root.find("./model/plugin[@name='ArduPilotPlugin']").findall("control") if c.findtext("jointName") == joint.attrib["name"])
    p = float(control.findtext("p_gain"))
    assert float(control.findtext("d_gain")) == 0.0
    assert float(joint.findtext("axis/dynamics/damping")) == pytest.approx(p * spec.yaw_servo.tau_servo)
    assert float(link.findtext("inertial/inertia/ixx")) <= 1e-4


@pytest.mark.parametrize(("name", "tau"), [("bicopter.toml", lambda s: s.tilt.tau_servo), ("tiltrotor.toml", lambda s: s.vtol.tilt_tau)])
def test_tilt_joints_are_the_servo_lag_of_the_specification(tmp_path, name, tau):
    """A tilt servo turns the nacelle about the pitch axis: its reaction torque goes into pitch. Before, the bicopter and the
    tiltrotor kept the heavy nacelle (1e-3 kg m^2) and the stiff joint (p 15, d 0.25) that gave the tricopter a 20 Hz mode."""
    spec = load_spec(EXAMPLES / name)
    root = ET.parse(gazebo_export.export(spec, tmp_path / "m")["model"]).getroot()
    controls = root.find("./model/plugin[@name='ArduPilotPlugin']").findall("control")
    joints = [j for j in root.findall("./model/joint") if j.attrib["name"].startswith("tilt_")]
    assert joints
    for joint in joints:
        link = next(lk for lk in root.findall("./model/link") if lk.attrib["name"] == joint.findtext("child"))
        control = next(c for c in controls if c.findtext("jointName") == joint.attrib["name"])
        p = float(control.findtext("p_gain"))
        assert float(control.findtext("d_gain")) == 0.0
        assert float(joint.findtext("axis/dynamics/damping")) == pytest.approx(p * tau(spec))
        assert float(link.findtext("inertial/inertia/ixx")) <= 1e-4


def test_an_inertia_that_the_child_links_do_not_fit_in_is_refused(tmp_path, monkeypatch):
    """The base link gets the total inertia less the inertia of the rotor and nacelle links. Before, the bicopter at 0.51 times
    its model inertia (the spec allows 0.5) had a base link that is not positive definite, with the heavy nacelles: Gazebo
    flew it as nonsense, with no error. Now it exports, and a base link that is not positive definite is refused."""


    d = example("bicopter")
    j = physics.analyze(parse_spec(d)).min.inertia
    d["mass"]["inertia_kgm2"] = [0.51 * float(x) for x in (np.diag(j) if np.ndim(j) == 2 else j)]
    gazebo_export.export(parse_spec(d), tmp_path / "light")
    monkeypatch.setattr(gazebo_export, "_NACELLE_INERTIA", np.diag([1.0e-3, 1.0e-3, 1.0e-3]))
    with pytest.raises(ValueError, match="inertia"):
        gazebo_export.export(parse_spec(d), tmp_path / "heavy")


@pytest.mark.parametrize("vtol", [{"type": "quadplane"}, {"type": "tiltrotor", "tilt_mask": 3, "tilt_type": 0}])
def test_a_tricopter_vtol_has_its_tail_yaw_servo(tmp_path, vtol):
    """A tricopter QuadPlane, or a tricopter tiltrotor without vectored yaw, yaws in hover with the tail servo (function 39).
    Before, only a multirotor tricopter got the tail joint: in Gazebo the VTOL had no hover yaw and spun."""

    from ardumorph import export

    d = example("tricopter_tiltrotor")
    d["vtol"] = vtol
    spec = parse_spec(d)
    out = gazebo_export.export(spec, tmp_path / "m")
    root = ET.parse(out["model"]).getroot()
    assert [j for j in root.findall("./model/joint") if j.attrib["name"].startswith("tail_yaw_")]
    text = next((tmp_path / "m").glob("*.param")).read_text(encoding="utf-8")
    yaw = next(k for k, f in export.servo_functions(spec).items() if f == 39)
    assert f"{yaw},39" in text.replace(" ", ",").replace("\t", ",") and "Q_M_YAW_SV_ANGLE" in text


def test_the_gazebo_heli_tail_and_the_quadplane_pusher_are_those_of_the_sitl_plant(tmp_path, monkeypatch):
    """The heli tail rotor is sized at maximum mass (physics.py and sitl.py). Before, Gazebo sized it at the exported
    payload: 3.1 dB less yaw at minimum mass. The QuadPlane pusher takes vtol.cruise_motor_thrust_n and the cruise pitch;
    before, Gazebo flew the hover propeller."""

    from ardumorph import aero, physics, sitl

    seen = {}
    real = gazebo_export._blade_lift_drag_xml

    def spy(link, prop, *args, **kw):
        seen[link] = prop
        return real(link, prop, *args, **kw)

    monkeypatch.setattr(gazebo_export, "_blade_lift_drag_xml", spy)
    d = example("quadplane")
    d["vtol"]["cruise_motor_thrust_n"] = 25.0
    v = physics.analyze(parse_spec(d))
    gazebo_export.export(parse_spec(d), tmp_path / "qp")
    plant = sitl.Airframe(v, 0.0)._cruise_prop
    assert seen["prop_cruise"].k_t == pytest.approx(plant.k_t) and seen["prop_cruise"].pitch == pytest.approx(plant.pitch)
    assert seen["prop_cruise"].k_t * seen["prop_cruise"].omega(1.0) ** 2 == pytest.approx(25.0, rel=1e-6)
    assert aero.forward_prop(v).k_t == pytest.approx(plant.k_t)

    spec = load_spec(EXAMPLES / "heli500.toml")
    light = ET.parse(gazebo_export.export(spec, tmp_path / "light")["model"]).getroot()
    heavy = ET.parse(gazebo_export.export(spec, tmp_path / "heavy", payload=spec.mass_max - spec.mass_min)["model"]).getroot()
    cl = lambda root: [p.findtext("cla") for p in root.iter("plugin") if "tail" in (p.findtext("link_name") or "")]
    assert cl(light) and cl(light) == cl(heavy)  # the same tail rotor at every payload


def test_the_gazebo_bicopter_tiltrotor_has_the_servos_of_the_sitl_plant(tmp_path):
    """Q_TILT_TYPE 3: ThrottleLeft/Right (73/74) drive the rotors, TiltMotorLeft/Right (75/76) the nacelles. A linear servo
    is 90 deg forward at 1000 us, up at the trim and back by Q_TILT_YAW_ANGLE at 2000 us (export.bicopter_tilt_servo)."""
    from ardumorph import export

    spec = load_spec(EXAMPLES / "bicopter_tiltrotor.toml")
    out = gazebo_export.export(spec, tmp_path / "m")
    text = next((tmp_path / "m").glob("*.param")).read_text(encoding="utf-8")
    values = {line.split(",")[0]: float(line.split(",")[1].split()[0]) for line in text.splitlines() if "," in line and not line.startswith("#")}
    yaw_deg, trim = export.bicopter_tilt_servo(spec)
    assert values["Q_TILT_TYPE"] == 3 and values["Q_TILT_YAW_ANGLE"] == yaw_deg and values["Q_FRAME_CLASS"] == 10
    fns = {int(values[f"SERVO{c}_FUNCTION"]): c for c in range(1, 17) if f"SERVO{c}_FUNCTION" in values}
    assert all(f in fns for f in (73, 74, 75, 76))
    assert values[f"SERVO{fns[75]}_TRIM"] == values[f"SERVO{fns[76]}_TRIM"] == trim
    root = ET.parse(out["model"]).getroot()
    controls = {c.findtext("jointName"): c for c in root.iter("control")}
    for i, rotor in enumerate(spec.rotors):
        left = rotor.position[1] < 0
        assert int(controls[f"rotor_{i}_joint"].attrib["channel"]) + 1 == fns[73 if left else 74]
        tilt = controls[f"tilt_{i}_joint"]
        assert int(tilt.attrib["channel"]) + 1 == fns[75 if left else 76]
        angle = lambda us: (float(us - 1000) / 1000 + float(tilt.findtext("offset"))) * float(tilt.findtext("multiplier"))
        assert [round(math.degrees(angle(us)), 3) for us in (1000, trim, 2000)] == pytest.approx([90.0, 0.0, -yaw_deg], abs=0.1)


def test_the_13th_motor_has_servo_function_160():
    """MOT_13 is function 160; before, the export gave function 86 (a spoiler) from the 13th motor on."""
    assert [gazebo_export._motor_servo_function(i) for i in (7, 8, 11, 12, 13)] == [40, 82, 85, 160, 161]


def _plane_raw():

    return example("plane")


def _joint_names(raw, tmp_path):

    root = ET.parse(gazebo_export.export(parse_spec(raw), tmp_path / "m")["model"]).getroot()
    return root, [j.attrib["name"] for j in root.findall("./model/joint")]


def test_an_unpaired_surface_on_a_wing_with_a_paired_surface_keeps_its_joint(tmp_path):
    """Before, a wing with ailerons and an elevator lost the elevator: only the paired surfaces got joints."""
    raw = _plane_raw()
    raw["surfaces"].append({"type": "elevator", "wing": 0, "span_fraction": [0.0, 0.4], "chord_fraction": 0.2, "max_deg": 20, "tau_s": 0.04})
    _, names = _joint_names(raw, tmp_path)
    assert {"aileron_0_left_joint", "aileron_0_right_joint", "elevator_1_joint", "rudder_2_joint", "elevator_3_joint"} <= set(names)


def _rudder_gain_and_up(raw, tmp_path):
    root, _ = _joint_names(raw, tmp_path)
    mult = float(next(c for c in root.iter("control") if c.findtext("jointName") == "rudder_2_joint").findtext("multiplier"))
    link = next(p for p in root.findall("./model/plugin") if p.findtext("control_joint_name") == "rudder_2_joint")
    return mult, _parse_vec(link.findtext("upward"))


def test_a_rudder_on_a_fin_with_negative_dihedral_flips_its_multiplier_with_the_lift_normal(tmp_path):
    """The side force of a rudder command must not depend on which way the fin points (sitl.py takes the sign from the normal)."""
    up_raw = _plane_raw()
    down_raw = _plane_raw()
    down_raw["wings"][2]["dihedral_deg"] = -90.0
    m_up, n_up = _rudder_gain_and_up(up_raw, tmp_path / "a")
    m_dn, n_dn = _rudder_gain_and_up(down_raw, tmp_path / "b")
    assert n_up[1] > 0.5 and n_dn[1] < -0.5
    assert m_up * n_up[1] == pytest.approx(m_dn * n_dn[1])  # the same side force for the same command


def test_the_gazebo_bicopter_tailsitter_has_the_servos_of_the_param_file(tmp_path):
    """Frame class 10 with a tailsitter: ThrottleLeft/Right (73/74) drive the rotors and TiltMotorLeft/Right (75/76) tilt
    the nacelles (export.servo_functions). Before, the rotors were on functions 33/34 and there were no tilt joints."""

    from ardumorph import export

    b = example("bicopter")
    d = example("wing45")
    d.pop("motors", None)
    d |= {k: b[k] for k in ("frame", "mass", "battery", "motor", "prop", "tilt")} | {"vtol": {"type": "tailsitter"}}
    d["wing"] = d["wing"] | {"mass_kg": 0.1}
    d["surfaces"] = [{"type": "elevon", "wing": 0, "span_fraction": [0.2, 0.9], "chord_fraction": 0.25, "max_deg": 20, "tau_s": 0.04}]
    spec = parse_spec(d)
    out = gazebo_export.export(spec, tmp_path / "m")
    values = _parse_param_file(next((tmp_path / "m").glob("*.param")))
    fns = export.servo_functions(spec)
    by_fn = {f: int(k[5:-9]) for k, f in fns.items() if f in (73, 74, 75, 76)}
    assert sorted(by_fn) == [73, 74, 75, 76]
    assert {int(v) for k, v in values.items() if k.endswith("_FUNCTION")} >= {73, 74, 75, 76}
    assert not {int(v) for k, v in values.items() if k.endswith("_FUNCTION")} & {33, 34}
    for f, c in by_fn.items():
        assert values[f"SERVO{c}_FUNCTION"] == f
    controls = {c.findtext("jointName"): c for c in ET.parse(out["model"]).getroot().iter("control")}
    for i, rotor in enumerate(spec.rotors):
        left = rotor.position[1] < 0
        assert int(controls[f"rotor_{i}_joint"].attrib["channel"]) + 1 == by_fn[73 if left else 74]
        assert int(controls[f"tilt_{i}_joint"].attrib["channel"]) + 1 == by_fn[75 if left else 76]


def test_a_one_piece_surface_moves_only_its_span(tmp_path):
    # An elevator on half the stabilizer span: half the stabilizer area moves, the other half is fixed. Before, the
    # elevator plugin took the whole area, twice the authority of the model of fixedwing.py.
    raw = example("plane")
    elevator = next(s for s in raw["surfaces"] if s["type"] == "elevator")
    elevator["span_fraction"] = [0.0, 0.5]
    plane = parse_spec(raw)
    root = ET.parse(gazebo_export.export(plane, tmp_path / "plane")["model"]).getroot()
    lift = [p for p in root.findall("./model/plugin")
            if p.attrib.get("name") == "gz::sim::systems::LiftDrag" and p.findtext("link_name") == "base_link" and float(p.findtext("cla")) > 0]
    moving = [float(p.findtext("area")) for p in lift if "elevator" in (p.findtext("control_joint_name") or "")]
    assert moving == pytest.approx([0.5 * plane.wings[1].area], rel=1e-3)
    assert sum(float(p.findtext("area")) for p in lift) == pytest.approx(sum(w.area for w in plane.wings), rel=1e-3)


def _swept(name, change):
    raw = example(name)
    change(raw)
    return raw


def _vtail_halves(raw):
    """The plane with its tail as two swept V-tail halves off the centre line, one ruddervator on each."""
    tail = raw["wings"][1]
    raw["wings"][1:] = [dict(tail, position_m=[tail["position_m"][0], y, -0.05], dihedral_deg=d, sweep_deg=15.0, span_m=0.4, area_m2=0.06)
                        for y, d in ((0.15, 35.0), (-0.15, -35.0))]
    raw["surfaces"] = [s for s in raw["surfaces"] if s["wing"] == 0] + [
        {"type": "ruddervator", "wing": w, "span_fraction": [0.1, 0.9], "chord_fraction": 0.3, "max_deg": 25.0, "tau_s": 0.04} for w in (1, 2)]


@pytest.mark.parametrize("raw", [
    example("flying_wing"),
    _swept("flying_wing", lambda r: r["wings"][0].update(dihedral_deg=6.0)),
    example("plane"),
    _swept("plane", lambda r: (r["wings"][0].update(sweep_deg=20.0, dihedral_deg=5.0), r["wings"][1].update(sweep_deg=25.0))),
    _swept("plane", _vtail_halves),
    _swept("wing45", lambda r: r["wing"].update(sweep_deg=22.0)),
], ids=["flying_wing", "flying_wing_dihedral", "plane", "plane_swept", "vtail_halves", "wing45_swept"])
def test_the_wing_lift_sits_on_the_quarter_chord_line_of_the_aero_strips(tmp_path, raw):
    # Each lift plugin sits on the quarter-chord line of its wing, as the strips of aero.py, and the plugins of all wings have
    # the area and the area-weighted centre of the strips. Before, the fixed part of the swept flying wing sat at the root
    # (12 cm ahead of the strips: unstable in Gazebo), the sweep ignored the incidence of a tailsitter wing, and the halves
    # of an offset V-tail panel leaned the wrong way.
    from ardumorph import aero

    s = parse_spec(raw)
    root = ET.parse(gazebo_export.export(s, tmp_path / "m")["model"]).getroot()
    lift = [p for p in root.findall("./model/plugin")
            if p.attrib.get("name") == "gz::sim::systems::LiftDrag" and p.findtext("link_name") == "base_link" and float(p.findtext("cla")) > 0]
    if all(abs(w.dihedral) < 0.7 for w in s.wings):  # the small fin that the export adds to a tailless wing
        lift = [p for p in lift if not math.isclose(float(p.findtext("area")), 0.08 * s.wings[0].area)]
    area = np.array([float(p.findtext("area")) for p in lift])
    cp = np.array([_parse_vec(p.findtext("cp")) for p in lift])
    lines = [gazebo_export._flu(q) for w in s.wings for q in aero.span_points(w, np.linspace(-0.5, 0.5, 4001))]
    assert max(np.linalg.norm(np.array(lines) - c, axis=1).min() for c in cp) < 1e-3
    strips = sum(w.area * aero.span_points(w, aero._STRIP_FRAC).mean(axis=0) for w in s.wings) / sum(w.area for w in s.wings)
    assert area.sum() == pytest.approx(sum(w.area for w in s.wings), rel=1e-3)
    assert area @ cp / area.sum() == pytest.approx(gazebo_export._flu(strips), abs=2e-3)


@pytest.mark.parametrize("name", ["flying_wing", "plane", "wing45", "tandem", "quadplane", "tiltrotor"])
@pytest.mark.parametrize("sweep, dihedral", [(0.0, None), (22.0, None), (15.0, 8.0)])
def test_span_points_are_the_strips_of_the_aero_model(name, sweep, dihedral):
    from ardumorph import aero

    raw = example(name)
    for w in raw.get("wings") or [raw["wing"]]:
        w["sweep_deg"] = sweep
        if dihedral is not None and abs(w.get("dihedral_deg", 0.0)) < 85:
            w["dihedral_deg"] = dihedral
    for w in parse_spec(raw).wings:
        assert aero.span_points(w, aero._STRIP_FRAC) == pytest.approx(aero.wing_geom(w)[4], abs=1e-12)


def _part_surface(wing, kind, span_fraction, dihedral=None, offset_halves=False):
    def change(raw):
        if offset_halves:
            _vtail_halves(raw)
        if dihedral is not None:
            raw["wings"][wing]["dihedral_deg"] = dihedral
        for s in raw["surfaces"]:
            if s["type"] == kind:
                s["span_fraction"] = list(span_fraction)
    return _swept("plane", change)


@pytest.mark.parametrize("raw", [
    _part_surface(1, "ruddervator", (0.0, 0.5), offset_halves=True),
    _part_surface(2, "rudder", (0.0, 0.5)),
    _part_surface(2, "rudder", (0.0, 0.5), dihedral=-90.0),
], ids=["vtail_half_ruddervator", "fin_lower_rudder", "fin_down_lower_rudder"])
def test_a_surface_on_part_of_an_offset_panel_sits_on_its_span_as_in_the_aero_strips(tmp_path, raw):
    # A fin or an offset V-tail half is one panel from root to tip (aero.panel_coord): a surface over part of it, and the
    # fixed rest, have the area and the centre of the strips that aero.surface_weights gives. Before, Gazebo put the surface
    # at the middle of the panel and the fixed part at the root, as for two halves of a centred wing.
    from ardumorph import aero

    s = parse_spec(raw)
    root = ET.parse(gazebo_export.export(s, tmp_path / "m")["model"]).getroot()
    lift = [p for p in root.findall("./model/plugin")
            if p.attrib.get("name") == "gz::sim::systems::LiftDrag" and p.findtext("link_name") == "base_link" and float(p.findtext("cla")) > 0]
    checked = 0
    for wi, w in enumerate(s.wings):
        if aero._centered(float(w.position[1]), float(w.dihedral)):
            continue
        strips = aero.span_points(w, aero._STRIP_FRAC)
        line = np.array([gazebo_export._flu(q) for q in aero.span_points(w, np.linspace(-0.5, 0.5, 2001))])
        mine = [p for p in lift if np.linalg.norm(line - _parse_vec(p.findtext("cp")), axis=1).min() < 1e-3]
        shares = [(f"{surf.kind}_{si}_joint", aero.surface_weights(w, surf.span_fraction, rudder=surf.kind == "rudder"))
                  for si, surf in enumerate(s.surfaces) if surf.wing == wi]
        shares.append((None, 1.0 - sum(share for _, share in shares)))
        for joint, share in shares:
            plugs = [p for p in mine if p.findtext("control_joint_name") == joint]
            if share.sum() < 1e-9:
                assert not plugs
                continue
            area = np.array([float(p.findtext("area")) for p in plugs])
            cp = np.array([_parse_vec(p.findtext("cp")) for p in plugs])
            assert area.sum() == pytest.approx(w.area * share.mean(), rel=1e-3)
            assert area @ cp / area.sum() == pytest.approx(gazebo_export._flu(share @ strips / share.sum()), abs=2e-3)
            checked += 1
    assert checked >= 2

@pytest.mark.parametrize(("name", "part", "tau"), [("flying_wing", "elevon", lambda s: s.surfaces[0].tau_servo), ("quadplane", "aileron", lambda s: s.surfaces[0].tau_servo),
                                                   ("heli500", "collective", lambda s: s.heli.servo_tau), ("heli500", "tail_pitch", lambda s: s.heli.servo_tau)])
def test_hinges_are_the_servo_lag_of_the_specification(tmp_path, name, part, tau):
    """The derivative term on a hinge of 1e-7 kg m^2 was not stable at the 1 ms step: in Gazebo, an elevon moved at 20 rad/s all the time, and its lag was 3 ms, not 35 ms."""
    spec = load_spec(EXAMPLES / f"{name}.toml")
    root = ET.parse(gazebo_export.export(spec, tmp_path / "m")["model"]).getroot()
    controls = root.find("./model/plugin[@name='ArduPilotPlugin']").findall("control")
    joints = [j for j in root.findall("./model/joint") if j.attrib["name"].startswith(part)]
    assert joints
    for joint in joints:
        control = next(c for c in controls if c.findtext("jointName") == joint.attrib["name"])
        assert float(control.findtext("d_gain")) == 0.0
        assert float(joint.findtext("axis/dynamics/damping")) == pytest.approx(float(control.findtext("p_gain")) * tau(spec))


def test_the_main_rotor_of_a_helicopter_has_the_drag_torque_of_its_hover(tmp_path):
    """The drag coefficient was cda x 0 in hover: the tail rotor had nothing to hold."""
    spec = load_spec(EXAMPLES / "heli500.toml")
    root = ET.parse(gazebo_export.export(spec, tmp_path / "m")["model"]).getroot()
    blades = [p for p in root.findall("./model/plugin") if p.findtext("link_name") == "rotor_main" and p.find("cda") is not None]
    omega, radius, weight = spec.heli.head_rpm * math.pi / 30, spec.heli.rotor_diameter / 2, spec.mass_min * physics.G
    torque = sum(0.5 * physics.RHO * float(b.findtext("area")) * (omega * abs(float(b.findtext("cp").split()[0]))) ** 2 * float(b.findtext("cda")) * float(b.findtext("a0"))
                 * abs(float(b.findtext("cp").split()[0])) for b in blades)
    damping = next(p for p in root.findall("./model/plugin") if p.find("kP") is not None)
    assert all(float(damping.findtext(k)) < 0 for k in ("zW", "kP", "mQ", "nR"))  # the rate loops need the lag of the disk
    induced = weight * math.sqrt(weight / (2 * physics.RHO * math.pi * radius**2))
    assert len(blades) == 2 and torque == pytest.approx(induced / physics.FIGURE_OF_MERIT / omega, rel=0.01)


def test_a_vehicle_that_the_view_cannot_show_gives_a_clear_error(tmp_path):
    gazebo = pytest.importorskip("ardumorph.gazebo", exc_type=RuntimeError)  # the Gazebo bindings are for Linux
    with pytest.raises(ValueError, match="vehicles with lift motors"):
        gazebo.Viewer(physics.analyze(load_spec(EXAMPLES / "heli500.toml")), tmp_path)


_EXTRA = {"aileron": {"type": "aileron", "wing": 0, "span_fraction": [0.92, 0.99], "chord_fraction": 0.25, "max_deg": 22.0, "tau_s": 0.035},
          "elevator": {"type": "elevator", "wing": 0, "span_fraction": [0.0, 0.25], "chord_fraction": 0.25, "max_deg": 22.0, "tau_s": 0.035},
          "rudder": {"type": "rudder", "wing": 2, "span_fraction": [0.1, 0.9], "chord_fraction": 0.3, "max_deg": 22.0, "tau_s": 0.035}}


def _two_kinds(case):
    if case == "ruddervator + rudder":
        raw = example("plane")
        raw["wings"] = [raw["wings"][0], {"span_m": 0.65, "area_m2": 0.11, "incidence_deg": 0.0, "dihedral_deg": 38.0, "position_m": [-0.68, 0.0, -0.05], "mass_kg": 0.08},
                        {"span_m": 0.2, "area_m2": 0.02, "incidence_deg": 0.0, "dihedral_deg": 90.0, "position_m": [-0.68, 0.0, -0.1], "mass_kg": 0.02}]
        raw["surfaces"] = [raw["surfaces"][0] | {"type": "aileron"}, {"type": "ruddervator", "wing": 1, "span_fraction": [0.15, 0.95], "chord_fraction": 0.3}, _EXTRA["rudder"]]
        return raw
    raw = example("flying_wing")
    kinds = case.split(" + ")
    raw["surfaces"] = [raw["surfaces"][0] if k == "elevon" else _EXTRA[k] for k in kinds]
    return raw


@pytest.mark.parametrize("case, want", [
    ("elevon + aileron", {1: 77, 2: 78, 3: 70, 4: 4}),
    ("aileron + elevon", {1: 4, 2: 78, 3: 70, 4: 77}),
    ("elevon + elevator", {1: 77, 2: 78, 3: 70, 4: 19}),
    ("elevon + aileron + elevator", {1: 77, 2: 78, 3: 70, 4: 4, 5: 19}),
    ("ruddervator + rudder", {1: 4, 2: 79, 3: 70, 4: 80, 5: 21}),
])
def test_two_kinds_of_surface_do_not_share_a_servo(tmp_path, case, want):
    """Elevons and ailerons both use SERVO1. Before, the last surface of the specification took the channel, so the left elevon had no servo.
    The parameters, the Gazebo model and the SITL plant must have the same free channel for it."""
    from ardumorph import export, sitl
    from ardumorph.upload import read_param_file

    spec = parse_spec(_two_kinds(case))
    assert {int(k[5:-9]): f for k, f in export.servo_functions(spec).items() if f} == want
    values = read_param_file(gazebo_export.export(spec, tmp_path)["param"])
    assert {int(k[5:-9]): int(v) for k, v in values.items() if k.startswith("SERVO") and k.endswith("_FUNCTION") and v} == want
    plan = gazebo_export._surface_plan(spec)
    assert {(p["channel"] + 1, p["function"]) for p in plan} == {(ch, fn) for ch, fn in want.items() if fn != 70}
    plant = sitl.Airframe(physics.analyze(spec), 0.0)
    assert {f: ch + 1 for f, ch in plant.servo_functions.items()} == {fn: ch for ch, fn in want.items()}
    assert len(plant._surface_items) == len(spec.surfaces)


def test_a_moved_surface_servo_comes_after_the_motors_and_tilt_servos():
    """Four lift motors on SERVO5 to 8 and three surface kinds on SERVO1, 2 and 4: a second surface on a taken channel must not take a motor."""
    from ardumorph import export

    raw = example("quadplane")
    before = export.servo_functions(parse_spec(raw))
    raw["surfaces"].append({"type": "elevon", "wing": 0, "span_fraction": [0.1, 0.3], "chord_fraction": 0.25})
    after = export.servo_functions(parse_spec(raw))
    assert {k: after[k] for k, f in before.items() if f} == {k: f for k, f in before.items() if f}
    assert {77, 78} <= set(after.values()) and len([f for f in after.values() if f]) == len([f for f in before.values() if f]) + 2
