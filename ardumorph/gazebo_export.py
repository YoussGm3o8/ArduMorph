"""Export an ArduMorph airframe specification to a self-contained Gazebo Harmonic model.

Generates an SDF model whose mass, inertia, propulsion (thrust, reaction torque,
and rotor lag), wings, control surfaces, and tilt joints match the ArduMorph
physics model, ready to fly with ArduPilot SITL (`arducopter` / `arduplane --model JSON`)
and `ardupilot_gazebo`.

Frames: ArduMorph uses FRD (x forward, y right, z down). The exported Gazebo
model uses FLU (x forward, y left, z up), with `modelXYZToAirplaneXForwardZDown`
set to 180 deg about X and `gazeboXYZToNED` set to 180 deg X, 90 deg Z.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from . import aero, export as param_export, fixedwing, physics
from .frames import NON_MATRIX_FRAMES, motor_channels
from .spec import Spec

# Blade LiftDrag calibration constants (iris-style 2-blade rotor with VELOCITY joint control).
_BLADE_A0 = 0.30
_BLADE_ALPHA_STALL = 1.40
_BLADE_RADIUS_FRAC = 0.70  # centre of pressure at 70% of blade radius
_BLADE_AREA_FACTOR = 0.03  # blade area = factor * prop_diameter^2

# Small dummy inertia for massless hinge links (control surfaces and tilt nacelles).
_HINGE_MASS = 1.0e-4
_HINGE_INERTIA = np.diag([1.0e-7, 1.0e-7, 1.0e-7])


def _flu(vec) -> np.ndarray:
    """FRD vector -> FLU vector."""
    v = np.asarray(vec, dtype=float)
    return np.array([v[0], -v[1], -v[2]])


def _inertia_flu(inertia_frd: np.ndarray) -> np.ndarray:
    """3x3 inertia tensor from FRD to FLU (rotation by 180 deg about X)."""
    r = np.diag([1.0, -1.0, -1.0])
    return r @ np.asarray(inertia_frd, dtype=float) @ r.T


def _shift(mass: float, r: np.ndarray) -> np.ndarray:
    return mass * (float(r @ r) * np.eye(3) - np.outer(r, r))


def _rot_z_to(axis: np.ndarray) -> np.ndarray:
    """Rotation matrix R whose local +Z column equals unit vector `axis`."""
    z = np.asarray(axis, dtype=float)
    z = z / np.linalg.norm(z)
    ref = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    y = np.cross(z, ref)
    y = y / np.linalg.norm(y)
    x = np.cross(y, z)
    return np.column_stack([x, y, z])


def _rot_to_rpy(r: np.ndarray) -> tuple[float, float, float]:
    """3x3 rotation matrix -> intrinsic ZYX (roll, pitch, yaw) radians."""
    sy = max(-1.0, min(1.0, -float(r[2, 0])))
    pitch = math.asin(sy)
    if abs(r[2, 0]) < 0.999999:
        roll = math.atan2(float(r[2, 1]), float(r[2, 2]))
        yaw = math.atan2(float(r[1, 0]), float(r[0, 0]))
    else:
        roll = math.atan2(-float(r[1, 2]), float(r[1, 1]))
        yaw = 0.0
    return roll, pitch, yaw


def _fmt_vec(v) -> str:
    return " ".join(f"{float(x):.6g}" for x in v)


def _pose(pos, rpy=(0.0, 0.0, 0.0)) -> str:
    return f"<pose>{_fmt_vec((*pos, *rpy))}</pose>"


def _inertial_xml(mass: float, cg: np.ndarray, inertia: np.ndarray) -> str:
    return (
        "<inertial>"
        f"{_pose(cg)}"
        f"<mass>{mass:.8g}</mass>"
        "<inertia>"
        f"<ixx>{inertia[0, 0]:.8g}</ixx>"
        f"<ixy>{inertia[0, 1]:.8g}</ixy>"
        f"<ixz>{inertia[0, 2]:.8g}</ixz>"
        f"<iyy>{inertia[1, 1]:.8g}</iyy>"
        f"<iyz>{inertia[1, 2]:.8g}</iyz>"
        f"<izz>{inertia[2, 2]:.8g}</izz>"
        "</inertia>"
        "</inertial>"
    )


def _visual_xml(name: str, geometry: str, pos=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0), colour="0.3 0.3 0.3") -> str:
    return (
        f'<visual name="{name}">'
        f"{_pose(pos, rpy)}"
        f"<geometry>{geometry}</geometry>"
        f"<material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse></material>"
        "</visual>"
    )


def _box_geom(size) -> str:
    return f"<box><size>{_fmt_vec(size)}</size></box>"


def _cyl_geom(radius: float, length: float) -> str:
    return f"<cylinder><radius>{radius:.6g}</radius><length>{length:.6g}</length></cylinder>"


def _motor_servo_function(ch: int) -> int:
    """ArduPilot SERVOx_FUNCTION for 0-based motor channel index (MOT_1=33..MOT_8=40, MOT_9=82..MOT_12=85)."""
    if ch < 8:
        return 33 + ch
    return 82 + (ch - 8)


def _vehicle_kind(spec: Spec) -> str:
    """Classify the spec into a supported gazebo-export vehicle kind, or raise ValueError."""
    if spec.heli is not None:
        raise ValueError("helicopters are not supported by gazebo-export")
    if spec.frame_class in NON_MATRIX_FRAMES:
        raise ValueError(
            f"non-matrix frame class {spec.frame_class} (tricopter, singlecopter, coaxcopter, bicopter) "
            "is not supported by gazebo-export"
        )
    if spec.vtol is not None and spec.vtol.kind == "tailsitter":
        raise ValueError("tailsitters are not supported by gazebo-export")
    if spec.wings and spec.rotors and spec.vtol is None:
        raise ValueError("motor-only tailsitters are not supported by gazebo-export")
    if not spec.wings:
        return "multirotor"
    if not spec.rotors:
        return "plane"
    return spec.vtol.kind  # "quadplane" or "tiltrotor"


def _blade_lift_drag_xml(
    link_name: str,
    prop: physics.Propulsion,
    diameter: float,
    spin: int,
    derate: float = 1.0,
) -> str:
    """Two diametrically opposite LiftDrag blades calibrated to k_t*omega^2 thrust and k_q*omega^2 drag torque."""
    r_cp = _BLADE_RADIUS_FRAC * (0.5 * diameter)
    area = _BLADE_AREA_FACTOR * diameter * diameter
    cla = (derate * prop.k_t) / (physics.RHO * area * r_cp**2 * _BLADE_A0)
    cda = prop.k_q / (physics.RHO * area * r_cp**3 * _BLADE_A0)
    out = []
    for sign in (1.0, -1.0):
        cp = (sign * r_cp, 0.0, 0.0)
        fwd = (0.0, sign * float(spin), 0.0)
        out.append(
            '<plugin filename="gz-sim-lift-drag-system" name="gz::sim::systems::LiftDrag">'
            f"<a0>{_BLADE_A0:.6g}</a0>"
            f"<alpha_stall>{_BLADE_ALPHA_STALL:.6g}</alpha_stall>"
            f"<cla>{cla:.8g}</cla>"
            f"<cda>{cda:.8g}</cda>"
            "<cma>0.0</cma>"
            "<cla_stall>-0.025</cla_stall>"
            "<cda_stall>0.0</cda_stall>"
            "<cma_stall>0.0</cma_stall>"
            f"<area>{area:.8g}</area>"
            f"<air_density>{physics.RHO:.6g}</air_density>"
            f"<cp>{_fmt_vec(cp)}</cp>"
            f"<forward>{_fmt_vec(fwd)}</forward>"
            "<upward>0 0 1</upward>"
            f"<link_name>{link_name}</link_name>"
            "</plugin>"
        )
    return "".join(out)


def _rotor_control_xml(channel: int, joint_name: str, prop: physics.Propulsion, spin: int) -> str:
    """ArduPilotPlugin VELOCITY <control> matching the BLDC motor equation of physics.Propulsion."""
    v_dead = prop.resistance * prop.no_load_current
    servo_min = 1000.0 + 1000.0 * (v_dead / prop.volts)
    servo_max = 2000.0
    multiplier = float(spin) * (prop.volts - v_dead) * prop.kv
    p_gain = 1.0 / (prop.kv**2 * prop.resistance)
    max_torque = max(5.0, 5.0 * prop.volts / (prop.kv * prop.resistance))
    return (
        f'<control channel="{channel}">'
        f"<jointName>{joint_name}</jointName>"
        "<useForce>1</useForce>"
        f"<multiplier>{multiplier:.8g}</multiplier>"
        "<offset>0</offset>"
        f"<servo_min>{servo_min:.6g}</servo_min>"
        f"<servo_max>{servo_max:.6g}</servo_max>"
        "<type>VELOCITY</type>"
        f"<p_gain>{p_gain:.8g}</p_gain>"
        "<i_gain>0</i_gain>"
        "<d_gain>0</d_gain>"
        "<i_max>0</i_max>"
        "<i_min>0</i_min>"
        f"<cmd_max>{max_torque:.6g}</cmd_max>"
        f"<cmd_min>{-max_torque:.6g}</cmd_min>"
        "<rotorVelocitySlowdownSim>1</rotorVelocitySlowdownSim>"
        "</control>"
    )


def _position_control_xml(
    channel: int,
    joint_name: str,
    multiplier: float,
    offset: float,
    servo_min: float = 1000.0,
    servo_max: float = 2000.0,
    p_gain: float = 10.0,
) -> str:
    return (
        f'<control channel="{channel}">'
        f"<jointName>{joint_name}</jointName>"
        "<useForce>1</useForce>"
        f"<multiplier>{multiplier:.8g}</multiplier>"
        f"<offset>{offset:.8g}</offset>"
        f"<servo_min>{servo_min:.6g}</servo_min>"
        f"<servo_max>{servo_max:.6g}</servo_max>"
        "<type>POSITION</type>"
        f"<p_gain>{p_gain:.6g}</p_gain>"
        "<i_gain>0</i_gain>"
        "<d_gain>0.05</d_gain>"
        "<i_max>0</i_max>"
        "<i_min>0</i_min>"
        "<cmd_max>2.5</cmd_max>"
        "<cmd_min>-2.5</cmd_min>"
        "</control>"
    )


def _apply_joint_force_xml(joint_name: str) -> str:
    return (
        '<plugin filename="gz-sim-apply-joint-force-system" name="gz::sim::systems::ApplyJointForce">'
        f"<joint_name>{joint_name}</joint_name>"
        "</plugin>"
    )


def _wing_lift_drag_xml(
    area: float,
    aspect: float,
    incidence: float,
    dihedral: float,
    cp_flu: np.ndarray,
    cd0: float,
    control_joint: str | None = None,
    rad_to_cl: float = 0.0,
) -> str:
    """One gz-sim-lift-drag-system plugin for a wing or wing panel."""
    cla = 2.0 * math.pi * aspect / (2.0 + math.sqrt(4.0 + aspect**2))
    alpha_ref = 0.08  # representative cruise AoA (rad) for linear cda approximation
    cda = cd0 / alpha_ref + (cla**2 * alpha_ref) / (math.pi * aero.OSWALD * aspect)
    upward = (0.0, math.sin(dihedral), math.cos(dihedral))
    ctrl = ""
    if control_joint is not None:
        ctrl = (
            f"<control_joint_name>{control_joint}</control_joint_name>"
            f"<control_joint_rad_to_cl>{rad_to_cl:.8g}</control_joint_rad_to_cl>"
        )
    return (
        '<plugin filename="gz-sim-lift-drag-system" name="gz::sim::systems::LiftDrag">'
        f"<a0>{incidence:.8g}</a0>"
        f"<alpha_stall>{float(aero.STALL):.8g}</alpha_stall>"
        f"<cla>{cla:.8g}</cla>"
        f"<cda>{cda:.8g}</cda>"
        "<cma>0.0</cma>"
        f"<cla_stall>{-0.5 * cla:.8g}</cla_stall>"
        "<cda_stall>1.0</cda_stall>"
        "<cma_stall>0.0</cma_stall>"
        f"<area>{area:.8g}</area>"
        f"<air_density>{physics.RHO:.6g}</air_density>"
        f"<cp>{_fmt_vec(cp_flu)}</cp>"
        "<forward>1 0 0</forward>"
        f"<upward>{_fmt_vec(upward)}</upward>"
        "<link_name>base_link</link_name>"
        f"{ctrl}"
        "</plugin>"
    )


def _surface_plan(spec: Spec) -> list[dict]:
    """Assign ArduPlane servo channels and control-surface joint specs for all spec.surfaces."""
    plan = []
    ruddervator_idx = 0
    for si, surf in enumerate(spec.surfaces):
        w = spec.wings[surf.wing]
        aspect = w.span**2 / w.area
        cla = 2.0 * math.pi * aspect / (2.0 + math.sqrt(4.0 + aspect**2))
        cl_delta = cla * fixedwing.glauert_tau_f(surf.chord_fraction)
        if surf.kind == "aileron":
            # Split into left (+Y_flu) and right (-Y_flu) joints driven by channel 0 (SERVO1 = Aileron, fn 4).
            plan.append({
                "name": f"aileron_{si}_left", "wing": surf.wing, "side": 1.0,
                "channel": 0, "function": 4, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "multiplier": 2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
            plan.append({
                "name": f"aileron_{si}_right", "wing": surf.wing, "side": -1.0,
                "channel": 0, "function": 4, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "multiplier": -2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
        elif surf.kind == "elevon":
            # Left elevon: channel 0 (SERVO1 = ElevonLeft, fn 77); Right elevon: channel 1 (SERVO2 = ElevonRight, fn 78).
            plan.append({
                "name": f"elevon_{si}_left", "wing": surf.wing, "side": 1.0,
                "channel": 0, "function": 77, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "multiplier": -2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
            plan.append({
                "name": f"elevon_{si}_right", "wing": surf.wing, "side": -1.0,
                "channel": 1, "function": 78, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "multiplier": -2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
        elif surf.kind == "elevator":
            plan.append({
                "name": f"elevator_{si}", "wing": surf.wing, "side": 0.0,
                "channel": 1, "function": 19, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "multiplier": -2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
        elif surf.kind == "rudder":
            plan.append({
                "name": f"rudder_{si}", "wing": surf.wing, "side": 0.0,
                "channel": 3, "function": 21, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "multiplier": 2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
        elif surf.kind == "ruddervator":
            # Left V-tail (y_flu > 0 or first): channel 1 (fn 79 VTailLeft); Right V-tail: channel 3 (fn 80 VTailRight).
            is_left = (float(_flu(w.position)[1]) > 0.0) if abs(float(w.position[1])) > 1e-3 else (ruddervator_idx == 0)
            ruddervator_idx += 1
            ch, fn = (1, 79) if is_left else (3, 80)
            plan.append({
                "name": f"ruddervator_{si}", "wing": surf.wing, "side": 0.0,
                "channel": ch, "function": fn, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "multiplier": -2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
    return plan


def _build_model_and_params(vehicle: physics.Vehicle, payload: float) -> tuple[str, dict, float]:
    """Build model.sdf text, setup parameter dict, and ground-clearance spawn height (m)."""
    spec = vehicle.spec
    kind = _vehicle_kind(spec)
    total_mass, cg_frd, inertia_frd = physics.mass_properties(spec, payload)
    cg_flu = _flu(cg_frd)
    inertia_total_flu = _inertia_flu(inertia_frd)

    # Track child links so we can subtract their exact mass/inertia from base_link.
    child_inertials: list[tuple[float, np.ndarray, np.ndarray]] = []
    links_xml: list[str] = []
    joints_xml: list[str] = []
    plugins_xml: list[str] = []
    controls_xml: list[str] = []
    base_visuals: list[str] = [
        _visual_xml("body", _box_geom(spec.body_size), colour="0.3 0.3 0.3"),
        _visual_xml("battery", _box_geom(spec.battery_size), _flu(spec.battery_position), colour="0.1 0.1 0.1"),
        _visual_xml(
            "front",
            _box_geom((0.2 * spec.body_size[0], 0.5 * spec.body_size[1], 1.2 * spec.body_size[2])),
            (0.5 * spec.body_size[0], 0.0, 0.0),
            colour="1 0.8 0",
        ),
    ]
    if payload > 0:
        base_visuals.append(
            _visual_xml("payload", _box_geom(spec.payload_size), _flu(spec.payload_position), colour="0.2 0.7 0.3")
        )

    # Setup parameters (no rate/angle gains).
    params: dict[str, int | float] = {
        "BATT_MONITOR": 4,
        "SIM_BATT_VOLTAGE": round(spec.cells * spec.cell_v_max, 2),
    }

    # --- Rotors ---
    rotor_channel_offset = 0 if kind == "multirotor" else 4
    channels = motor_channels(spec.frame_class, len(spec.rotors)) if spec.rotors else []
    tilt_mask = spec.vtol.tilt_mask if (spec.vtol and spec.vtol.kind == "tiltrotor") else 0
    tilt_channels: dict[str, tuple[int, int]] = {}  # key -> (0-based channel, SERVOx_FUNCTION)
    if kind == "tiltrotor":
        next_ch = rotor_channel_offset + (max(channels) + 1 if channels else 0)
        if spec.vtol.tilt_type == 2:
            tilt_channels["left"] = (next_ch, 75)   # TiltMotorsFrontLeft
            tilt_channels["right"] = (next_ch + 1, 76)  # TiltMotorsFrontRight
        else:
            tilt_channels["all"] = (next_ch, 41)    # MotorTilt

    arm_radius = 0.04 * spec.prop_diameter
    for i, rotor in enumerate(spec.rotors):
        prop_i = vehicle.prop if vehicle.props is None else vehicle.props[i]
        diam_i = rotor.prop_diameter or spec.prop_diameter
        p_flu = _flu(rotor.position)
        axis_flu = _flu(rotor.axis)
        rot_r = _rot_z_to(axis_flu)
        rpy_r = _rot_to_rpy(rot_r)

        # Arm visual from origin to rotor hub.
        arm_len = float(np.linalg.norm(p_flu))
        if arm_len > 1e-4:
            arm_rpy = (0.0, math.atan2(math.hypot(p_flu[0], p_flu[1]), p_flu[2]), math.atan2(p_flu[1], p_flu[0]))
            base_visuals.append(_visual_xml(f"arm_{i}", _cyl_geom(arm_radius, arm_len), p_flu / 2.0, arm_rpy))

        # Rotor link inertia (izz = rotor_inertia about spin axis).
        m_r = min(rotor.prop_mass or spec.prop_mass, 0.05 * total_mass)
        j_r = prop_i.rotor_inertia
        i_local = np.diag([0.5 * j_r, 0.5 * j_r, j_r])
        child_inertials.append((m_r, p_flu, rot_r @ i_local @ rot_r.T))

        # Optional tilt nacelle link for tiltrotors.
        ch = channels[i]
        parent_link = "base_link"
        if tilt_mask & (1 << ch):
            tilt_link = f"tilt_{i}_link"
            tilt_joint = f"tilt_{i}_joint"
            child_inertials.append((_HINGE_MASS, p_flu, _HINGE_INERTIA))
            links_xml.append(
                f'<link name="{tilt_link}">'
                f"{_pose(p_flu)}"
                f"{_inertial_xml(_HINGE_MASS, np.zeros(3), _HINGE_INERTIA)}"
                "</link>"
            )
            joints_xml.append(
                f'<joint name="{tilt_joint}" type="revolute">'
                "<parent>base_link</parent>"
                f"<child>{tilt_link}</child>"
                "<axis><xyz>0 1 0</xyz>"
                "<limit><lower>-0.6</lower><upper>1.7</upper><effort>10</effort><velocity>10</velocity></limit>"
                "<dynamics><damping>0.05</damping></dynamics>"
                "</axis></joint>"
            )
            plugins_xml.append(_apply_joint_force_xml(tilt_joint))
            if spec.vtol.tilt_type == 2:
                side_key = "left" if p_flu[1] >= 0.0 else "right"
                t_ch, t_fn = tilt_channels[side_key]
                yaw_ang = spec.vtol.tilt_yaw_angle_deg if spec.vtol.tilt_yaw_angle_deg is not None else 30.0
                total_ang = 90.0 + yaw_ang
                tilt_mult, tilt_off = math.radians(total_ang), -yaw_ang / total_ang
            else:
                t_ch, t_fn = tilt_channels["all"]
                tilt_mult, tilt_off = math.pi / 2.0, 0.0
            controls_xml.append(_position_control_xml(t_ch, tilt_joint, tilt_mult, tilt_off, p_gain=10.0))
            params[f"SERVO{t_ch + 1}_FUNCTION"] = t_fn
            params[f"SERVO{t_ch + 1}_MIN"] = 1000
            params[f"SERVO{t_ch + 1}_MAX"] = 2000
            params[f"SERVO{t_ch + 1}_TRIM"] = 1500
            parent_link = tilt_link

        rotor_link = f"rotor_{i}"
        rotor_joint = f"rotor_{i}_joint"
        colour = "0.9 0.2 0.2" if rotor.spin > 0 else "0.2 0.3 0.9"
        links_xml.append(
            f'<link name="{rotor_link}">'
            f"{_pose(p_flu, rpy_r)}"
            f"{_inertial_xml(m_r, np.zeros(3), i_local)}"
            f'{_visual_xml(f"rotor_{i}_disc", _cyl_geom(0.5 * diam_i, 0.005), colour=colour)}'
            "</link>"
        )
        joints_xml.append(
            f'<joint name="{rotor_joint}" type="revolute">'
            f"<parent>{parent_link}</parent>"
            f"<child>{rotor_link}</child>"
            "<axis><xyz>0 0 1</xyz>"
            "<limit><lower>-1e16</lower><upper>1e16</upper></limit>"
            "</axis></joint>"
        )
        plugins_xml.append(_blade_lift_drag_xml(rotor_link, prop_i, diam_i, rotor.spin, float(vehicle.derate[i])))
        plugins_xml.append(_apply_joint_force_xml(rotor_joint))
        servo_ch = rotor_channel_offset + ch
        controls_xml.append(_rotor_control_xml(servo_ch, rotor_joint, prop_i, rotor.spin))
        params[f"SERVO{servo_ch + 1}_FUNCTION"] = _motor_servo_function(ch)
        params[f"SERVO{servo_ch + 1}_MIN"] = 1000
        params[f"SERVO{servo_ch + 1}_MAX"] = 2000

    # --- Forward cruise propeller (planes and quadplanes) ---
    if kind in ("plane", "quadplane"):
        prop_c = vehicle.prop
        diam_c = spec.prop_diameter
        p_cruise = np.array([0.5 * spec.body_size[0] + 0.03, 0.0, 0.0])
        rot_c = _rot_z_to(np.array([1.0, 0.0, 0.0]))
        rpy_c = _rot_to_rpy(rot_c)
        m_c = min(spec.prop_mass, 0.02 * total_mass)
        j_c = prop_c.rotor_inertia
        i_c_local = np.diag([0.5 * j_c, 0.5 * j_c, j_c])
        child_inertials.append((m_c, p_cruise, rot_c @ i_c_local @ rot_c.T))
        links_xml.append(
            '<link name="prop_cruise">'
            f"{_pose(p_cruise, rpy_c)}"
            f"{_inertial_xml(m_c, np.zeros(3), i_c_local)}"
            f'{_visual_xml("prop_cruise_disc", _cyl_geom(0.5 * diam_c, 0.005), colour="0.9 0.2 0.2")}'
            "</link>"
        )
        joints_xml.append(
            '<joint name="prop_cruise_joint" type="revolute">'
            "<parent>base_link</parent>"
            "<child>prop_cruise</child>"
            "<axis><xyz>0 0 1</xyz>"
            "<limit><lower>-1e16</lower><upper>1e16</upper></limit>"
            "</axis></joint>"
        )
        plugins_xml.append(_blade_lift_drag_xml("prop_cruise", prop_c, diam_c, 1, 1.0))
        plugins_xml.append(_apply_joint_force_xml("prop_cruise_joint"))
        controls_xml.append(_rotor_control_xml(2, "prop_cruise_joint", prop_c, 1))
        params["SERVO3_FUNCTION"] = 70  # Throttle
        params["SERVO3_MIN"] = 1000
        params["SERVO3_MAX"] = 2000
        params["SERVO3_TRIM"] = 1000

    # --- Wings & control surfaces ---
    surf_plan = _surface_plan(spec) if spec.wings else []
    surf_by_wing: dict[int, list[dict]] = {}
    for entry in surf_plan:
        surf_by_wing.setdefault(entry["wing"], []).append(entry)

    for wi, wing in enumerate(spec.wings):
        chord = wing.area / wing.span
        aspect = wing.span**2 / wing.area
        cp_base = _flu(wing.position)
        # Visual box for the wing.
        w_rpy = (wing.dihedral, -wing.incidence, 0.0)
        base_visuals.append(
            _visual_xml(f"wing_{wi}", _box_geom((chord, wing.span, max(0.01, 0.02 * chord))), cp_base, w_rpy, colour="0.85 0.85 0.9")
        )
        wing_surfs = surf_by_wing.get(wi, [])
        if not wing_surfs:
            plugins_xml.append(_wing_lift_drag_xml(wing.area, aspect, wing.incidence, wing.dihedral, cp_base, spec.cd0))
            continue

        # Split symmetric aileron/elevon wing into left/right controlled panels + optional fixed center panel.
        paired = [s for s in wing_surfs if s["side"] != 0.0]
        if paired:
            sf0, sf1 = paired[0]["span_fraction"]
            ctrl_frac = sf1 - sf0
            center_frac = max(0.0, 1.0 - ctrl_frac)
            if center_frac > 0.01:
                plugins_xml.append(
                    _wing_lift_drag_xml(wing.area * center_frac, aspect, wing.incidence, wing.dihedral, cp_base, spec.cd0)
                )
            y_mid = 0.5 * (sf0 + sf1) * (0.5 * wing.span)
            panel_area = 0.5 * wing.area * ctrl_frac
            for s in paired:
                side = s["side"]
                cp_panel = cp_base + np.array([
                    -y_mid * math.tan(wing.sweep),
                    side * y_mid * math.cos(wing.dihedral),
                    y_mid * math.sin(wing.dihedral),
                ])
                panel_dihedral = side * wing.dihedral if abs(float(wing.position[1])) < 1e-3 else wing.dihedral
                jname = f"{s['name']}_joint"
                lname = f"{s['name']}_link"
                child_inertials.append((_HINGE_MASS, cp_panel, _HINGE_INERTIA))
                links_xml.append(
                    f'<link name="{lname}">{_pose(cp_panel)}{_inertial_xml(_HINGE_MASS, np.zeros(3), _HINGE_INERTIA)}</link>'
                )
                joints_xml.append(
                    f'<joint name="{jname}" type="revolute">'
                    "<parent>base_link</parent>"
                    f"<child>{lname}</child>"
                    "<axis><xyz>0 1 0</xyz>"
                    f"<limit><lower>{-s['max_deflection']:.6g}</lower><upper>{s['max_deflection']:.6g}</upper>"
                    "<effort>5</effort><velocity>20</velocity></limit>"
                    "<dynamics><damping>0.02</damping></dynamics>"
                    "</axis></joint>"
                )
                plugins_xml.append(_apply_joint_force_xml(jname))
                plugins_xml.append(
                    _wing_lift_drag_xml(
                        panel_area, aspect, wing.incidence, panel_dihedral, cp_panel, spec.cd0,
                        control_joint=jname, rad_to_cl=s["rad_to_cl"],
                    )
                )
                controls_xml.append(_position_control_xml(s["channel"], jname, s["multiplier"], s["offset"]))
                params[f"SERVO{s['channel'] + 1}_FUNCTION"] = s["function"]
                params[f"SERVO{s['channel'] + 1}_MIN"] = 1000
                params[f"SERVO{s['channel'] + 1}_MAX"] = 2000
                params[f"SERVO{s['channel'] + 1}_TRIM"] = 1500
        else:
            s = wing_surfs[0]
            jname = f"{s['name']}_joint"
            lname = f"{s['name']}_link"
            child_inertials.append((_HINGE_MASS, cp_base, _HINGE_INERTIA))
            links_xml.append(
                f'<link name="{lname}">{_pose(cp_base)}{_inertial_xml(_HINGE_MASS, np.zeros(3), _HINGE_INERTIA)}</link>'
            )
            joints_xml.append(
                f'<joint name="{jname}" type="revolute">'
                "<parent>base_link</parent>"
                f"<child>{lname}</child>"
                "<axis><xyz>0 1 0</xyz>"
                f"<limit><lower>{-s['max_deflection']:.6g}</lower><upper>{s['max_deflection']:.6g}</upper>"
                "<effort>5</effort><velocity>20</velocity></limit>"
                "<dynamics><damping>0.02</damping></dynamics>"
                "</axis></joint>"
            )
            plugins_xml.append(_apply_joint_force_xml(jname))
            plugins_xml.append(
                _wing_lift_drag_xml(
                    wing.area, aspect, wing.incidence, wing.dihedral, cp_base, spec.cd0,
                    control_joint=jname, rad_to_cl=s["rad_to_cl"],
                )
            )
            controls_xml.append(_position_control_xml(s["channel"], jname, s["multiplier"], s["offset"]))
            params[f"SERVO{s['channel'] + 1}_FUNCTION"] = s["function"]
            params[f"SERVO{s['channel'] + 1}_MIN"] = 1000
            params[f"SERVO{s['channel'] + 1}_MAX"] = 2000
            params[f"SERVO{s['channel'] + 1}_TRIM"] = 1500

    # --- Base link exact mass/inertia subtraction ---
    m_children = sum(m for m, _, _ in child_inertials)
    m_base = total_mass - m_children
    cg_base = (total_mass * cg_flu - sum((m * p for m, p, _ in child_inertials), np.zeros(3))) / m_base
    i_base = (
        inertia_total_flu
        - _shift(m_base, cg_base - cg_flu)
        - sum((i_c + _shift(m, p - cg_flu) for m, p, i_c in child_inertials), np.zeros((3, 3)))
    )

    # Collision geometry & spawn height so lowest point rests cleanly on z = 0.
    lowest_z = min(
        -0.5 * float(spec.body_size[2]),
        float(_flu(spec.battery_position)[2]) - 0.5 * float(spec.battery_size[2]),
    )
    if payload > 0:
        lowest_z = min(lowest_z, float(_flu(spec.payload_position)[2]) - 0.5 * float(spec.payload_size[2]))
    if kind in ("plane", "quadplane"):
        # Ensure nose prop clears the ground on runway takeoff.
        lowest_z = min(lowest_z, -0.6 * spec.prop_diameter)
    else:
        lowest_z = min(lowest_z, -0.05 - 0.5 * float(spec.body_size[2]))
    coll_h = max(0.05, -lowest_z + 0.5 * float(spec.body_size[2]))
    coll_z = lowest_z + 0.5 * coll_h
    coll_xy = (
        max(float(spec.body_size[0]), 0.3),
        max(float(spec.body_size[1]), 0.3),
    )
    mu = 0.05 if kind in ("plane", "quadplane") else 1.0
    collision_xml = (
        '<collision name="base_collision">'
        f"{_pose((0.0, 0.0, coll_z))}"
        f"<geometry>{_box_geom((coll_xy[0], coll_xy[1], coll_h))}</geometry>"
        f"<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>"
        "</collision>"
    )
    spawn_z = -lowest_z + 0.01

    imu_sensor_xml = (
        '<sensor name="imu_sensor" type="imu">'
        '<pose degrees="true">0 0 0 180 0 0</pose>'
        "<always_on>1</always_on>"
        "<update_rate>1000</update_rate>"
        "</sensor>"
    )

    base_link_xml = (
        '<link name="base_link">'
        f"{_inertial_xml(m_base, cg_base, i_base)}"
        f"{collision_xml}"
        f'{"".join(base_visuals)}'
        f"{imu_sensor_xml}"
        "</link>"
    )

    ardupilot_plugin_xml = (
        '<plugin name="ArduPilotPlugin" filename="ArduPilotPlugin">'
        "<fdm_addr>127.0.0.1</fdm_addr>"
        "<fdm_port_in>9002</fdm_port_in>"
        "<connectionTimeoutMaxCount>5</connectionTimeoutMaxCount>"
        "<lock_step>1</lock_step>"
        "<have_32_channels>0</have_32_channels>"
        '<modelXYZToAirplaneXForwardZDown degrees="true">0 0 0 180 0 0</modelXYZToAirplaneXForwardZDown>'
        '<gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>'
        "<imuName>base_link::imu_sensor</imuName>"
        f'{"".join(controls_xml)}'
        "</plugin>"
    )

    model_sdf = (
        '<?xml version="1.0"?>\n'
        '<sdf version="1.9">\n'
        f'  <model name="{spec.name}">\n'
        f"    {base_link_xml}\n"
        + "".join(f"    {x}\n" for x in links_xml)
        + "".join(f"    {x}\n" for x in joints_xml)
        + "".join(f"    {x}\n" for x in plugins_xml)
        + f"    {ardupilot_plugin_xml}\n"
        "  </model>\n"
        "</sdf>\n"
    )

    # --- Firmware setup parameters ---
    if kind == "multirotor":
        params |= {
            "FRAME_CLASS": spec.frame_class if spec.frame_class is not None else 17,
            "MOT_PWM_MIN": 1000,
            "MOT_PWM_MAX": 2000,
            "MOT_SPIN_MIN": physics.SPIN_MIN,
            "MOT_SPIN_MAX": physics.SPIN_MAX,
            "MOT_THST_EXPO": param_export._round(vehicle.prop.expo),
            "MOT_BAT_VOLT_MAX": param_export._round(spec.cells * spec.cell_v_max),
            "MOT_BAT_VOLT_MIN": param_export._round(spec.cells * spec.cell_v_min),
        }
        if spec.frame_class is not None:
            params["FRAME_TYPE"] = spec.frame_type
    else:
        # ArduPlane / QuadPlane / Tiltrotor
        params |= {
            "INS_ACCOFFS_X": 0.001,
            "INS_ACCOFFS_Y": 0.001,
            "INS_ACCOFFS_Z": 0.001,
            "INS_ACCSCAL_X": 1.001,
            "INS_ACCSCAL_Y": 1.001,
            "INS_ACCSCAL_Z": 1.001,
            "INS_GYR_CAL": 0,
            "ARSPD_TYPE": 0,
        }
        if spec.cruise is not None:
            params["AIRSPEED_CRUISE"] = round(spec.cruise, 1)
        if spec.airspeed_min is not None:
            params["AIRSPEED_MIN"] = round(spec.airspeed_min)
        if spec.airspeed_max is not None:
            params["AIRSPEED_MAX"] = round(spec.airspeed_max)
        if any(s.kind in ("elevon", "ruddervator") for s in spec.surfaces):
            params["MIXING_GAIN"] = fixedwing.MIXING_GAIN
        if kind in ("quadplane", "tiltrotor"):
            params |= {
                "Q_ENABLE": 1,
                "Q_FRAME_CLASS": spec.frame_class if spec.frame_class is not None else 17,
                "Q_M_PWM_MIN": 1000,
                "Q_M_PWM_MAX": 2000,
                "Q_M_SPIN_MIN": physics.SPIN_MIN,
                "Q_M_SPIN_MAX": physics.SPIN_MAX,
                "Q_M_THST_EXPO": param_export._round(vehicle.prop.expo),
                "Q_M_BAT_VOLT_MAX": param_export._round(spec.cells * spec.cell_v_max),
                "Q_M_BAT_VOLT_MIN": param_export._round(spec.cells * spec.cell_v_min),
            }
            if spec.frame_class is not None:
                params["Q_FRAME_TYPE"] = spec.frame_type
            if kind == "tiltrotor":
                vt = spec.vtol
                params |= {
                    "Q_TILT_ENABLE": 1,
                    "Q_TILT_MASK": vt.tilt_mask,
                    "Q_TILT_TYPE": vt.tilt_type,
                    "Q_TILT_MAX": param_export._round(vt.tilt_max_deg),
                }
                if vt.tilt_type == 2:
                    yaw_ang = vt.tilt_yaw_angle_deg if vt.tilt_yaw_angle_deg is not None else 30.0
                    params["Q_TILT_YAW_ANGLE"] = param_export._round(yaw_ang)

    return model_sdf, params, spawn_z


def _model_config(name: str) -> str:
    return (
        '<?xml version="1.0"?>\n'
        "<model>\n"
        f"  <name>{name}</name>\n"
        "  <version>1.0</version>\n"
        '  <sdf version="1.9">model.sdf</sdf>\n'
        "  <author><name>ArduMorph</name></author>\n"
        f"  <description>Gazebo Harmonic physics model exported by ArduMorph for {name}.</description>\n"
        "</model>\n"
    )


def _world_sdf(name: str, spawn_z: float) -> str:
    plugins = "".join(
        f'    <plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}"/>\n'
        for f, n in (
            ("physics", "Physics"),
            ("user-commands", "UserCommands"),
            ("scene-broadcaster", "SceneBroadcaster"),
            ("imu", "Imu"),
        )
    )
    ground = (
        '    <model name="ground">\n'
        "      <static>true</static>\n"
        '      <link name="link">\n'
        '        <collision name="ground_collision">\n'
        "          <geometry><plane><normal>0 0 1</normal><size>1000 1000</size></plane></geometry>\n"
        "          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>\n"
        "        </collision>\n"
        '        <visual name="grass">\n'
        "          <geometry><plane><normal>0 0 1</normal><size>1000 1000</size></plane></geometry>\n"
        "          <material><ambient>0.35 0.5 0.3 1</ambient><diffuse>0.35 0.5 0.3 1</diffuse></material>\n"
        "        </visual>\n"
        '        <visual name="runway">\n'
        "          <pose>0 150 0.005 0 0 0</pose>\n"
        "          <geometry><box><size>12 400 0.01</size></box></geometry>\n"
        "          <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>\n"
        "        </visual>\n"
        '        <visual name="centerline">\n'
        "          <pose>0 150 0.011 0 0 0</pose>\n"
        "          <geometry><box><size>0.2 380 0.002</size></box></geometry>\n"
        "          <material><ambient>0.9 0.9 0.9 1</ambient><diffuse>0.9 0.9 0.9 1</diffuse></material>\n"
        "        </visual>\n"
        "      </link>\n"
        "    </model>\n"
    )
    sun = (
        '    <light type="directional" name="sun">\n'
        "      <cast_shadows>true</cast_shadows>\n"
        "      <pose>0 0 10 0 0 0</pose>\n"
        "      <diffuse>0.8 0.8 0.8 1</diffuse>\n"
        "      <specular>0.2 0.2 0.2 1</specular>\n"
        "      <direction>-0.5 0.1 -0.9</direction>\n"
        "    </light>\n"
    )
    coords = (
        "    <spherical_coordinates>\n"
        "      <latitude_deg>-35.363262</latitude_deg>\n"
        "      <longitude_deg>149.165237</longitude_deg>\n"
        "      <elevation>584</elevation>\n"
        "      <heading_deg>0</heading_deg>\n"
        "      <surface_model>EARTH_WGS84</surface_model>\n"
        "    </spherical_coordinates>\n"
    )
    include = (
        "    <include>\n"
        f"      <uri>model://{name}</uri>\n"
        f'      <pose degrees="true">0 0 {spawn_z:.4f} 0 0 90</pose>\n'
        "    </include>\n"
    )
    return (
        '<?xml version="1.0"?>\n'
        '<sdf version="1.9">\n'
        f'  <world name="{name}_world">\n'
        '    <physics name="1ms" type="ignore">\n'
        "      <max_step_size>0.001</max_step_size>\n"
        "      <real_time_factor>1.0</real_time_factor>\n"
        "    </physics>\n"
        f"{plugins}"
        f"{coords}"
        f"{sun}"
        f"{ground}"
        f"{include}"
        "  </world>\n"
        "</sdf>\n"
    )


def _readme(spec: Spec, kind: str, payload: float) -> str:
    name = spec.name
    if kind == "multirotor":
        binary = "arducopter"
        base_defaults = "~/ardumorph-sitl/ardupilot/Tools/autotest/default_params/copter.parm"
        defaults_arg = f"{base_defaults},{name}.param"
    else:
        binary = "arduplane"
        defaults_arg = f"{name}.param"
    extra = ""
    if spec.frame_class is None and spec.rotors:
        extra = (
            "\nNote: this airframe uses a custom motor layout (FRAME_CLASS = 17).\n"
            "Copy ardumorph.lua from `ardumorph predict` into the SITL scripts/ folder\n"
            "and load ardumorph.param so the scripting mixer runs.\n"
        )
    return (
        f"ArduMorph Gazebo Harmonic export: {name} ({kind}, payload {payload:.3f} kg)\n"
        "====================================================================\n\n"
        "Files:\n"
        f"  {name}/model.sdf     Gazebo Harmonic physics model\n"
        f"  {name}/model.config  Model metadata\n"
        f"  {name}_world.sdf     Runway world with the model\n"
        f"  {name}.param         Frame and servo setup parameters (no rate/angle gains)\n\n"
        "1. Start Gazebo Harmonic (in WSL / Linux):\n"
        "   export GZ_SIM_SYSTEM_PLUGIN_PATH=~/gz_ws/src/ardupilot_gazebo/build:$GZ_SIM_SYSTEM_PLUGIN_PATH\n"
        "   export GZ_SIM_RESOURCE_PATH=$(pwd):$GZ_SIM_RESOURCE_PATH\n"
        f"   gz sim -r {name}_world.sdf\n"
        f"   # Headless: gz sim -s -r {name}_world.sdf\n\n"
        "2. Start ArduPilot SITL (without sim_vehicle.py):\n"
        f"   ~/ardumorph-sitl/ardupilot/build/sitl/bin/{binary} --model JSON --speedup 1 -I0 \\\n"
        f"     --defaults {defaults_arg}\n\n"
        "3. Test with an ArduMorph tune on top:\n"
        f"   ~/ardumorph-sitl/ardupilot/build/sitl/bin/{binary} --model JSON --speedup 1 -I0 \\\n"
        f"     --defaults {defaults_arg},/path/to/{name}_ardumorph/ardumorph.param\n"
        f"{extra}\n"
        "Supported vehicle kinds: matrix multirotors, fixed-wing planes, QuadPlanes, tiltrotors.\n"
        "Not supported yet: helicopters, non-matrix rotorcraft (tricopter, singlecopter, coaxcopter, bicopter), tailsitters.\n"
    )


def export(spec: Spec, out_dir: str | Path, payload: float = 0.0) -> dict[str, Path]:
    """Write a self-contained Gazebo Harmonic model, world, setup .param, and README.txt."""
    if payload < 0:
        raise ValueError(f"payload must be >= 0, got {payload}")
    kind = _vehicle_kind(spec)
    vehicle = physics.analyze(spec)
    model_sdf, params, spawn_z = _build_model_and_params(vehicle, payload)

    out = Path(out_dir)
    model_dir = out / spec.name
    model_dir.mkdir(parents=True, exist_ok=True)

    paths = {
        "model": model_dir / "model.sdf",
        "config": model_dir / "model.config",
        "world": out / f"{spec.name}_world.sdf",
        "param": out / f"{spec.name}.param",
        "readme": out / "README.txt",
    }
    paths["model"].write_text(model_sdf, encoding="utf-8")
    paths["config"].write_text(_model_config(spec.name), encoding="utf-8")
    paths["world"].write_text(_world_sdf(spec.name, spawn_z), encoding="utf-8")
    paths["param"].write_text(
        param_export.param_file(params, f"ArduMorph Gazebo setup for {spec.name}"),
        encoding="utf-8",
    )
    paths["readme"].write_text(_readme(spec, kind, payload), encoding="utf-8")
    return paths
