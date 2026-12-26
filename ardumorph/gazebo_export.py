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
from types import SimpleNamespace

import numpy as np

from . import aero, export as param_export, fixedwing, look, physics
from .frames import motor_channels
from .spec import Spec

# Blade LiftDrag calibration constants (iris-style 2-blade rotor with VELOCITY joint control).
_BLADE_ALPHA_STALL = 1.40
_BLADE_A0 = 0.1  # rad, of the variable-pitch blades of a helicopter
_BLADE_RADIUS_FRAC = 0.70  # centre of pressure at 70% of blade radius
_BLADE_AREA_FACTOR = 0.03  # blade area = factor * prop_diameter^2

# Small dummy inertia for massless hinge links (control surfaces and sensor/pitch hinges).
_HINGE_MASS = 1.0e-4
_HINGE_INERTIA = np.diag([1.0e-7, 1.0e-7, 1.0e-7])

# Servo joints (tilt, yaw servo, control surfaces, blade pitch): a light link, and a joint that is the first-order servo lag of the specification
# (damping = _SERVO_P x tau_s, no derivative term). A derivative term on a hinge of 1e-7 kg m^2 moved an elevon at 20 rad/s, on each physics step. The servo reaction torque goes into the body: a heavy nacelle (1e-3 kg m^2)
# on a stiff joint (p 15, d 0.25) gave the tricopter a 20 to 23 Hz roll mode.
_NACELLE_MASS = 0.02
_NACELLE_INERTIA = np.diag([2.0e-5, 2.0e-5, 2.0e-5])
_SERVO_P = 2.0


def _flu(vec) -> np.ndarray:
    """FRD vector -> FLU vector."""
    v = np.asarray(vec, dtype=float)
    return np.array([v[0], -v[1], -v[2]])


def _inertia_flu(inertia_frd: np.ndarray) -> np.ndarray:
    """3x3 inertia tensor from FRD to FLU (rotation by 180 deg about X)."""
    r = np.diag([1.0, -1.0, -1.0])
    return r @ np.asarray(inertia_frd, dtype=float) @ r.T


def _servo(params: dict, ch: int, function: int, trim: int | None = 1500) -> None:
    """Set the SERVO function and the 1000..2000 us range of the 0-based channel `ch`."""
    params[f"SERVO{ch + 1}_FUNCTION"] = function
    params[f"SERVO{ch + 1}_MIN"] = 1000
    params[f"SERVO{ch + 1}_MAX"] = 2000
    if trim is not None:
        params[f"SERVO{ch + 1}_TRIM"] = trim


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


def _box_geom(size) -> str:
    return f"<box><size>{_fmt_vec(size)}</size></box>"


_motor_servo_function = param_export._motor_servo_function


def _vehicle_kind(spec: Spec) -> str:
    """Classify the spec into a gazebo-export vehicle kind."""
    if spec.heli is not None:
        return "heli"
    if (spec.vtol is not None and spec.vtol.kind == "tailsitter") or (spec.wings and spec.rotors and spec.vtol is None):
        return "tailsitter"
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
    a0 = math.atan(aero.ZERO_THRUST_ADVANCE * prop.pitch / (2 * math.pi * r_cp))  # no thrust at the axial speed of aero.py
    cla = (derate * prop.k_t) / (physics.RHO * area * r_cp**2 * a0)
    cda = prop.k_q / (physics.RHO * area * r_cp**3 * a0)
    out = []
    for sign in (1.0, -1.0):
        cp = (sign * r_cp, 0.0, 0.0)
        fwd = (0.0, sign * float(spin), 0.0)
        out.append(
            '<plugin filename="gz-sim-lift-drag-system" name="gz::sim::systems::LiftDrag">'
            f"<a0>{a0:.6g}</a0>"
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
    p_gain: float = _SERVO_P,
    d_gain: float = 0.0,
    cmd_max: float = 2.5,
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
        f"<d_gain>{d_gain:.6g}</d_gain>"
        "<i_max>0</i_max>"
        "<i_min>0</i_min>"
        f"<cmd_max>{cmd_max:.6g}</cmd_max>"
        f"<cmd_min>{-cmd_max:.6g}</cmd_min>"
        "</control>"
    )


def _apply_joint_force_xml(joint_name: str) -> str:
    return (
        '<plugin filename="gz-sim-apply-joint-force-system" name="gz::sim::systems::ApplyJointForce">'
        f"<joint_name>{joint_name}</joint_name>"
        "</plugin>"
    )


def _wing_lift_drag_xml(
    wing,
    area: float,
    aspect: float,
    dihedral: float,
    cp_flu: np.ndarray,
    control_joint: str | None = None,
    rad_to_cl: float = 0.0,
) -> str:
    """One gz-sim-lift-drag-system plugin for a wing or wing panel. wing: a Wing (incidence and airfoil), None: a flat fin."""
    incidence, zero_lift, stall = (0.0, 0.0, aero.STALL) if wing is None else (wing.incidence, wing.zero_lift, wing.stall)
    stall = stall - zero_lift  # the plugin measures the angle from the zero-lift line
    cla = 2.0 * math.pi * aspect / (2.0 + math.sqrt(4.0 + aspect**2))
    alpha_ref = 0.08  # representative cruise AoA (rad): the plugin has a linear drag, so only the induced drag is here (_fixed_drag_xml)
    cda = (cla**2 * alpha_ref) / (math.pi * aero.OSWALD * aspect)
    # after the stall: the lift goes to 0 and the drag to that of a flat plate (2) at 90 deg. A tailsitter flies there in each transition
    past = math.pi / 2 - stall
    cla_stall, cda_stall = -cla * stall / past, (2.0 - cda * stall) / past
    # High-incidence wings (tailsitters, 20..90 deg) align forward/upward with the wing chord so cruise AoA is ~0 (unstalled).
    if abs(incidence) > 0.25:
        c, s = math.cos(incidence), math.sin(incidence)
        cd, sd = math.cos(dihedral), math.sin(dihedral)
        forward = (c, 0.0, s)
        upward = (-s * cd, sd, c * cd)
        a0 = -zero_lift
    else:
        forward = (1.0, 0.0, 0.0)
        upward = (0.0, math.sin(dihedral), math.cos(dihedral))
        a0 = incidence - zero_lift
    ctrl = ""
    if control_joint is not None:
        ctrl = (
            f"<control_joint_name>{control_joint}</control_joint_name>"
            f"<control_joint_rad_to_cl>{rad_to_cl:.8g}</control_joint_rad_to_cl>"
        )
    return (
        '<plugin filename="gz-sim-lift-drag-system" name="gz::sim::systems::LiftDrag">'
        f"<a0>{a0:.8g}</a0>"
        f"<alpha_stall>{stall:.8g}</alpha_stall>"
        f"<cla>{cla:.8g}</cla>"
        f"<cda>{cda:.8g}</cda>"
        "<cma>0.0</cma>"
        f"<cla_stall>{cla_stall:.8g}</cla_stall>"
        f"<cda_stall>{cda_stall:.8g}</cda_stall>"
        "<cma_stall>0.0</cma_stall>"
        f"<area>{area:.8g}</area>"
        f"<air_density>{physics.RHO:.6g}</air_density>"
        f"<cp>{_fmt_vec(cp_flu)}</cp>"
        f"<forward>{_fmt_vec(forward)}</forward>"
        f"<upward>{_fmt_vec(upward)}</upward>"
        "<link_name>base_link</link_name>"
        f"{ctrl}"
        "</plugin>"
    )


def _fixed_drag_xml(spec: Spec, cp_flu: np.ndarray) -> str:
    """The drag of the body and the profile drag of the wings. The drag of a LiftDrag wing is linear and zero at a zero angle of attack.
    Two plates at 45 and -45 deg to the flight direction have a constant sum: one gets what the other loses when the angle of attack changes, up to 45 deg.
    The drag is too low in sideslip and zero in backward flight.
    A plate across the flow has no force: the plugin needs a forward axis with a part along the velocity."""
    wing = max(spec.wings, key=lambda w: w.area)
    tilt = wing.incidence if abs(wing.incidence) > 0.25 else 0.0  # as in _wing_lift_drag_xml
    drag_area = spec.body_drag_area + spec.cd0 * sum(w.area for w in spec.wings)
    axis = lambda angle: _fmt_vec((math.cos(angle), 0.0, math.sin(angle)))
    return "".join(
        '<plugin filename="gz-sim-lift-drag-system" name="gz::sim::systems::LiftDrag">'
        f"<a0>0</a0><alpha_stall>3.2</alpha_stall><cla>0</cla><cda>{0.5 * drag_area / (0.25 * math.pi):.8g}</cda><cma>0</cma>"
        "<cla_stall>0</cla_stall><cda_stall>0</cda_stall><cma_stall>0</cma_stall>"
        f"<area>1</area><air_density>{physics.RHO:.6g}</air_density><cp>{_fmt_vec(cp_flu)}</cp>"
        f"<forward>{axis(tilt + side)}</forward><upward>{axis(tilt + side + 0.5 * math.pi)}</upward>"
        "<link_name>base_link</link_name></plugin>"
        for side in (0.25 * math.pi, -0.25 * math.pi)
    )


def _surface_plan(spec: Spec) -> list[dict]:
    """Assign ArduPlane servo channels and control-surface joint specs for all spec.surfaces."""
    plan = []
    channel = {fn: int(key[5:-9]) - 1 for key, fn in param_export.servo_functions(spec).items()}  # function -> 0-based channel
    for si, surf in enumerate(spec.surfaces):
        w = spec.wings[surf.wing]
        aspect = w.span**2 / w.area
        cla = 2.0 * math.pi * aspect / (2.0 + math.sqrt(4.0 + aspect**2))
        cl_delta = cla * fixedwing.glauert_tau_f(surf.chord_fraction)
        if surf.kind == "aileron":
            # Split into left (+Y_flu) and right (-Y_flu) joints driven by one channel (Aileron, fn 4; usually SERVO1).
            plan.append({
                "name": f"aileron_{si}_left", "wing": surf.wing, "side": 1.0,
                "channel": channel[4], "function": 4, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "tau": surf.tau_servo, "multiplier": 2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
            plan.append({
                "name": f"aileron_{si}_right", "wing": surf.wing, "side": -1.0,
                "channel": channel[4], "function": 4, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "tau": surf.tau_servo, "multiplier": -2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
        elif surf.kind == "elevon":
            # Left elevon: ElevonLeft (fn 77, usually SERVO1); right elevon: ElevonRight (fn 78, usually SERVO2).
            plan.append({
                "name": f"elevon_{si}_left", "wing": surf.wing, "side": 1.0,
                "channel": channel[77], "function": 77, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "tau": surf.tau_servo, "multiplier": -2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
            plan.append({
                "name": f"elevon_{si}_right", "wing": surf.wing, "side": -1.0,
                "channel": channel[78], "function": 78, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "tau": surf.tau_servo, "multiplier": -2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
        elif surf.kind == "elevator":
            plan.append({
                "name": f"elevator_{si}", "wing": surf.wing, "side": 0.0,
                "channel": channel[19], "function": 19, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "tau": surf.tau_servo, "multiplier": -2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
        elif surf.kind == "rudder":
            plan.append({
                "name": f"rudder_{si}", "wing": surf.wing, "side": 0.0,
                "channel": channel[21], "function": 21, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "tau": surf.tau_servo,
                # as sitl.py: the sign follows the side the fin leans to (the y of its lift normal)
                "multiplier": (2.0 if math.sin(w.dihedral) >= 0.0 else -2.0) * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
        elif surf.kind == "ruddervator" and abs(float(w.position[1])) <= 1e-3:
            # one centered V-tail wing: the left half (+Y_flu) on VTAIL_LEFT (79), the right half on VTAIL_RIGHT (80)
            for name, side, fn in (("left", 1.0, 79), ("right", -1.0, 80)):
                plan.append({
                    "name": f"ruddervator_{si}_{name}", "wing": surf.wing, "side": side,
                    "channel": channel[fn], "function": fn, "span_fraction": surf.span_fraction,
                    "max_deflection": surf.max_deflection, "tau": surf.tau_servo, "multiplier": -2.0 * surf.max_deflection,
                    "offset": -0.5, "rad_to_cl": cl_delta,
                })
        elif surf.kind == "ruddervator":
            # Left V-tail (y_flu > 0): VTailLeft (fn 79, usually SERVO2); right V-tail: VTailRight (fn 80, usually SERVO4).
            is_left = float(_flu(w.position)[1]) > 0.0
            fn = 79 if is_left else 80
            plan.append({
                "name": f"ruddervator_{si}", "wing": surf.wing, "side": 0.0,
                "channel": channel[fn], "function": fn, "span_fraction": surf.span_fraction,
                "max_deflection": surf.max_deflection, "tau": surf.tau_servo, "multiplier": -2.0 * surf.max_deflection,
                "offset": -0.5, "rad_to_cl": cl_delta,
            })
    return plan


def _controlled_blade_lift_drag_xml(
    link_name: str,
    r_cp: float,
    area: float,
    rad_to_cl: float,
    cda: float,
    spin: int,
    control_joint: str,
) -> str:
    """Two diametrically opposite variable-pitch LiftDrag blades driven by a collective/tail pitch joint. The drag coefficient is
    cda x the angle of attack: _BLADE_A0 gives a drag torque in hover, and no lift (cla = 0)."""
    out = []
    for sign in (1.0, -1.0):
        cp = (sign * r_cp, 0.0, 0.0)
        fwd = (0.0, sign * float(spin), 0.0)
        out.append(
            '<plugin filename="gz-sim-lift-drag-system" name="gz::sim::systems::LiftDrag">'
            f"<a0>{_BLADE_A0:.6g}</a0>"
            f"<alpha_stall>{_BLADE_ALPHA_STALL:.6g}</alpha_stall>"
            "<cla>0.0</cla>"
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
            f"<control_joint_name>{control_joint}</control_joint_name>"
            f"<control_joint_rad_to_cl>{rad_to_cl:.8g}</control_joint_rad_to_cl>"
            "</plugin>"
        )
    return "".join(out)


def _add_heli_elements(
    spec: Spec,
    total_mass: float,
    cg_flu: np.ndarray,
    inertia_total_flu: np.ndarray,
    child_inertials: list,
    links_xml: list[str],
    joints_xml: list[str],
    plugins_xml: list[str],
    controls_xml: list[str],
    base_visuals: list[str],
    meshes: look.Meshes,
    params: dict,
) -> None:
    """Add H1 swashplate main rotor (cyclic gimbal + collective LiftDrag) and tail rotor for spec.heli."""
    h = spec.heli
    r_tip = 0.5 * h.rotor_diameter
    omega = h.head_rpm * 2.0 * math.pi / 60.0
    i_blade = h.blade_mass * r_tip**2 / 3.0
    n_heads = 2 if h.dual_separation else 1
    thrust_hover = total_mass * physics.G
    area_disk = math.pi * r_tip**2
    t_max = physics.rotor_thrust_max(h) * n_heads
    if h.hub_stiffness is not None:
        hub_k = n_heads * h.hub_stiffness
    elif h.head_type == "teetering":
        hub_k = 0.05 * thrust_hover * r_tip
    else:
        hub_k = n_heads * 0.05 * h.blades * i_blade * omega**2

    # Effective tilt pivot height h_eff so thrust-vector tilt produces exact (T * rotor_height + hub_k) * cyclic moment.
    h_eff = h.rotor_height + hub_k / max(thrust_hover, 1e-3)
    p_hub = cg_flu + np.array([0.0, 0.0, h_eff])
    vis_z_off = -(h_eff - h.rotor_height)
    base_visuals.append(
        meshes.visual("mast", look.tube(cg_flu, cg_flu + np.array([0.0, 0.0, h.rotor_height]), 0.012 * h.rotor_diameter), "metal")
    )

    # Keep gimbal/rotor link masses small so m * h_eff^2 << base_link inertia.
    min_ij = min(float(inertia_total_flu[0, 0]), float(inertia_total_flu[1, 1]))
    m_g = min(0.002, 0.015 * min_ij / max(h_eff**2, 0.01))
    i_g = np.diag([5.0e-4, 5.0e-4, 5.0e-4])
    m_main = min(0.005, 0.03 * min_ij / max(h_eff**2, 0.01))
    # the drag torque of the hover, which the tail rotor holds, and the head speed control: 3 % of droop at this torque
    q_hover = thrust_hover * math.sqrt(thrust_hover / (2.0 * physics.RHO * area_disk)) / (omega * physics.FIGURE_OF_MERIT)
    rotor_p = q_hover / (0.03 * omega)  # N m per rad/s
    # the lowest rotor inertia that this control holds at the 1 ms step. A rotor on a gimbal is a gyroscope, and the blades of a real one flap
    j_main = 2.0e-3 * rotor_p
    tau_flap = 16.0 * i_blade / (physics.RHO * h.blade_chord * 5.73 * r_tip**4 * omega)  # s, as physics._heli_mass_case
    i_main = np.diag([0.51 * j_main, 0.51 * j_main, j_main])

    # Cyclic roll gimbal (SERVO1 = Motor1, fn 33) -> cyclic pitch gimbal (SERVO2 = Motor2, fn 34).
    # In H1 mixing, SERVO1 > 1500 commands roll right (+X_flu) and SERVO2 > 1500 commands pitch up (-Y_flu).
    # The firmware gives PWM = 1500 + 450 x output and the full cyclic at the output H_CYC_MAX / 4500 (as sitl.py): the angle
    # per unit output is cyclic_max x 4500 / H_CYC_MAX, and (PWM - 1500) / 1000 = 0.45 x output
    gimbal = h.cyclic_max * 4500.0 / h.cyc_max / 0.45
    for lname, jname, parent, axis, ch, mult in (
        ("cyclic_roll_link", "cyclic_roll_joint", "base_link", "1 0 0", 0, gimbal),
        ("cyclic_pitch_link", "cyclic_pitch_joint", "cyclic_roll_link", "0 1 0", 1, -gimbal),
    ):
        child_inertials.append((m_g, p_hub, i_g))
        links_xml.append(f'<link name="{lname}">{_pose(p_hub)}{_inertial_xml(m_g, np.zeros(3), i_g)}</link>')
        lim = max(0.5, 1.5 * h.cyclic_max)
        joints_xml.append(
            f'<joint name="{jname}" type="revolute">'
            f"<parent>{parent}</parent><child>{lname}</child>"
            f"<axis><xyz>{axis}</xyz>"
            f"<limit><lower>{-lim:.6g}</lower><upper>{lim:.6g}</upper><effort>20</effort><velocity>20</velocity></limit>"
            f"<dynamics><damping>{12.0 * (h.servo_tau + tau_flap):.6g}</damping></dynamics>"  # the servo, then the disk follows the blade pitch
            "</axis></joint>"
        )
        plugins_xml.append(_apply_joint_force_xml(jname))
        controls_xml.append(_position_control_xml(ch, jname, mult, -0.5, p_gain=12.0, cmd_max=10.0))
        _servo(params, ch, 33 + ch)

    # Collective pitch dummy joint (SERVO3 = Motor3, fn 35).
    # Keep minimum collective at +1.5 deg so thrust-tilt cyclic retains authority during descent.
    col_min_rad = math.radians(1.5)
    col_max_rad = h.collective_max
    col_span = col_max_rad - col_min_rad
    child_inertials.append((_HINGE_MASS, cg_flu, _HINGE_INERTIA))
    links_xml.append(f'<link name="collective_link">{_pose(cg_flu)}{_inertial_xml(_HINGE_MASS, np.zeros(3), _HINGE_INERTIA)}</link>')
    joints_xml.append(
        '<joint name="collective_joint" type="revolute">'
        "<parent>base_link</parent><child>collective_link</child>"
        "<axis><xyz>0 1 0</xyz>"
        f"<limit><lower>{col_min_rad - 0.1:.6g}</lower><upper>{col_max_rad + 0.1:.6g}</upper><effort>5</effort><velocity>20</velocity></limit>"
        f"<dynamics><damping>{_SERVO_P * h.servo_tau:.6g}</damping></dynamics>"
        "</axis></joint>"
    )
    plugins_xml.append(_apply_joint_force_xml("collective_joint"))
    controls_xml.append(_position_control_xml(2, "collective_joint", col_span, col_min_rad / col_span))
    _servo(params, 2, 35)

    # Main rotor disc spinning at head_rpm driven by SERVO8 (HeliRSC, fn 31, setpoint 70%).
    child_inertials.append((m_main, p_hub, i_main))
    links_xml.append(
        '<link name="rotor_main">'
        f"{_pose(p_hub)}"
        f"{_inertial_xml(m_main, np.zeros(3), i_main)}"
        f'{look.heli_rotor(meshes, "rotor_main", h.rotor_diameter, h.blades, -1, h.blade_chord, vis_z_off)}'
        "</link>"
    )
    joints_xml.append(
        '<joint name="rotor_main_joint" type="revolute">'
        "<parent>cyclic_pitch_link</parent><child>rotor_main</child>"
        "<axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>"
        "</joint>"
    )
    r_cp = _BLADE_RADIUS_FRAC * r_tip
    blade_area = _BLADE_AREA_FACTOR * h.rotor_diameter**2
    rad_to_cl = t_max / (physics.RHO * (omega * r_cp) ** 2 * blade_area * col_max_rad)
    cda = q_hover / (physics.RHO * blade_area * omega**2 * r_cp**3 * _BLADE_A0)
    plugins_xml.append(_controlled_blade_lift_drag_xml("rotor_main", r_cp, blade_area, rad_to_cl, cda, -1, "collective_joint"))
    plugins_xml.append(_apply_joint_force_xml("rotor_main_joint"))
    rsc_setpoint = 0.70
    controls_xml.append(
        '<control channel="7">'
        "<jointName>rotor_main_joint</jointName>"
        "<useForce>1</useForce>"
        f"<multiplier>{-(omega + q_hover / rotor_p) / rsc_setpoint:.8g}</multiplier>"  # a proportional control: the target is higher by the droop
        "<offset>0</offset>"
        "<servo_min>1000</servo_min><servo_max>2000</servo_max>"
        "<type>VELOCITY</type>"
        f"<p_gain>{rotor_p:.6g}</p_gain><i_gain>0</i_gain><d_gain>0</d_gain>"
        "<i_max>0</i_max><i_min>0</i_min>"
        f"<cmd_max>{max(4.0, 3 * q_hover):.6g}</cmd_max><cmd_min>{-max(4.0, 3 * q_hover):.6g}</cmd_min>"
        "<rotorVelocitySlowdownSim>1</rotorVelocitySlowdownSim>"
        "</control>"
    )
    _servo(params, 7, 31, trim=1000)  # HeliRSC

    # Tail rotor at (-tail_arm, 0, h.rotor_height) with variable-pitch blades driven by SERVO4 (Motor4, fn 36).
    tail_arm = h.tail_arm or (1.2 * r_tip)
    tail_diam = 0.22 * h.rotor_diameter
    r_tail = 0.5 * tail_diam
    omega_tail = 4.5 * omega
    w_max = spec.mass_max * physics.G  # one tail rotor at every payload, sized at maximum mass as in physics.py and sitl.py
    v_induced = math.sqrt(w_max / (2.0 * physics.RHO * area_disk))
    q_main = w_max * v_induced / (omega * physics.FIGURE_OF_MERIT)
    t_tail_max = h.tail_thrust_max or (3.0 * q_main / tail_arm)
    p_tail = cg_flu + np.array([-tail_arm, 0.0, 0.5 * h.rotor_height])
    base_visuals.append(
        meshes.visual("tail_boom", look.tube(cg_flu, p_tail - np.array([0.0, 0.01 * h.rotor_diameter, 0.0]), 0.025), "carbon")
    )
    rot_tail = _rot_z_to(np.array([0.0, 1.0, 0.0]))
    rpy_tail = _rot_to_rpy(rot_tail)
    m_tail = min(0.002, 0.01 * float(inertia_total_flu[2, 2]) / max(tail_arm**2, 0.01))
    i_tail = np.diag([1.05e-5, 1.05e-5, 2.0e-5])
    child_inertials.append((m_tail, p_tail, rot_tail @ i_tail @ rot_tail.T))
    child_inertials.append((_HINGE_MASS, p_tail, _HINGE_INERTIA))
    links_xml.append(f'<link name="tail_pitch_link">{_pose(p_tail)}{_inertial_xml(_HINGE_MASS, np.zeros(3), _HINGE_INERTIA)}</link>')
    tail_max_rad = math.radians(20.0)
    joints_xml.append(
        '<joint name="tail_pitch_joint" type="revolute">'
        "<parent>base_link</parent><child>tail_pitch_link</child>"
        "<axis><xyz>0 1 0</xyz>"
        f"<limit><lower>{-tail_max_rad - 0.1:.6g}</lower><upper>{tail_max_rad + 0.1:.6g}</upper><effort>5</effort><velocity>20</velocity></limit>"
        f"<dynamics><damping>{_SERVO_P * h.servo_tau:.6g}</damping></dynamics>"
        "</axis></joint>"
    )
    plugins_xml.append(_apply_joint_force_xml("tail_pitch_joint"))
    controls_xml.append(_position_control_xml(3, "tail_pitch_joint", 2.0 * tail_max_rad, -0.5))
    _servo(params, 3, 36)

    links_xml.append(
        '<link name="rotor_tail">'
        f"{_pose(p_tail, rpy_tail)}"
        f"{_inertial_xml(m_tail, np.zeros(3), i_tail)}"
        f'{look.heli_rotor(meshes, "rotor_tail", tail_diam, 2, 1, 0.12 * tail_diam, 0.0)}'
        "</link>"
    )
    joints_xml.append(
        '<joint name="rotor_tail_joint" type="revolute">'
        "<parent>base_link</parent><child>rotor_tail</child>"
        "<axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>"
        "</joint>"
    )
    r_cp_t = _BLADE_RADIUS_FRAC * r_tail
    area_t = _BLADE_AREA_FACTOR * tail_diam**2
    rad_to_cl_t = t_tail_max / (physics.RHO * (omega_tail * r_cp_t) ** 2 * area_t * tail_max_rad)
    plugins_xml.append(_controlled_blade_lift_drag_xml("rotor_tail", r_cp_t, area_t, rad_to_cl_t, 0.02, 1, "tail_pitch_joint"))
    plugins_xml.append(_apply_joint_force_xml("rotor_tail_joint"))
    controls_xml.append(
        '<control channel="7">'
        "<jointName>rotor_tail_joint</jointName>"
        "<useForce>1</useForce>"
        f"<multiplier>{omega_tail / rsc_setpoint:.8g}</multiplier>"
        "<offset>0</offset>"
        "<servo_min>1000</servo_min><servo_max>2000</servo_max>"
        "<type>VELOCITY</type>"
        "<p_gain>0.005</p_gain><i_gain>0</i_gain><d_gain>0</d_gain>"
        "<i_max>0</i_max><i_min>0</i_min>"
        "<cmd_max>1.0</cmd_max><cmd_min>-1.0</cmd_min>"
        "<rotorVelocitySlowdownSim>1</rotorVelocitySlowdownSim>"
        "</control>"
    )

    # The disk stays behind a body that turns by tau_flap x the rate: this moment damps roll and pitch, and the rate loops need it. The climb and
    # the yaw change the inflow of the main and the tail rotor. The hydrodynamics system gives a force that is linear in the speed of a link
    tail_hover = q_hover / tail_arm
    damp_yaw = tail_hover / max(math.sqrt(max(tail_hover, 0.1) / (2.0 * physics.RHO * math.pi * (0.2 * r_tip) ** 2)), 1.0) * tail_arm**2
    damp_tilt = (thrust_hover * h.rotor_height + hub_k) * tau_flap
    plugins_xml.append(
        '<plugin filename="gz-sim-hydrodynamics-system" name="gz::sim::systems::Hydrodynamics">'
        "<link_name>base_link</link_name><disable_added_mass>true</disable_added_mass><disable_coriolis>true</disable_coriolis>"
        f"<zW>{-physics.rotor_damping(h, thrust_hover, 0.0)[0]:.6g}</zW><kP>{-damp_tilt:.6g}</kP><mQ>{-damp_tilt:.6g}</mQ><nR>{-damp_yaw:.6g}</nR>"
        "</plugin>"
    )

    params |= {
        "FRAME_CLASS": spec.frame_class if spec.frame_class is not None else 6,
        "FRAME_TYPE": spec.frame_type if spec.frame_type is not None else 0,
        "H_SW_TYPE": 1,  # H1 non-CCPM: direct roll/pitch/collective on SERVO1/2/3
        "H_CYC_MAX": round(h.cyc_max),  # the cyclic scale of the gimbal above
        "H_COL_MIN": 1000,
        "H_COL_MAX": 2000,
        "H_COL_ANG_MIN": 1.5,
        "H_COL_ANG_MAX": param_export._round(math.degrees(col_max_rad)),
        "H_RSC_MODE": 2,
        "H_RSC_SETPOINT": int(round(100 * rsc_setpoint)),
        "H_RSC_RAMP_TIME": 2,
        "H_RSC_RUNUP_TIME": 3,
        "H_TAIL_TYPE": 0,
    }


def _add_vane_elements(
    spec: Spec,
    cg_flu: np.ndarray,
    child_inertials: list,
    links_xml: list[str],
    joints_xml: list[str],
    plugins_xml: list[str],
    controls_xml: list[str],
    params: dict,
) -> None:
    """Add 4 POSITION-controlled vane flaps with control_joint LiftDrag for SingleCopter (8) and CoaxCopter (9)."""
    vn, d_prop = spec.vanes, spec.prop_diameter
    area = vn.area if vn else 0.35 * d_prop**2
    arm_v = vn.arm if vn else 0.6 * d_prop
    max_rad = vn.max_deflection if vn else math.radians(30.0)
    aspect = vn.aspect if vn else 1.5
    cla = 2.0 * math.pi * aspect / (2.0 + math.sqrt(4.0 + aspect**2))
    # 4 vanes below the rotor on MOT_1..MOT_4 (channels 0..3): front, right, back, left
    vane_specs = (
        ("vane_0", (0.5 * arm_v, 0.0, -arm_v), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0)),
        ("vane_1", (0.0, -0.5 * arm_v, -arm_v), (0.0, 0.0, -1.0), (1.0, 0.0, 0.0)),
        ("vane_2", (-0.5 * arm_v, 0.0, -arm_v), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0)),
        ("vane_3", (0.0, 0.5 * arm_v, -arm_v), (0.0, 0.0, -1.0), (1.0, 0.0, 0.0)),
    )
    for ch, (vname, offset, fwd, up) in enumerate(vane_specs):
        p_v = cg_flu + np.array(offset)
        jname, lname = f"{vname}_joint", f"{vname}_link"
        child_inertials.append((_HINGE_MASS, p_v, _HINGE_INERTIA))
        links_xml.append(f'<link name="{lname}">{_pose(p_v)}{_inertial_xml(_HINGE_MASS, np.zeros(3), _HINGE_INERTIA)}</link>')
        joints_xml.append(
            f'<joint name="{jname}" type="revolute">'
            f"<parent>base_link</parent><child>{lname}</child>"
            "<axis><xyz>0 1 0</xyz>"
            f"<limit><lower>{-max_rad:.6g}</lower><upper>{max_rad:.6g}</upper><effort>5</effort><velocity>20</velocity></limit>"
            f"<dynamics><damping>{_SERVO_P * (vn.tau_servo if vn else 0.04):.6g}</damping></dynamics>"
            "</axis></joint>"
        )
        plugins_xml.append(_apply_joint_force_xml(jname))
        plugins_xml.append(
            '<plugin filename="gz-sim-lift-drag-system" name="gz::sim::systems::LiftDrag">'
            "<a0>0.0</a0>"
            f"<alpha_stall>{float(aero.STALL):.8g}</alpha_stall>"
            f"<cla>{cla:.8g}</cla><cda>0.05</cda><cma>0.0</cma>"
            f"<cla_stall>{-0.5 * cla:.8g}</cla_stall><cda_stall>1.0</cda_stall><cma_stall>0.0</cma_stall>"
            f"<area>{area:.8g}</area><air_density>{physics.RHO:.6g}</air_density>"
            f"<cp>{_fmt_vec(p_v)}</cp>"
            f"<forward>{_fmt_vec(fwd)}</forward><upward>{_fmt_vec(up)}</upward>"
            "<link_name>base_link</link_name>"
            f"<control_joint_name>{jname}</control_joint_name>"
            f"<control_joint_rad_to_cl>{cla:.8g}</control_joint_rad_to_cl>"
            "</plugin>"
        )
        controls_xml.append(_position_control_xml(ch, jname, 2.0 * max_rad, -0.5))
        _servo(params, ch, 33 + ch)


def _build_model_and_params(vehicle: physics.Vehicle, payload: float, meshes: look.Meshes, shape=None) -> tuple[str, dict, float]:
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
    base_visuals: list[str] = []
    # the airframe as it is drawn: the quarter-chord line from the right to the left, the direction of the chord and the chord of each wing
    planks = [(np.array([_flu(p) for p in aero.span_points(w, np.linspace(0.5, -0.5, 21))]), np.array([math.cos(w.incidence), 0.0, math.sin(w.incidence)]), w.area / w.span)
              for w in spec.wings]
    if payload > 0:
        if shape is None:
            base_visuals += look.mount(meshes, spec.body_size, spec.payload_size, _flu(spec.payload_position))
        base_visuals.append(meshes.visual("payload", look.block(spec.payload_size) + _flu(spec.payload_position), "cargo"))

    # Setup parameters (no rate/angle gains).
    params: dict[str, int | float] = {
        "BATT_MONITOR": 4,
        "SIM_BATT_VOLTAGE": round(spec.cells * spec.cell_v_max, 2),
    }

    # --- Helicopters ---
    if kind == "heli":
        _add_heli_elements(
            spec, total_mass, cg_flu, inertia_total_flu,
            child_inertials, links_xml, joints_xml, plugins_xml, controls_xml, base_visuals, meshes, params,
        )

    # --- Rotors ---
    is_single_coax = kind == "multirotor" and spec.frame_class in (8, 9)
    is_bicopter = kind == "multirotor" and spec.frame_class == 10
    ts_bicopter = kind == "tailsitter" and spec.frame_class == 10  # ArduPlane tailsitter motor class: functions 73..76 of export.servo_functions
    ts_channels = {int(f): int(k[5:-9]) - 1 for k, f in param_export.servo_functions(spec).items() if f in (73, 74, 75, 76)} if ts_bicopter else {}
    yaw_servo = next((int(k[5:-9]) - 1 for k, f in param_export.servo_functions(spec).items() if f == 39), None) if spec.rotors else None
    is_tri_tail_servo = spec.frame_class == 7 and yaw_servo is not None  # also a tricopter QuadPlane or tiltrotor without vectored yaw
    if is_single_coax:
        _add_vane_elements(spec, cg_flu, child_inertials, links_xml, joints_xml, plugins_xml, controls_xml, params)

    rotor_channel_offset = 0 if kind == "multirotor" else 4
    channels = motor_channels(spec.frame_class, len(spec.rotors)) if spec.rotors else []
    tilt_mask = spec.vtol.tilt_mask if (spec.vtol and spec.vtol.kind == "tiltrotor") else 0
    tilt_channels: dict[str, tuple[int, int]] = {}  # key -> (0-based channel, SERVOx_FUNCTION)
    if kind == "tiltrotor":
        next_ch = rotor_channel_offset + (max(channels) + 1 if channels else 0)
        if spec.vtol.tilt_type in (2, 3):  # the channels of export.servo_functions: 75/76 front, 45 rear, 46/47 rear left and right
            for key, val in param_export.servo_functions(spec).items():
                if key.startswith("SERVO") and key.endswith("_FUNCTION") and int(val) in (45, 46, 47, 73, 74, 75, 76):
                    tilt_channels[str(int(val))] = (int(key[5:-9]) - 1, int(val))
            tilted_rotors = [spec.rotors[i] for i, ch in enumerate(channels) if tilt_mask & (1 << ch)]
        else:
            if next_ch > 15:
                raise ValueError("VTOL needs more than 16 ArduPilot servo channels")
            tilt_channels["all"] = (next_ch, 41)  # MotorTilt

    nac_mass = min(_NACELLE_MASS, 0.02 * total_mass)
    tri_yaw_idx = (spec.yaw_servo.motor_index if spec.yaw_servo else 2) if is_tri_tail_servo else -1

    for i, rotor in enumerate(spec.rotors):
        prop_i = vehicle.prop if vehicle.props is None else vehicle.props[i]
        diam_i = rotor.prop_diameter or spec.prop_diameter
        p_flu = _flu(rotor.position)
        axis_flu = _flu(rotor.axis)
        rot_r = _rot_z_to(axis_flu)
        rpy_r = _rot_to_rpy(rot_r)

        # Rotor link inertia (izz = rotor_inertia about spin axis; 0.51 factor guarantees strict triangle inequality after float formatting).
        m_r = min(rotor.prop_mass or spec.prop_mass, 0.05 * total_mass)
        j_r = prop_i.rotor_inertia
        i_local = np.diag([0.51 * j_r, 0.51 * j_r, j_r])
        child_inertials.append((m_r, p_flu, rot_r @ i_local @ rot_r.T))

        # Optional articulated nacelle link (tiltrotor, tricopter tail yaw servo, or bicopter tilt servo).
        ch = channels[i]
        parent_link = "base_link"
        if tilt_mask & (1 << ch):
            tilt_link = f"tilt_{i}_link"
            tilt_joint = f"tilt_{i}_joint"
            child_inertials.append((nac_mass, p_flu, _NACELLE_INERTIA))
            nacelle = shape.nacelles[i] if shape is not None else []
            links_xml.append(
                f'<link name="{tilt_link}">'
                f"{_pose(p_flu)}"
                f"{_inertial_xml(nac_mass, np.zeros(3), _NACELLE_INERTIA)}"
                + "".join(meshes.visual(f"nacelle_{i}_{n}", points - p_flu, colour) for n, (colour, points) in enumerate(nacelle))
                + "</link>"
            )
            joints_xml.append(
                f'<joint name="{tilt_joint}" type="revolute">'
                "<parent>base_link</parent>"
                f"<child>{tilt_link}</child>"
                "<axis><xyz>0 1 0</xyz>"
                "<limit><lower>-0.7</lower><upper>1.7</upper><effort>20</effort><velocity>20</velocity></limit>"
                f"<dynamics><damping>{_SERVO_P * (spec.tilt.tau_servo if spec.vtol.tilt_type == 3 else spec.vtol.tilt_tau):.6g}</damping></dynamics>"
                "</axis></joint>"
            )
            plugins_xml.append(_apply_joint_force_xml(tilt_joint))
            tilt_trim = 1500
            if spec.vtol.tilt_type == 3:  # bicopter (export.bicopter_tilt_servo): forward 90 deg at 1000 us, back yaw_ang at 2000 us
                t_ch, t_fn = tilt_channels["75" if rotor.position[1] < 0 else "76"]
                yaw_ang, tilt_trim = param_export.bicopter_tilt_servo(spec)
                total_ang = 90.0 + yaw_ang
                tilt_mult, tilt_off = -math.radians(total_ang), -90.0 / total_ang
            elif spec.vtol.tilt_type == 2:
                t_ch, t_fn = tilt_channels[str(param_export.tilt_function(rotor, tilted_rotors))]
                yaw_ang = spec.vtol.tilt_yaw_angle_deg if spec.vtol.tilt_yaw_angle_deg is not None else 30.0
                total_ang = 90.0 + yaw_ang
                tilt_mult, tilt_off = math.radians(total_ang), -yaw_ang / total_ang
            else:
                t_ch, t_fn = tilt_channels["all"]
                tilt_mult, tilt_off = math.pi / 2.0, 0.0
            controls_xml.append(
                _position_control_xml(t_ch, tilt_joint, tilt_mult, tilt_off, p_gain=_SERVO_P, d_gain=0.0, cmd_max=10.0)
            )
            _servo(params, t_ch, t_fn, trim=tilt_trim)
            parent_link = tilt_link
        elif i == tri_yaw_idx:
            # Tricopter tail yaw servo (function 39 of export.servo_functions: SERVO7 on a multirotor; range MOT_YAW_SV_ANGLE,
            # Q_M_YAW_SV_ANGLE on ArduPlane).
            ys = spec.yaw_servo
            max_rad = ys.max_deflection if ys else math.radians(30.0)
            sign = 1.0 if spec.frame_type == 6 else -1.0  # PLUSREV has yaw motor in front (+X)
            yaw_link = f"tail_yaw_{i}_link"
            yaw_joint = f"tail_yaw_{i}_joint"
            # the servo turns about the roll axis, so its reaction torque goes into roll (see _NACELLE_INERTIA)
            tau_s = ys.tau_servo if ys else 0.04
            kp, yaw_inertia = _SERVO_P, _NACELLE_INERTIA
            child_inertials.append((nac_mass, p_flu, yaw_inertia))
            links_xml.append(
                f'<link name="{yaw_link}">'
                f"{_pose(p_flu)}"
                f"{_inertial_xml(nac_mass, np.zeros(3), yaw_inertia)}"
                "</link>"
            )
            joints_xml.append(
                f'<joint name="{yaw_joint}" type="revolute">'
                "<parent>base_link</parent>"
                f"<child>{yaw_link}</child>"
                "<axis><xyz>1 0 0</xyz>"
                f"<limit><lower>{-max_rad - 0.1:.6g}</lower><upper>{max_rad + 0.1:.6g}</upper><effort>20</effort><velocity>20</velocity></limit>"
                f"<dynamics><damping>{kp * tau_s:.6g}</damping></dynamics>"
                "</axis></joint>"
            )
            plugins_xml.append(_apply_joint_force_xml(yaw_joint))
            controls_xml.append(
                _position_control_xml(yaw_servo, yaw_joint, sign * 2.0 * max_rad, -0.5, p_gain=kp, d_gain=0.0, cmd_max=10.0)
            )
            _servo(params, yaw_servo, 39)
            params["MOT_YAW_SV_ANGLE" if kind == "multirotor" else "Q_M_YAW_SV_ANGLE"] = param_export._round(math.degrees(max_rad))
            parent_link = yaw_link
        elif is_bicopter or (ts_bicopter and 75 in ts_channels):
            # Bicopter: right motor on CH_1 (fn 74) / tilt CH_3 (fn 76), left motor on CH_2 (fn 73) / tilt CH_4 (fn 75).
            # A tailsitter bicopter has the same functions on the channels of export.servo_functions.
            max_rad = spec.tilt.max_deflection if spec.tilt else math.radians(35.0)
            is_left = p_flu[1] >= 0.0
            t_fn = 75 if is_left else 76
            t_ch = ts_channels[t_fn] if ts_bicopter else (3 if is_left else 2)
            tilt_link = f"tilt_{i}_link"
            tilt_joint = f"tilt_{i}_joint"
            child_inertials.append((nac_mass, p_flu, _NACELLE_INERTIA))
            links_xml.append(
                f'<link name="{tilt_link}">'
                f"{_pose(p_flu)}"
                f"{_inertial_xml(nac_mass, np.zeros(3), _NACELLE_INERTIA)}"
                "</link>"
            )
            joints_xml.append(
                f'<joint name="{tilt_joint}" type="revolute">'
                "<parent>base_link</parent>"
                f"<child>{tilt_link}</child>"
                "<axis><xyz>0 1 0</xyz>"
                f"<limit><lower>{-max_rad - 0.1:.6g}</lower><upper>{max_rad + 0.1:.6g}</upper><effort>20</effort><velocity>20</velocity></limit>"
                f"<dynamics><damping>{_SERVO_P * (spec.tilt.tau_servo if spec.tilt else 0.04):.6g}</damping></dynamics>"
                "</axis></joint>"
            )
            plugins_xml.append(_apply_joint_force_xml(tilt_joint))
            controls_xml.append(
                _position_control_xml(t_ch, tilt_joint, -2.0 * max_rad, -0.5, p_gain=_SERVO_P, d_gain=0.0, cmd_max=10.0)
            )
            _servo(params, t_ch, t_fn)
            parent_link = tilt_link

        rotor_link = f"rotor_{i}"
        rotor_joint = f"rotor_{i}_joint"
        if shape is not None:
            rotor_visual = meshes.visual(rotor_link, (shape.rotors[i].points - shape.rotors[i].position) @ rot_r, "carbon")
        else:
            stator = rotor.stator_diameter or spec.stator_diameter
            # the lower motor of a coaxial pair is over its propeller
            above = any(np.linalg.norm((q := _flu(r.position))[:2] - p_flu[:2]) < 0.25 * diam_i and q[2] > p_flu[2] for r in spec.rotors)
            rotor_visual, foot_z = look.rotor(meshes, rotor_link, diam_i, rotor.prop_pitch or spec.prop_pitch, rotor.prop_blades or spec.prop_blades, rotor.spin, stator, above)
            foot = p_flu + axis_flu * foot_z
            base_visuals.append(meshes.visual(f"arm_{i}", look.arm(foot, planks, spec.body_size, 0.05 * diam_i), "carbon"))
        links_xml.append(
            f'<link name="{rotor_link}">'
            f"{_pose(p_flu, rpy_r)}"
            f"{_inertial_xml(m_r, np.zeros(3), i_local)}"
            f"{rotor_visual}"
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
        if is_single_coax:
            servo_ch = 4 + i  # AP_MotorsSingle/Coax lift motors are MOT_5 (ch 4) and MOT_6 (ch 5)
            servo_fn = _motor_servo_function(servo_ch)
        elif is_bicopter:
            is_left = p_flu[1] >= 0.0
            servo_ch, servo_fn = (1, 73) if is_left else (0, 74)
        elif ts_bicopter and 73 in ts_channels:
            servo_fn = 73 if p_flu[1] >= 0.0 else 74
            servo_ch = ts_channels[servo_fn]
        elif kind == "tiltrotor" and spec.vtol.tilt_type == 3:  # ThrottleLeft 73, ThrottleRight 74
            servo_ch, servo_fn = tilt_channels["73" if rotor.position[1] < 0 else "74"]
        else:
            servo_ch = rotor_channel_offset + ch
            servo_fn = _motor_servo_function(ch)
        controls_xml.append(_rotor_control_xml(servo_ch, rotor_joint, prop_i, rotor.spin))
        _servo(params, servo_ch, servo_fn, trim=None)

    # --- Forward cruise propeller (planes and quadplanes) ---
    if kind in ("plane", "quadplane"):
        prop_c = aero.forward_prop(vehicle)  # the forward motor of the SITL plant
        diam_c = spec.prop_diameter
        p_cruise = np.array([0.5 * spec.body_size[0] + 0.03, 0.0, 0.0])
        rot_c = _rot_z_to(np.array([1.0, 0.0, 0.0]))
        rpy_c = _rot_to_rpy(rot_c)
        m_c = min(spec.prop_mass, 0.02 * total_mass)
        j_c = prop_c.rotor_inertia
        i_c_local = np.diag([0.51 * j_c, 0.51 * j_c, j_c])
        child_inertials.append((m_c, p_cruise, rot_c @ i_c_local @ rot_c.T))
        # the look: the motor is at the leading edge of a wing that comes ahead of the nose
        edge = max([0.5 * spec.body_size[0]] + [w.position[0] + 0.25 * w.area / w.span for w in spec.wings if abs(w.position[1]) < 1e-3]) - 0.01
        cruise_visual = ""  # the STEP file has it as a part of the body
        if shape is None:
            cruise_visual, foot_x = look.rotor(meshes, "prop_cruise", diam_c, spec.prop_pitch, spec.prop_blades, 1, spec.stator_diameter, foot=edge - p_cruise[0])
            base_visuals.append(meshes.visual("nose_mount", look.tube((0.3 * spec.body_size[0], 0, 0), (p_cruise[0] + foot_x, 0, 0), 0.7 * spec.stator_diameter), "carbon"))
        links_xml.append(
            '<link name="prop_cruise">'
            f"{_pose(p_cruise, rpy_c)}"
            f"{_inertial_xml(m_c, np.zeros(3), i_c_local)}"
            f"{cruise_visual}"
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
        _servo(params, 2, 70, trim=1000)  # Throttle

    # --- Wings & control surfaces ---
    surf_plan = _surface_plan(spec) if spec.wings else []
    surf_by_wing: dict[int, list[dict]] = {}
    for entry in surf_plan:
        surf_by_wing.setdefault(entry["wing"], []).append(entry)

    for wi, wing in enumerate(spec.wings):
        chord = wing.area / wing.span
        aspect = wing.span**2 / wing.area
        cp_base = _flu(wing.position)
        forward = np.array([math.cos(wing.incidence), 0.0, math.sin(wing.incidence)])
        for part, start, end, colour in (("wing", -0.5, 0.5, "white"), ("tip_right", 0.44, 0.501, "orange"), ("tip_left", -0.501, -0.44, "orange")) if shape is None else ():
            line = np.array([_flu(p) for p in aero.span_points(wing, np.linspace(end, start, 21))])
            base_visuals.append(meshes.visual(f"{part}_{wi}", look.wing(line, forward, chord * (1.0 if part == "wing" else 1.01), wing.airfoil), colour))
        wing_surfs = surf_by_wing.get(wi, [])
        # a centered wing with dihedral is two half-wings that lean in, as in aero._wing_geom; a fin or an offset panel is one plate
        mirrored = abs(float(wing.position[1])) < 1e-3 and 0.0 < abs(wing.dihedral) < math.radians(85.0)

        # a fin or an offset panel is one panel from root to tip (aero.panel_coord): a piece (u0, u1) is one plate at its own centre.
        # A rudder counts along the signed span from the bottom of the fin (aero.surface_weights).
        panel = not aero._centered(float(wing.position[1]), float(wing.dihedral))
        tip = 1.0 if any(s["name"].startswith("rudder_") for s in wing_surfs) else aero._tip_sign(float(wing.position[1]), float(wing.dihedral))

        def piece_cp(u0, u1, side):
            """Centre of the span from u0 to u1 (fractions of the half span from the centre line) on one side (+1: left)."""
            if panel:
                return _flu(aero.span_points(wing, [tip * (0.5 * (u0 + u1) - 0.5)])[0])
            return _flu(aero.span_points(wing, [-side * 0.25 * (u0 + u1)])[0])

        split = mirrored or bool(wing.sweep)  # else the two halves of a piece have their centre at the root

        def lift(area, pieces, joint=None, rad_to_cl=0.0):
            """Lift plugins of the pieces (u0, u1) of each half span, on both halves. A flat unswept wing is one plate."""
            length = sum(u1 - u0 for u0, u1 in pieces)
            if panel:
                return [_wing_lift_drag_xml(wing, area * (u1 - u0) / length, aspect, wing.dihedral, piece_cp(u0, u1, 0.0), joint, rad_to_cl)
                        for u0, u1 in pieces]
            if not split:
                return [_wing_lift_drag_xml(wing, area, aspect, wing.dihedral, cp_base, joint, rad_to_cl)]
            return [_wing_lift_drag_xml(wing, 0.5 * area * (u1 - u0) / length, aspect, -side * wing.dihedral if mirrored else wing.dihedral,
                                        piece_cp(u0, u1, side), joint, rad_to_cl)
                    for u0, u1 in pieces for side in (1.0, -1.0)]

        def hinge(s, cp):
            """Link, joint, servo and control of a moving surface; returns the joint name."""
            jname, lname = f"{s['name']}_joint", f"{s['name']}_link"
            child_inertials.append((_HINGE_MASS, cp, _HINGE_INERTIA))
            links_xml.append(f'<link name="{lname}">{_pose(cp)}{_inertial_xml(_HINGE_MASS, np.zeros(3), _HINGE_INERTIA)}</link>')
            joints_xml.append(
                f'<joint name="{jname}" type="revolute">'
                "<parent>base_link</parent>"
                f"<child>{lname}</child>"
                "<axis><xyz>0 1 0</xyz>"
                f"<limit><lower>{-s['max_deflection']:.6g}</lower><upper>{s['max_deflection']:.6g}</upper>"
                "<effort>5</effort><velocity>20</velocity></limit>"
                f"<dynamics><damping>{_SERVO_P * s['tau']:.6g}</damping></dynamics>"
                "</axis></joint>"
            )
            plugins_xml.append(_apply_joint_force_xml(jname))
            controls_xml.append(_position_control_xml(s["channel"], jname, s["multiplier"], s["offset"]))
            _servo(params, s["channel"], s["function"])
            return jname

        # the fixed part: the span that no surface hinges, on each half
        edges, fixed = sorted(tuple(s["span_fraction"]) for s in wing_surfs), []
        at = 0.0
        for u0, u1 in edges:
            if u0 > at:
                fixed.append((at, u0))
            at = max(at, u1)
        if at < 1.0:
            fixed.append((at, 1.0))
        fixed_frac = sum(u1 - u0 for u0, u1 in fixed)
        if fixed_frac > 0.01:
            plugins_xml += lift(wing.area * fixed_frac, fixed)
        for s in wing_surfs:
            u0, u1 = s["span_fraction"]
            if s["side"] == 0.0:  # one piece (an elevator, a rudder, a single V-tail half): its area is the span that it hinges
                plugins_xml += lift(wing.area * (u1 - u0), [(u0, u1)], hinge(s, piece_cp(u0, u1, 0.0) if panel else cp_base), s["rad_to_cl"])
            else:  # one of a pair (aileron, elevon): its own half only. side +1: left (FLU +y)
                side, cp = s["side"], piece_cp(u0, u1, s["side"])
                plugins_xml.append(_wing_lift_drag_xml(wing, 0.5 * wing.area * (u1 - u0), aspect,
                                                       -side * wing.dihedral if mirrored else wing.dihedral, cp,
                                                       control_joint=hinge(s, cp), rad_to_cl=s["rad_to_cl"]))

    if spec.wings:
        plugins_xml.append(_fixed_drag_xml(spec, cg_flu))

    # Add small wingtip vertical fin stabilizer for tailless flying wings without a vertical fin in spec.wings.
    if kind == "plane" and spec.wings and all(abs(w.dihedral) < 0.7 for w in spec.wings):
        w0 = spec.wings[0]
        fin_area = 0.08 * w0.area
        fin_cp = cg_flu + np.array([-0.30 * w0.span, 0.0, 0.03])
        plugins_xml.append(_wing_lift_drag_xml(None, fin_area, 1.5, 0.5 * math.pi, fin_cp))

    # --- Base link exact mass/inertia subtraction ---
    m_children = sum(m for m, _, _ in child_inertials)
    m_base = total_mass - m_children
    cg_base = (total_mass * cg_flu - sum((m * p for m, p, _ in child_inertials), np.zeros(3))) / m_base
    i_base = (
        inertia_total_flu
        - physics._shift(m_base, cg_base - cg_flu)
        - sum((i_c + physics._shift(m, p - cg_flu) for m, p, i_c in child_inertials), np.zeros((3, 3)))
    )
    if m_base <= 0 or np.linalg.eigvalsh(0.5 * (i_base + i_base.T)).min() <= 1e-3 * np.trace(inertia_total_flu) / 3:
        raise ValueError("the inertia of the specification is smaller than the inertia of the rotor and nacelle links: "
                         "check mass.inertia_kgm2 and the motor and propeller masses")

    # Collision geometry & spawn height so lowest point rests cleanly on z = 0.
    lowest_z = min(
        -0.5 * float(spec.body_size[2]),
        float(_flu(spec.battery_position)[2]) - 0.5 * float(spec.battery_size[2]),
    )
    if payload > 0:
        lowest_z = min(lowest_z, float(_flu(spec.payload_position)[2]) - 0.5 * float(spec.payload_size[2]))
    if kind == "tailsitter":
        for line, forward, chord in planks:  # the vehicle stands on the trailing edges
            lowest_z = min(lowest_z, float(line[:, 2].min()) - 0.75 * chord * float(forward[2]))
    if kind in ("plane", "quadplane"):
        # Ensure nose prop clears the ground on runway takeoff.
        lowest_z = min(lowest_z, -0.6 * spec.prop_diameter)
    else:
        lowest_z = min(lowest_z, -0.05 - 0.5 * float(spec.body_size[2]))

    if shape is not None:  # the meshes of the STEP file; its landing gear touches the ground
        base_visuals += [meshes.visual(f"body_{n}", points, colour) for n, (colour, points) in enumerate(shape.colours)]
        lowest_z = shape.lowest
    else:
        if spec.wings or spec.heli:  # the battery is in the smooth body
            # a boom to a tail that is behind the body; the wings of a tailsitter are upright in hover and get struts
            tail = min((float(w.position[0]) for w in spec.wings if w.incidence < math.radians(40)), default=0.0)
            tail = tail if tail < -0.55 * spec.body_size[0] else None
            base_visuals += look.fuselage(meshes, spec.body_size, spec.battery_size, _flu(spec.battery_position), tail,
                                           bool(spec.wings) and spec.incidence > math.radians(60))
            base_visuals += look.struts(meshes, planks, spec.body_size, tail)
        else:
            base_visuals += look.battery(meshes, spec.battery_size, _flu(spec.battery_position))
            base_visuals += look.mount(meshes, spec.body_size, spec.battery_size, _flu(spec.battery_position), "battery_mount")
            base_visuals += look.copter_body(meshes, spec, _flu(spec.battery_position))
        if kind in ("multirotor", "heli", "quadplane", "tiltrotor"):
            base_visuals += look.landing_gear(meshes, spec.body_size, lowest_z)

    if kind == "plane":
        # 3-point landing gear with nose-up static pitch so planes and flying wings track straight and lift off cleanly.
        # Flying wings (elevons, no tail) use taildragger geometry (+8 deg static pitch, main gear ahead of CG) so
        # aft wing lift cannot pin the nose down on the runway.
        r_wheel = 0.025
        y_main = max(0.20, 0.25 * spec.wings[0].span)
        wheel_geom = f"<geometry><sphere><radius>{r_wheel}</radius></sphere></geometry>"
        is_flying_wing = any(s.kind == "elevon" for s in spec.surfaces) and len(spec.wings) == 1
        if is_flying_wing:
            x_main = float(cg_flu[0]) + 0.05
            x_tail = float(cg_flu[0]) - 0.22
            tail_rise = (x_main - x_tail) * math.tan(math.radians(8.0))
            z_main = lowest_z + r_wheel
            z_tail = z_main + tail_rise
            main_surf = "<surface><friction><ode><mu>0.01</mu><mu2>0.01</mu2></ode></friction></surface>"
            tail_surf = "<surface><friction><ode><mu>0.04</mu><mu2>0.04</mu2></ode></friction></surface>"
            gear_pts = (
                ("gear_main_l", (x_main, y_main, z_main), main_surf),
                ("gear_main_r", (x_main, -y_main, z_main), main_surf),
                ("gear_tail", (x_tail, 0.0, z_tail), tail_surf),
            )
            spawn_z = -(z_main - r_wheel) + 0.01
        else:
            x_main = float(cg_flu[0]) - 0.03
            x_nose = float(cg_flu[0]) + max(0.16, 0.30 * float(spec.body_size[0]))
            nose_drop = (x_nose - x_main) * math.tan(math.radians(5.0))
            z_main = lowest_z + r_wheel
            z_nose = z_main - nose_drop
            main_surf = "<surface><friction><ode><mu>0.04</mu><mu2>0.04</mu2></ode></friction></surface>"
            nose_surf = "<surface><friction><ode><mu>0.005</mu><mu2>0.005</mu2></ode></friction></surface>"
            gear_pts = (
                ("gear_main_l", (x_main, y_main, z_main), main_surf),
                ("gear_main_r", (x_main, -y_main, z_main), main_surf),
                ("gear_nose", (x_nose, 0.0, z_nose), nose_surf),
            )
            spawn_z = -(z_nose - r_wheel) + 0.01
        collision_xml = "".join(
            f'<collision name="{cname}">{_pose(cpos)}{wheel_geom}{csurf}</collision>'
            for cname, cpos, csurf in gear_pts
        )
        base_visuals += look.wheels(meshes, [cpos for _, cpos, _ in gear_pts], r_wheel, spec.body_size)
    else:
        coll_h = max(0.05, -lowest_z + 0.5 * float(spec.body_size[2]))
        coll_z = lowest_z + 0.5 * coll_h
        coll_xy = (
            max(float(spec.body_size[0]), 0.3),
            max(float(spec.body_size[1]), 0.3),
        )
        mu = 0.05 if kind == "quadplane" else 1.0
        collision_xml = (
            '<collision name="base_collision">'
            f"{_pose((0.0, 0.0, coll_z))}"
            f"<geometry>{_box_geom((coll_xy[0], coll_xy[1], coll_h))}</geometry>"
            f"<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>"
            "</collision>"
        )
        spawn_z = -lowest_z + 0.01

    # Tailsitters use ArduPlane's fixed-wing body frame (+X along wing chord, pitched up by wing incidence in hover).
    imu_pitch_deg = -math.degrees(spec.incidence) if kind == "tailsitter" else 0.0
    imu_pose = f"0 0 0 180 {imu_pitch_deg:.6g} 0"
    imu_sensor_xml = (
        '<sensor name="imu_sensor" type="imu">'
        f'<pose degrees="true">{imu_pose}</pose>'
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
        f'<modelXYZToAirplaneXForwardZDown degrees="true">{imu_pose}</modelXYZToAirplaneXForwardZDown>'
        '<gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>'
        "<imuName>base_link::imu_sensor</imuName>"
        f'{"".join(controls_xml)}'
        "</plugin>"
    )

    # JointStatePublisher ensures Gazebo creates JointPosition components for all POSITION-controlled joints.
    joint_state_plugin = (
        '<plugin filename="gz-sim-joint-state-publisher-system" '
        'name="gz::sim::systems::JointStatePublisher"/>'
    )
    model_sdf = (
        '<?xml version="1.0"?>\n'
        '<sdf version="1.9">\n'
        f'  <model name="{spec.name}">\n'
        f"    {base_link_xml}\n"
        + "".join(f"    {x}\n" for x in links_xml)
        + "".join(f"    {x}\n" for x in joints_xml)
        + f"    {joint_state_plugin}\n"
        + "".join(f"    {x}\n" for x in plugins_xml)
        + f"    {ardupilot_plugin_xml}\n"
        "  </model>\n"
        "</sdf>\n"
    )

    # --- Firmware setup parameters ---
    if kind == "heli":
        pass  # helicopter params populated by _add_heli_elements
    elif kind == "multirotor":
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
        # ArduPlane / QuadPlane / Tiltrotor / Tailsitter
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
        if kind in ("quadplane", "tiltrotor", "tailsitter"):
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
                elif vt.tilt_type == 3:
                    params["Q_TILT_YAW_ANGLE"] = param_export.bicopter_tilt_servo(spec)[0]
            elif kind == "tailsitter":
                view_deg = float(math.degrees(spec.incidence))
                params |= {
                    "Q_TAILSIT_ENABLE": 1 if spec.surfaces else 2,
                    "Q_TAILSIT_MOTMX": 0 if spec.frame_class == 10 else sum(1 << ch for ch in channels),
                    "Q_TRIM_PITCH": param_export._round(view_deg - 90.0),
                    "Q_TAILSIT_ANGLE": round(min(45.0, view_deg)),
                    "Q_TAILSIT_ANG_VT": round(min(45.0, 0.7 * view_deg)),
                    "Q_OPTIONS": 1 << 14,
                }
                if spec.frame_class == 10 and spec.tilt is not None:
                    params["Q_TAILSIT_VHGAIN"] = 1.0  # as fixedwing.setup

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
        "      <elevation>0</elevation>\n"  # the lift and the thrust are those of sea level: SITL starts at the same altitude (--home)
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
    if kind == "heli":
        binary = "arducopter-heli"
        base_defaults = "~/ardumorph-sitl/ardupilot/Tools/autotest/default_params/copter-heli.parm"
        defaults_arg = f"{base_defaults},{name}.param"
    elif kind == "multirotor":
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
    elif kind == "heli":
        extra = (
            "\nNote: helicopter swashplate uses H1 non-CCPM mixing (H_SW_TYPE = 1) with an effective-height\n"
            "cyclic gimbal and variable-pitch LiftDrag main and tail rotors as a physics approximation.\n"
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
        f"   ~/ardumorph-sitl/ardupilot/build/sitl/bin/{binary} --model JSON --speedup 1 -I0 --home -35.363262,149.165237,0,0 \\\n"
        f"     --defaults {defaults_arg}\n\n"
        "3. Test with an ArduMorph tune on top:\n"
        f"   ~/ardumorph-sitl/ardupilot/build/sitl/bin/{binary} --model JSON --speedup 1 -I0 --home -35.363262,149.165237,0,0 \\\n"
        f"     --defaults {defaults_arg},/path/to/{name}_ardumorph/ardumorph.param\n"
        f"{extra}\n"
        "Supported vehicle kinds: matrix multirotors, tricopters, bicopters, single-rotor helicopters,\n"
        "fixed-wing planes, QuadPlanes, tiltrotors, and tailsitters.\n"
    )


def _match_shape(spec: Spec, shape) -> SimpleNamespace:
    """The propeller of the STEP file for each motor of the specification, and the body by colour."""
    from . import cad

    move = np.zeros(3)
    if spec.wings:  # the origin of the specification is near the wing, not in the middle of the propellers
        move = np.mean([_flu(r.position) for r in spec.rotors], 0) - np.mean([r.position for r in shape.rotors], 0)
    problem = "import the STEP file into the specification first, with the same front direction"
    if len(shape.rotors) != len(spec.rotors):
        raise ValueError(f"the specification has {len(spec.rotors)} motors and the STEP file has {len(shape.rotors)} propellers: {problem}")
    left = [SimpleNamespace(position=r.position + move, points=r.points + move, nacelle=n) for r, n in zip(shape.rotors, shape.nacelles)]
    rotors = []
    for i, rotor in enumerate(spec.rotors):
        at = _flu(rotor.position)
        near = min(left, key=lambda r: np.linalg.norm(r.position - at))
        if np.linalg.norm((near.position - at)[:2]) > 0.1 * max(np.linalg.norm(at[:2]), 0.05):
            raise ValueError(f"the motor positions of the specification and of the STEP file are different (motor {i + 1}): {problem}")
        near.position[2] = at[2]  # the link has the height of the specification; the points keep that of the STEP file
        rotors.append(near)
        left = [r for r in left if r is not near]
    colours, *nacelles = [[(c, points + move) for c, points in cad.by_colour(parts)] for parts in (shape.body, *(r.nacelle for r in rotors))]
    return SimpleNamespace(rotors=rotors, colours=colours, nacelles=nacelles, lowest=shape.lowest + move[2])


def export(spec: Spec, out_dir: str | Path, payload: float = 0.0, shape=None) -> dict[str, Path]:
    """Write a self-contained Gazebo Harmonic model, world, setup .param, and README.txt. shape: cad.read of a STEP file of the vehicle.
    It gives the look and the ground contact only: the physics in flight are those of the specification."""
    if payload < 0:
        raise ValueError(f"payload must be >= 0, got {payload}")
    # the Gazebo LiftDrag system sees the link speed, not the rotor downwash: a vane in hover gives no force. The heli
    # elements have one head. Use the SITL plant (ardumorph sitl) for these frames
    if spec.frame_class in (8, 9):
        raise ValueError("Gazebo has no rotor downwash on the vanes of a SingleCopter or CoaxCopter: fly it with `ardumorph sitl`")
    if spec.heli is not None and spec.heli.dual_separation:
        raise ValueError("the Gazebo export has one rotor head: a tandem helicopter does not fly in Gazebo")
    kind = _vehicle_kind(spec)
    if kind == "tailsitter" and spec.frame_class == 10 and spec.tilt is None:
        raise ValueError("Gazebo has no propeller wash on the elevons, and this tailsitter hovers with them only: fly it with `ardumorph sitl`")
    vehicle = physics.analyze(spec)
    if shape is not None:
        if kind not in ("multirotor", "tiltrotor", "quadplane"):
            raise ValueError("a STEP shape is for a multirotor, a QuadPlane or a tiltrotor")
        shape = _match_shape(spec, shape)
    meshes = look.Meshes(spec.name)
    model_sdf, params, spawn_z = _build_model_and_params(vehicle, payload, meshes, shape)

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
    meshes.write(model_dir)
    paths["model"].write_text(model_sdf, encoding="utf-8")
    paths["config"].write_text(_model_config(spec.name), encoding="utf-8")
    paths["world"].write_text(_world_sdf(spec.name, spawn_z), encoding="utf-8")
    paths["param"].write_text(
        param_export.param_file(params, f"ArduMorph Gazebo setup for {spec.name}"),
        encoding="utf-8",
    )
    paths["readme"].write_text(_readme(spec, kind, payload), encoding="utf-8")
    return paths
