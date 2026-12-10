"""Forces and moments on the airframe: rotors, wing and body drag. Frame: the spec frame (hover frame, FRD).

The SITL plant (sitl.py) and the trim and linearization (flight.py) use the same function, `loads`.

# ponytail: the rotors do not blow on the wing, and the wing does not change the rotor inflow. Add a slipstream term if a tailsitter with rotors ahead of the wing needs it.
# ponytail: a rotor in an airflow across its disc keeps its axial thrust and has no side force or flapping moment.
# ponytail: the wing has no pitching moment about its quarter-chord point and no sweep, twist or dihedral.
# ponytail: downwash of a wing on the wings behind it: the lifting-line angle 2 CL / (pi AR), the same at all strips, at once
#   (no wake delay), with no decrease for a vertical gap or a lateral offset, faded out when the front wing stalls. No upwash ahead of a wing.
#   With 3 or more wings in a row, the downwash of a middle wing does not include the downwash that it gets.
"""

import numpy as np

from .physics import RHO
from .spec import wing_axes

STRIPS = 12  # wing strips along the span: they give the roll and yaw damping
STALL = np.radians(15.0)  # change from attached flow to flat-plate flow
BLEND = 50.0  # sharpness of that change
OSWALD = 0.8
# ponytail: the next four constants make a plant wing that is not the wing of the tuner (docs/results.md, section 10). predict uses these defaults.
SLOPE = 1.0  # factor on the lift slope of the attached flow
PLATE_90 = None  # normal force coefficient of the separated flow at 90 deg for a wing of finite span. None: 2 sin(alpha), the plate of infinite span
PLATEAU = None  # lift coefficient that the wing keeps after the stall, up to 45 deg. None: the lift decreases at the stall
SEPARATED_CP = 0.25  # centre of pressure of the separated flow, as a fraction of the chord from the leading edge
ZERO_THRUST_ADVANCE = 1.1  # the rotor thrust is zero at this axial speed / (pitch * rotation frequency)



def cross(a, b):
    """np.cross of vectors [..., 3]: np.cross is slow on small arrays, and the trims call it many times."""
    a, b = np.asarray(a), np.asarray(b)
    return np.stack([a[..., 1] * b[..., 2] - a[..., 2] * b[..., 1], a[..., 2] * b[..., 0] - a[..., 0] * b[..., 2],
                     a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]], -1)


def separated(alpha):
    """0 in attached flow, 1 in separated flow."""
    up, down = np.exp(-BLEND * (alpha - STALL)), np.exp(BLEND * (alpha + STALL))
    return (1 + up + down) / ((1 + up) * (1 + down))


def coefficients(alpha, aspect, cd0):
    """Lift and drag coefficients for an angle of attack from -180 to 180 deg: attached flow blended into a flat plate."""
    slope = SLOPE * 2 * np.pi * aspect / (2 + np.sqrt(4 + aspect**2))  # Helmbold
    plate = separated(alpha)
    cl_attached = slope * alpha
    sin = np.sin(alpha)
    normal = 2 * sin if PLATE_90 is None else PLATE_90 * sin / (0.56 + 0.44 * np.abs(sin))
    cl = (1 - plate) * cl_attached + plate * normal * np.cos(alpha)
    cd = cd0 + (1 - plate) * cl_attached**2 / (np.pi * OSWALD * aspect) + plate * normal * sin
    if PLATEAU is not None:
        keep = np.where(np.abs(alpha) < np.pi / 4, np.minimum(np.abs(cl_attached), PLATEAU), 0.0)
        cl = np.where(keep > np.abs(cl), np.sign(alpha) * keep, cl)
    return cl, cd


def wing_loads(wing, cg, v_body, omega, cd0, downwash=0.0):
    """Force and moment about the CG from the wing, for the velocity of the CG through the air and the body rate.
    v_body, omega: [..., 3], for a batch of states. downwash: rad, [...] or a number, the angle that the wings ahead turn the airflow down by.
    Also returns the downwash [...] of this wing on the wings behind it."""
    chord, normal = wing_axes(wing)
    aspect = wing.span**2 / wing.area
    y = (np.arange(STRIPS) + 0.5) / STRIPS * wing.span - wing.span / 2
    r = wing.position + np.outer(y, [0.0, 1.0, 0.0]) - cg  # [strips, 3]
    v = v_body[..., None, :] + cross(omega[..., None, :], r)
    vc, vn = v @ chord, v @ normal
    speed = np.hypot(vc, vn)
    alpha = np.arctan2(-vn, vc)
    if np.any(downwash):
        alpha = alpha - np.asarray(downwash)[..., None]
        vc, vn = speed * np.cos(alpha), -speed * np.sin(alpha)
    cl, cd = coefficients(alpha, aspect, cd0)
    q_area = 0.5 * RHO * speed * wing.area / STRIPS  # dynamic pressure * strip area / speed
    lift = -vn[..., None] * chord + vc[..., None] * normal  # speed * unit vector at 90 deg to the airflow
    drag = -(vc[..., None] * chord + vn[..., None] * normal)
    force = q_area[..., None] * (cl[..., None] * lift + cd[..., None] * drag)
    arm = r - (separated(alpha) * (SEPARATED_CP - 0.25) * wing.area / wing.span)[..., None] * chord  # the chord vector points to the leading edge
    wake = 2 * cl.mean(-1) / (np.pi * aspect) * (1 - separated(alpha).mean(-1))
    return force.sum(-2), cross(arm, force).sum(-2), wake


def loads(vehicle, cg, v_body, omega, rotor, rotor_accel=0.0):
    """Force and moment about the CG. rotor: speed of each rotor (rad/s). rotor_accel: its rate of change.
    v_body, omega [..., 3] and rotor [..., rotors]: for a batch of states."""
    spec, p = vehicle.spec, vehicle.prop
    v_body, omega = np.asarray(v_body, float), np.asarray(omega, float)
    r = np.array([x.position for x in spec.rotors]) - cg
    axis = np.array([x.axis for x in spec.rotors])
    spin = np.array([x.spin for x in spec.rotors], dtype=float)
    thrust = vehicle.derate * p.k_t * rotor**2
    if spec.wings:  # axial airflow lowers the thrust. Vehicles without a wing keep the static thrust (the stage 1 plant).
        axial = ((v_body[..., None, :] + cross(omega[..., None, :], r)) * axis).sum(-1)
        thrust = np.maximum(thrust - vehicle.derate * p.k_t * rotor * axial * 2 * np.pi / (ZERO_THRUST_ADVANCE * spec.prop_pitch), 0.0)
    reaction = spin * (p.k_q * rotor**2 + p.rotor_inertia * rotor_accel)
    force = (thrust[..., None] * axis).sum(-2)
    moment = (cross(r, thrust[..., None] * axis) - reaction[..., None] * axis).sum(-2)
    if spec.wings:
        downwash = [0.0] * len(spec.wings)
        if len(spec.wings) > 1:  # each wing gets the downwash of the wings ahead of it in the airflow
            wakes = [wing_loads(w, cg, v_body, omega, spec.cd0)[2] for w in spec.wings]
            downwash = [sum(np.where(v_body @ (w.position - other.position) < 0, wake, 0.0) for other, wake in zip(spec.wings, wakes) if other is not w)
                        for w in spec.wings]
        wing_force, wing_moment = 0.0, 0.0
        for wing, angle in zip(spec.wings, downwash):
            f, m, _ = wing_loads(wing, cg, v_body, omega, spec.cd0, angle)
            wing_force, wing_moment = wing_force + f, wing_moment + m
        force = force + wing_force - 0.5 * RHO * spec.body_drag_area * np.linalg.norm(v_body, axis=-1, keepdims=True) * v_body
        moment = moment + wing_moment
    return force, moment
