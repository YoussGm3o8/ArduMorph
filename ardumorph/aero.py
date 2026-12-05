"""Forces and moments on the airframe: rotors, wing and body drag. Frame: the spec frame (hover frame, FRD).

The SITL plant (sitl.py) and the trim and linearization (flight.py) use the same function, `loads`.

# ponytail: the rotors do not blow on the wing, and the wing does not change the rotor inflow. Add a slipstream term if a tailsitter with rotors ahead of the wing needs it.
# ponytail: a rotor in an airflow across its disc keeps its axial thrust and has no side force or flapping moment.
# ponytail: the wing has no pitching moment about its quarter-chord point and no sweep, twist or dihedral.
"""

import numpy as np

from .physics import RHO

STRIPS = 12  # wing strips along the span: they give the roll and yaw damping
STALL = np.radians(15.0)  # change from attached flow to flat-plate flow
BLEND = 50.0  # sharpness of that change
OSWALD = 0.8
ZERO_THRUST_ADVANCE = 1.1  # the rotor thrust is zero at this axial speed / (pitch * rotation frequency)


def wing_axes(wing):
    """Unit vectors: chord (to the leading edge) and normal (to the upper side)."""
    c, s = np.cos(wing.incidence), np.sin(wing.incidence)
    return np.array([c, 0.0, -s]), np.array([-s, 0.0, -c])


def coefficients(alpha, aspect, cd0):
    """Lift and drag coefficients for an angle of attack from -180 to 180 deg: attached flow blended into a flat plate."""
    slope = 2 * np.pi * aspect / (2 + np.sqrt(4 + aspect**2))  # Helmbold
    up, down = np.exp(-BLEND * (alpha - STALL)), np.exp(BLEND * (alpha + STALL))
    plate = (1 + up + down) / ((1 + up) * (1 + down))  # 0 in attached flow, 1 in separated flow
    cl_attached = slope * alpha
    cl = (1 - plate) * cl_attached + plate * 2 * np.sin(alpha) * np.cos(alpha)
    cd = cd0 + (1 - plate) * cl_attached**2 / (np.pi * OSWALD * aspect) + plate * 2 * np.sin(alpha) ** 2
    return cl, cd


def wing_loads(wing, cg, v_body, omega):
    """Force and moment about the CG from the wing, for the velocity of the CG through the air and the body rate."""
    chord, normal = wing_axes(wing)
    y = (np.arange(STRIPS) + 0.5) / STRIPS * wing.span - wing.span / 2
    r = wing.position + np.outer(y, [0.0, 1.0, 0.0]) - cg
    v = v_body + np.cross(omega, r)
    vc, vn = v @ chord, v @ normal
    speed = np.hypot(vc, vn)
    alpha = np.arctan2(-vn, vc)
    cl, cd = coefficients(alpha, wing.span**2 / wing.area, wing.cd0)
    q_area = 0.5 * RHO * speed * wing.area / STRIPS  # dynamic pressure * strip area / speed
    lift = np.outer(-vn, chord) + np.outer(vc, normal)  # speed * unit vector at 90 deg to the airflow
    drag = -(np.outer(vc, chord) + np.outer(vn, normal))
    force = q_area[:, None] * (cl[:, None] * lift + cd[:, None] * drag)
    return force.sum(0), np.cross(r, force).sum(0)


def loads(vehicle, cg, v_body, omega, rotor, rotor_accel=0.0):
    """Force and moment about the CG. rotor: speed of each rotor (rad/s). rotor_accel: its rate of change."""
    spec, p = vehicle.spec, vehicle.prop
    r = np.array([x.position for x in spec.rotors]) - cg
    axis = np.array([x.axis for x in spec.rotors])
    spin = np.array([x.spin for x in spec.rotors], dtype=float)
    thrust = vehicle.derate * p.k_t * rotor**2
    if spec.wing:  # axial airflow lowers the thrust. Vehicles without a wing keep the static thrust (the stage 1 plant).
        axial = ((v_body + np.cross(omega, r)) * axis).sum(1)
        thrust = np.maximum(thrust - vehicle.derate * p.k_t * rotor * axial * 2 * np.pi / (ZERO_THRUST_ADVANCE * spec.prop_pitch), 0.0)
    reaction = spin * (p.k_q * rotor**2 + p.rotor_inertia * rotor_accel)
    force = (thrust[:, None] * axis).sum(0)
    moment = (np.cross(r, thrust[:, None] * axis) - reaction[:, None] * axis).sum(0)
    if spec.wing:
        wing_force, wing_moment = wing_loads(spec.wing, cg, v_body, omega)
        force = force + wing_force - 0.5 * RHO * spec.wing.body_drag_area * np.linalg.norm(v_body) * v_body
        moment = moment + wing_moment
    return force, moment
