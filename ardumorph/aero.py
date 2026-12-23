"""Forces and moments on the airframe: rotors, wing and body drag. Frame: the spec frame (hover frame, FRD).

The SITL plant (sitl.py) and the trim and linearization (flight.py) use the same function, `loads`.

# ponytail: the rotors do not blow on the wing, and the wing does not change the rotor inflow. Add a slipstream term if a tailsitter with rotors ahead of the wing needs it.
# ponytail: a rotor in an airflow across its disc keeps its axial thrust and has no side force or flapping moment.
# ponytail: the wing has no twist, and its pitching moment about the quarter-chord point is the constant cm0 of the spec.
# ponytail: downwash of a wing on the wings behind it: the lifting-line angle 2 CL / (pi AR), the same at all strips, at once
#   (no wake delay), with no decrease for a vertical gap or a lateral offset, faded out when the front wing stalls. No upwash ahead of a wing.
#   A wing gets the wake only of wings within 60 deg upstream of it, so side-by-side panels (a V-tail) do not interact.
#   With 3 or more wings in a row, the downwash of a middle wing does not include the downwash that it gets.
"""

import functools
import math
from dataclasses import replace

import numpy as np

from .physics import G, RHO, analyze
from .spec import motor_channels, wing_axes as wing_axes

STRIPS = 12  # wing strips along the span: they give the roll and yaw damping
_STRIP_FRAC = (np.arange(STRIPS) + 0.5) / STRIPS - 0.5
STALL = np.radians(15.0)  # change from attached flow to flat-plate flow
BLEND = 50.0  # sharpness of that change
WING_CL_MAX = 0.9  # largest lift coefficient of a wing / that of its airfoil: the lift falls to zero at the tips
OSWALD = 0.8
# ponytail: the next four constants make a plant wing that is not the wing of the tuner (docs/results.md, section 10). predict uses these defaults.
SLOPE = 1.0  # factor on the lift slope of the attached flow
PLATE_90 = None  # normal force coefficient of the separated flow at 90 deg for a wing of finite span. None: 2 sin(alpha), the plate of infinite span
PLATEAU = None  # lift coefficient that the wing keeps after the stall, up to 45 deg. None: the lift decreases at the stall
SEPARATED_CP = 0.25  # centre of pressure of the separated flow, as a fraction of the chord from the leading edge
ZERO_THRUST_ADVANCE = 1.28  # the rotor thrust is zero at this axial speed / (pitch * rotation frequency): the median of the UIUC propeller tests
# ponytail: the propeller torque falls linearly with the advance ratio, to 1 - TORQUE_DROP of the static torque where the thrust is zero
#   (about 0.3 to 0.4 for usual propellers in published propeller data).
TORQUE_DROP = 0.65
BLADE_WIDTH = 0.17  # mean blade chord over the rotor radius of usual propellers: the specification has no chord (rotor_drag)


def rotor_drag(spec, prop, thrust, v, lean):
    """N, the drag (H-force) of one rotor in the plane of its disc, in level flight at v m/s with the disc leaned forward by lean rad.

    Blade elements of a rigid rotor: C_H = mu (sigma Cd / 4 + sigma a lambda theta / 4), theta the mean blade angle. The hover torque
    gives the profile part, C_Q = sigma Cd / 8 + 1.15 lambda C_T, and the thrust gives the blade angle: C_T = sigma a (theta / 3 - lambda / 2) / 2."""
    radius = 0.5 * spec.prop_diameter
    q_area = RHO * spec.air * math.pi * radius**2
    c_t0, c_q0 = prop.k_t / (q_area * radius**2), prop.k_q / (q_area * radius**3)
    lambda_0 = math.sqrt(0.5 * c_t0)
    profile = 2 * max(c_q0 - 1.15 * lambda_0 * c_t0, 0.0)
    axial = v * math.sin(lean)
    half = math.pi * axial / (ZERO_THRUST_ADVANCE * (prop.pitch or spec.prop_pitch))  # k_t w^2 (1 - axial / zero-thrust speed) = thrust
    tip = radius * (half + math.sqrt(half**2 + max(thrust, 0.0) / prop.k_t))
    if tip <= 0.0:
        return 0.0
    mu, c_t = v * math.cos(lean) / tip, thrust / (q_area * tip**2)
    lam = axial / tip + 0.5 * c_t / math.hypot(mu, lambda_0)
    lift = 5.7 * spec.prop_blades * BLADE_WIDTH / math.pi  # sigma a
    return q_area * tip**2 * mu * (profile + lam * (1.5 * c_t + 0.375 * lift * lam))


def inflow_torque(k_q, rotor, axial, pitch):
    """N m, the propeller torque k_q w^2 (1 - TORQUE_DROP J) with the axial inflow (m/s). J: inflow / zero-thrust speed, at most 1."""
    drop = TORQUE_DROP * k_q * rotor * np.maximum(axial, 0.0) * 2 * np.pi / (ZERO_THRUST_ADVANCE * pitch)
    return k_q * rotor**2 - np.minimum(drop, TORQUE_DROP * k_q * rotor**2)


def full_throttle_omega(pr, pitch: float, v_axial: float) -> float:
    """rad/s, the steady rotor speed at full ESC duty with an axial inflow v_axial (m/s). The propeller torque
    k_q w^2 (1 - TORQUE_DROP J) falls with the inflow (J = v_axial / zero-thrust speed, at most 1: inflow_torque), so the motor speeds up."""
    a = pr.resistance * pr.kv * pr.k_q
    b = 1 / pr.kv - a * TORQUE_DROP * 2 * math.pi * max(v_axial, 0.0) / (ZERO_THRUST_ADVANCE * pitch)
    c = max(pr.volts - pr.resistance * pr.no_load_current, 0.0)
    w = (-b + math.sqrt(b * b + 4 * a * c)) / (2 * a)
    a *= 1 - TORQUE_DROP  # the torque never falls below this share of the static torque: that speed is the limit
    return min(w, (-1 / pr.kv + math.sqrt(1 / pr.kv**2 + 4 * a * c)) / (2 * a))


def cross(a, b):
    """np.cross of vectors [..., 3]: np.cross is slow on small arrays, and the trims call it many times."""
    a, b = np.asarray(a), np.asarray(b)
    if a.shape == b.shape == (3,):  # one pair of vectors, as in each plant step: plain floats are faster than the array machinery
        (ax, ay, az), (bx, by, bz) = a.tolist(), b.tolist()
        return np.array([ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx], float)
    out = np.empty(np.broadcast_shapes(a.shape, b.shape), np.result_type(a, b, float))
    out[..., 0] = a[..., 1] * b[..., 2] - a[..., 2] * b[..., 1]
    out[..., 1] = a[..., 2] * b[..., 0] - a[..., 0] * b[..., 2]
    out[..., 2] = a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]
    return out


def separated(alpha, stall=STALL):
    """0 in attached flow, 1 in separated flow. stall: rad, the angle of attack where a positive lift stalls."""
    up, down = np.exp(-BLEND * (alpha - stall)), np.exp(BLEND * (alpha + STALL))
    return (1 + up + down) / ((1 + up) * (1 + down))


def coefficients(alpha, aspect, cd0, plate=None, zero_lift=0.0, stall=STALL):
    """Lift and drag coefficients for an angle of attack from -180 to 180 deg: attached flow blended into a flat plate.
    plate: separated(alpha, stall), when the caller has it. zero_lift, stall: rad, of the airfoil (Wing)."""
    slope = SLOPE * 2 * np.pi * aspect / (2 + np.sqrt(4 + aspect**2))  # Helmbold
    plate = separated(alpha, stall) if plate is None else plate
    cl_attached = slope * (alpha - zero_lift)
    sin = np.sin(alpha)
    normal = 2 * sin if PLATE_90 is None else PLATE_90 * sin / (0.56 + 0.44 * np.abs(sin))
    cl = (1 - plate) * cl_attached + plate * normal * np.cos(alpha)
    cd = cd0 + (1 - plate) * cl_attached**2 / (np.pi * OSWALD * aspect) + plate * normal * sin
    if PLATEAU is not None:
        keep = np.where(np.abs(alpha) < np.pi / 4, np.minimum(np.abs(cl_attached), PLATEAU), 0.0)
        cl = np.where(keep > np.abs(cl), np.sign(alpha) * keep, cl)
    return cl, cd


def stall_angle(aspect: float, zero_lift: float, cl_max: float) -> float:
    """rad, the stall angle of a wing for the largest lift coefficient of its airfoil."""
    low, high = zero_lift, math.radians(35.0)
    for _ in range(30):
        mid = 0.5 * (low + high)
        low, high = (mid, high) if _stall_lift(aspect, zero_lift, mid) < WING_CL_MAX * cl_max else (low, mid)
    return 0.5 * (low + high)


def _stall_lift(aspect: float, zero_lift: float, stall: float) -> float:
    """The largest lift coefficient up to the stall. The flat plate far after it has 1.0 at 45 deg: that is not the stall."""
    return float(coefficients(np.linspace(zero_lift, stall + 0.05, 401), aspect, 0.0, None, zero_lift, stall)[0].max())


def wing_cl_max(w) -> float:
    """The largest lift coefficient of a wing (not of its airfoil)."""
    if (w.zero_lift, w.stall) != (0.0, STALL):
        return _stall_lift(w.span**2 / w.area, w.zero_lift, w.stall)
    return float(coefficients(np.radians(np.linspace(0.0, 30.0, 301)), w.span**2 / w.area, 0.0)[0].max())


def stall_speed(spec, mass: float) -> float:
    """m/s, the lowest level-flight airspeed of the model: the wings at their largest lift coefficient carry the weight."""
    # a tail (a wing with an elevator or a ruddervator and less than half the area of the largest wing) is trimmed with a
    # down load at the stall: it gives no lift. Tandem wings of near equal area both lift
    largest = max(w.area for w in spec.wings)
    tails = {s.wing for s in spec.surfaces if s.kind in ("elevator", "ruddervator")}
    lift = sum(w.area * abs(math.cos(w.dihedral)) * wing_cl_max(w)
               for i, w in enumerate(spec.wings) if not (i in tails and w.area < 0.5 * largest))
    return math.sqrt(2.0 * mass * G / (RHO * max(lift, 1e-6)))


def cruise_prop(spec, prop):
    """The propeller of a forward motor that is sized for cruise: its zero-thrust speed is at least 2 times cruise. The pitch
    of a plane propeller, or of a QuadPlane pusher that gives only its static thrust (vtol.cruise_motor_thrust_n)."""
    pitch = prop.pitch if prop.pitch > 0 else spec.prop_pitch
    if spec.cruise is not None:
        w_max = float(prop.omega(1.0))
        pitch = max(pitch, 2.0 * spec.cruise / max(ZERO_THRUST_ADVANCE * w_max / (2.0 * math.pi), 1e-6))
    return replace(prop, pitch=pitch)


def forward_prop(vehicle, prop=None):
    """The forward motor of a plane or a QuadPlane in the plants (sitl.py and gazebo_export.py). prop: its base (the
    propeller of the plant with its errors). A plane with its own motor, propeller and battery flies them as given. A pusher
    with only a static thrust (vtol.cruise_motor_thrust_n) has that thrust at full throttle and a propeller sized for cruise.
    Placeholder propulsion is sized for cruise, with a thrust of at least 1.2 times the maximum weight for a plane."""
    spec, prop = vehicle.spec, vehicle.prop if prop is None else prop
    if not spec.rotors and spec.propulsion_given:
        return replace(prop, pitch=prop.pitch if prop.pitch > 0 else spec.prop_pitch)
    static = prop.k_t * float(prop.omega(1.0)) ** 2
    thrust = spec.vtol.cruise_motor_thrust if spec.vtol is not None else None
    if thrust is None and not spec.rotors and spec.cruise is not None and spec.thrust_max is None:
        thrust = max(static, 1.2 * vehicle.max.mass * G)
    if thrust is not None and static > 0:
        prop = replace(prop, k_t=prop.k_t * thrust / static)
    return cruise_prop(spec, prop)


def _forward_motors(vehicle) -> list[tuple]:
    """(Propulsion, derate, sin_incidence, t0_override) for each motor pushing forward in cruise."""
    spec = vehicle.spec
    if not spec.wings:
        return []
    if not spec.rotors:  # a plane: its motor, if the spec gives one (else the propulsion is a placeholder with no thrust data)
        return [(vehicle.prop, 1.0, 1.0, None)] if spec.propulsion_given else []
    if spec.vtol is not None and spec.vtol.kind == "quadplane":
        if spec.vtol.cruise_motor_thrust is None:
            return []
        return [(cruise_prop(spec, vehicle.prop), 1.0, 1.0, float(spec.vtol.cruise_motor_thrust))]
    plist = [vehicle.prop] * len(spec.rotors) if vehicle.props is None else vehicle.props
    if spec.vtol is not None and spec.vtol.kind == "tiltrotor":
        channels = motor_channels(spec.frame_class, len(spec.rotors))
        return [
            (plist[i], float(vehicle.derate[i]), 1.0, None)
            for i, ch in enumerate(channels)
            if spec.vtol.tilt_mask & (1 << ch)
        ]
    si = math.sin(spec.incidence)
    return [(plist[i], float(vehicle.derate[i]), si, None) for i in range(len(spec.rotors))]


def level_drag(spec, weight: float, v: float) -> float:
    """N, the drag of the body and the wings in level flight on the wing at v m/s: the wings carry the weight."""
    q = 0.5 * RHO * spec.air * v * v
    cl = weight / (q * sum(w.area * abs(math.cos(w.dihedral)) for w in spec.wings))
    drag = q * spec.body_drag_area
    for w in spec.wings:
        cl_w = cl * abs(math.cos(w.dihedral))
        drag += q * w.area * (spec.cd0 + cl_w**2 / (math.pi * OSWALD * w.span**2 / w.area))
    return drag


def max_level_speed(vehicle) -> float | None:
    """m/s, the highest level-flight airspeed at maximum mass where full-throttle forward thrust equals drag.

    Returns None when the vehicle has no wings or no forward thrust data. Returns 0.0 when full-throttle
    thrust cannot overcome drag above the stall speed. The air is that of sea level.
    """
    if vehicle.spec.air != 1.0:
        vehicle = analyze(replace(vehicle.spec, air=1.0))
    spec = vehicle.spec
    motors = _forward_motors(vehicle)
    if not motors:
        return None
    s_lift = sum(w.area * abs(math.cos(w.dihedral)) for w in spec.wings)
    if s_lift <= 1e-9:
        return None
    weight = vehicle.max.mass * G

    # Motor thrust of a plane: T(V) = der k_t w(V)^2 max(0, 1 - V / V0(w)), with w(V) the rotor speed at full duty in the inflow.
    # ponytail: the rotors of the hover frame (tailsitter, tiltrotor) and a given cruise thrust keep the static rotor speed,
    #   T0 (1 - V sin_inc / V0) sin_inc, as in the trim and the SITL plant of these vehicles. Their top speed is low by about 15 %.
    curves = []
    for pr, der, si, t0_ov in motors:
        if si <= 1e-6:
            continue
        omega_max = float(pr.omega(1.0))
        pitch = pr.pitch if pr.pitch > 0 else spec.prop_pitch
        v0 = ZERO_THRUST_ADVANCE * pitch * omega_max / (2.0 * math.pi)
        t0 = t0_ov if t0_ov is not None else der * pr.k_t * omega_max**2
        if v0 > 0 and t0 > 0:
            curves.append((t0, v0, si, (pr, der, pitch) if t0_ov is None and not spec.rotors else None))
    if not curves:
        return None

    def motor_thrust(v: float, t0, v0, si, motor) -> float:
        if motor is None:
            return max(0.0, t0 * (1.0 - v * si / v0)) * si
        pr, der, pitch = motor
        w = full_throttle_omega(pr, pitch, v * si)
        return max(0.0, der * pr.k_t * w * w * (1.0 - v * si * 2.0 * math.pi / (ZERO_THRUST_ADVANCE * pitch * w))) * si

    def zero_speed(t0, v0, si, motor) -> float:
        if motor is None:
            return v0 / si
        lo, hi = v0 / si, 4.0 * v0 / si  # the faster rotor moves the zero-thrust speed up; the torque never falls below 0.35 of static
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if motor_thrust(mid, t0, v0, si, motor) > 0.0 else (lo, mid)
        return lo

    v_stall = stall_speed(spec, vehicle.max.mass)
    v_zero = max(zero_speed(*c) for c in curves)
    if v_zero <= v_stall:
        return 0.0

    def margin(v: float) -> float:
        return sum(motor_thrust(v, *c) for c in curves) - level_drag(spec, weight, v)

    # T(V) - D(V) has one peak on [v_stall, v_zero]; golden-section search finds its peak, then bisection finds the upper root.
    phi = 0.5 * (math.sqrt(5.0) - 1.0)
    a, b = v_stall, v_zero
    c, d = b - phi * (b - a), a + phi * (b - a)
    fc, fd = margin(c), margin(d)
    for _ in range(44):
        if fc < fd:
            a, c, fc = c, d, fd
            d = a + phi * (b - a)
            fd = margin(d)
        else:
            b, d, fd = d, c, fc
            c = b - phi * (b - a)
            fc = margin(c)
    v_peak = 0.5 * (a + b)
    if margin(v_peak) <= 0.0:
        return 0.0

    lo, hi = v_peak, v_zero
    for _ in range(48):
        mid = 0.5 * (lo + hi)
        if margin(mid) >= 0.0:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _centered(py: float, dihedral: float) -> bool:
    """A centered, non-vertical wing is two mirrored halves from the root; any other wing is one panel."""
    return abs(py) < 1e-3 and abs(dihedral) < math.radians(85.0)


def _tip_sign(py: float, dihedral: float) -> float:
    """+1 if the tip of a one-piece panel is at positive span fraction, else -1: the outer end of an offset panel (V-tail half), the top of a fin."""
    if abs(dihedral) >= math.radians(85.0):
        return 1.0 if math.sin(dihedral) >= 0.0 else -1.0
    return math.copysign(1.0, py) * (1.0 if math.cos(dihedral) >= 0.0 else -1.0)


def _sweep_arm(f, py: float, dihedral: float):
    """Span fraction (of the signed fractions f) that the sweep moves aft: from the root of each half, or from the middle of a panel."""
    return np.abs(f) if _centered(py, dihedral) else _tip_sign(py, dihedral) * np.asarray(f, dtype=float)


def panel_coord(w) -> np.ndarray:
    """Root-to-tip span coordinate [STRIPS] (0 root, 1 tip) of each strip: the |y| of the two halves of a centered wing, the length of a panel."""
    if _centered(float(w.position[1]), float(w.dihedral)):
        return 2.0 * np.abs(_STRIP_FRAC)
    return 0.5 + _tip_sign(float(w.position[1]), float(w.dihedral)) * _STRIP_FRAC


def surface_weights(w, span_fraction, rudder: bool = False) -> np.ndarray:
    """Share [STRIPS] of each strip that a surface over span_fraction (root-to-tip) covers: strips are not all or none.
    A rudder counts along the signed span from the bottom of its fin."""
    centered = _centered(float(w.position[1]), float(w.dihedral)) and not rudder
    u, width = (panel_coord(w) if not rudder else 0.5 + _STRIP_FRAC), (2.0 if centered else 1.0) / STRIPS
    lo, hi = span_fraction
    return np.clip(np.minimum(hi, u + 0.5 * width) - np.maximum(lo, u - 0.5 * width), 0.0, width) / width


@functools.lru_cache(maxsize=64)
def _wing_geom(span: float, area: float, incidence: float, dihedral: float, sweep: float, px: float, py: float, pz: float):
    """Cached static strip geometry for one wing.

    A centered non-vertical wing (|py| < 1e-3, |dihedral| < 85 deg) mirrors dihedral symmetrically
    across y = 0 so positive dihedral raises both wingtips equally. Offset panels (e.g. V-tail halves)
    and vertical fins (|dihedral| >= 85 deg) rotate uniformly as a single panel.
    """
    c, s = math.cos(incidence), math.sin(incidence)
    chord = np.array([c, 0.0, -s])
    normal_0 = np.array([-s, 0.0, -c])
    y_hat = np.array([0.0, 1.0, 0.0])
    aspect = span**2 / area
    if dihedral == 0.0:
        span_dir = y_hat
        normal = normal_0
        span_s = np.broadcast_to(span_dir, (STRIPS, 3)).copy()
        normal_s = np.broadcast_to(normal, (STRIPS, 3)).copy()
        pos = np.array([px, py, pz]) + np.outer(_STRIP_FRAC * span, span_dir)
    elif abs(py) < 1e-3 and abs(dihedral) < math.radians(85.0):
        cd, sd = math.cos(dihedral), math.sin(dihedral)
        span_dir = cd * y_hat + sd * normal_0
        normal = -sd * y_hat + cd * normal_0
        side = np.where(_STRIP_FRAC >= 0.0, 1.0, -1.0)
        span_s = cd * y_hat[None, :] + (side * sd)[:, None] * normal_0[None, :]
        normal_s = (-side * sd)[:, None] * y_hat[None, :] + cd * normal_0[None, :]
        pos = (
            np.array([px, py, pz])[None, :]
            + (_STRIP_FRAC * span * cd)[:, None] * y_hat[None, :]
            + (np.abs(_STRIP_FRAC) * span * sd)[:, None] * normal_0[None, :]
        )
    else:
        cd, sd = math.cos(dihedral), math.sin(dihedral)
        span_dir = cd * y_hat + sd * normal_0
        normal = -sd * y_hat + cd * normal_0
        span_s = np.broadcast_to(span_dir, (STRIPS, 3)).copy()
        normal_s = np.broadcast_to(normal, (STRIPS, 3)).copy()
        pos = np.array([px, py, pz]) + np.outer(_STRIP_FRAC * span, span_dir)
    if sweep != 0.0:
        pos = pos - np.outer(_sweep_arm(_STRIP_FRAC, py, dihedral) * span * math.tan(sweep), chord)
    return chord, span_dir, normal, aspect, pos, span_s, normal_s


def span_points(w, frac) -> np.ndarray:
    """FRD points of the quarter-chord line of wing w at the signed span fractions frac (-0.5 to 0.5, positive: right).

    The strips of _wing_geom lie on this line: the sweep moves them back along the chord, which turns with the incidence."""
    c, s = math.cos(w.incidence), math.sin(w.incidence)
    chord, normal_0 = np.array([c, 0.0, -s]), np.array([-s, 0.0, -c])
    f = np.asarray(frac, dtype=float)
    up = np.abs(f) if _centered(float(w.position[1]), float(w.dihedral)) else f  # a centered wing: both tips up
    return (np.asarray(w.position, dtype=float) + np.outer(f * w.span * math.cos(w.dihedral), [0.0, 1.0, 0.0])
            + np.outer(up * w.span * math.sin(w.dihedral), normal_0) - np.outer(_sweep_arm(f, float(w.position[1]), float(w.dihedral)) * w.span * math.tan(w.sweep), chord))


def _geom_key(w) -> tuple:
    return (float(w.span), float(w.area), float(w.incidence), float(getattr(w, "dihedral", 0.0)),
            float(getattr(w, "sweep", 0.0)), float(w.position[0]), float(w.position[1]), float(w.position[2]))


def wing_geom(w):
    """_wing_geom of a Wing."""
    return _wing_geom(*_geom_key(w))


def _foil_key(w) -> tuple:
    return float(getattr(w, "zero_lift", 0.0)), float(getattr(w, "stall", STALL))


@functools.lru_cache(maxsize=64)
def _wing_set(keys: tuple, foils: tuple) -> dict:
    """The static arrays of some wings together, [wings, strips or 1, ...]: one array operation for all wings in each plant step."""
    zero_lift, stall = np.array(foils).T[..., None]
    chord, _, _, aspect, pos, span_s, normal_s = zip(*(_wing_geom(*k) for k in keys))
    span, area, dihedral = (np.array([k[i] for k in keys]) for i in (0, 1, 3))
    position = np.array([k[5:8] for k in keys])
    behind = position[:, None] - position  # [wing, other]: from the other wing to this one
    return {"chord": np.array(chord)[:, None], "aspect": np.array(aspect)[:, None], "pos": np.array(pos), "span_s": np.array(span_s),
            "normal_s": np.array(normal_s), "area": area[:, None], "mean_chord": (area / span)[:, None],
            "zero_lift": zero_lift, "stall": stall, "level": np.array([abs(math.cos(d)) for d in dihedral]), "behind": behind, "distance": np.linalg.norm(behind, axis=-1)}


def _wing_set_loads(g, cm0, cg, v_body, omega, cd0, downwash=None, delta=None):
    """wing_loads of each wing of a _wing_set: force [..., wings, 3], moment [..., wings, 3] and downwash [..., wings].
    cm0 [wings, 1]. downwash: [..., wings]. delta: (d_cl, d_cm, d_cd), each [wings, strips]."""
    chord, normal_s, area = g["chord"], g["normal_s"], g["area"]
    r = g["pos"] - cg  # [wings, strips, 3]
    v = v_body[..., None, None, :] + cross(omega[..., None, None, :], r)
    vc = (v * chord).sum(-1)
    vn = (v * normal_s).sum(-1)
    speed = np.hypot(vc, vn)
    alpha = np.arctan2(-vn, vc)
    if downwash is not None and np.any(downwash):
        alpha = alpha - downwash[..., None]
        vc, vn = speed * np.cos(alpha), -speed * np.sin(alpha)
    plate = separated(alpha, g["stall"])
    cl, cd = coefficients(alpha, g["aspect"], cd0, plate, g["zero_lift"])
    cm = cm0 * (1.0 - plate)  # the zero-lift moment goes away when the flow separates
    if delta is not None:
        d_cl, d_cm, d_cd = delta
        eff = 1.0 - 0.5 * plate
        cl = cl + eff * d_cl
        cd = cd + d_cd
        cm = cm + eff * d_cm
    q_area = 0.5 * RHO * speed * area / STRIPS  # dynamic pressure * strip area / speed
    lift = -vn[..., None] * chord + vc[..., None] * normal_s  # speed * unit vector at 90 deg to the airflow
    drag = -(vc[..., None] * chord + vn[..., None] * normal_s)
    force = q_area[..., None] * (cl[..., None] * lift + cd[..., None] * drag)
    arm = r - (plate * (SEPARATED_CP - 0.25) * g["mean_chord"])[..., None] * chord  # the chord vector points to the leading edge
    moment = cross(arm, force).sum(-2)
    if np.any(cm):
        moment = moment + ((q_area * speed * g["mean_chord"] * cm)[..., None] * g["span_s"]).sum(-2)
    wake = 2 * cl.mean(-1) / (np.pi * g["aspect"][:, 0]) * (1 - plate.mean(-1))
    return force.sum(-2), moment, wake


def wing_loads(wing, cg, v_body, omega, cd0, downwash=0.0, strip_delta=None):
    """Force and moment about the CG from the wing, for the velocity of the CG through the air and the body rate.
    v_body, omega: [..., 3], for a batch of states. downwash: rad, [...] or a number, the angle that the wings ahead turn the airflow down by.
    strip_delta: optional (d_cl, d_cm, d_cd) arrays of shape (STRIPS,) from control-surface deflections.
    Also returns the downwash [...] of this wing on the wings behind it."""
    delta = None if strip_delta is None else [np.asarray(x)[None] for x in strip_delta]
    force, moment, wake = _wing_set_loads(_wing_set((_geom_key(wing),), (_foil_key(wing),)), getattr(wing, "cm0", 0.0), cg, np.asarray(v_body, float),
                                          np.asarray(omega, float), cd0, np.asarray(downwash, float)[..., None], delta)
    return force[..., 0, :], moment[..., 0, :], wake[..., 0]


def wings_loads(spec, cg, v_body, omega, wing_deltas=None):
    """Force and moment about the CG of all the wings, each with the downwash of the wings ahead of it in the airflow."""
    v_body, omega = np.asarray(v_body, float), np.asarray(omega, float)
    g = _wing_set(tuple(_geom_key(w) for w in spec.wings), tuple(_foil_key(w) for w in spec.wings))
    cm0 = np.array([getattr(w, "cm0", 0.0) for w in spec.wings])[:, None]
    downwash = None
    if len(spec.wings) > 1:
        # the downwash turns the airflow down: a panel with dihedral d sees cos(d) of it, a vertical fin none. The wake of a
        # panel with dihedral d turns the airflow down by cos(d) of its angle: a vertical fin turns it sideways.
        # Only a wing well upstream (within 60 deg of the airflow) puts its wake on w: side-by-side panels do not.
        speed = np.linalg.norm(v_body, axis=-1)[..., None, None]
        ahead = -(g["behind"] @ v_body[..., None, :, None])[..., 0] > 0.5 * speed * g["distance"]  # [..., wing, other]
        if ahead.any():
            wake = g["level"] * _wing_set_loads(g, cm0, cg, v_body, omega, spec.cd0)[2]
            downwash = g["level"] * np.where(ahead, wake[..., None, :], 0.0).sum(-1)
    delta = None if wing_deltas is None else [np.array(x) for x in zip(*wing_deltas)]
    force, moment, _ = _wing_set_loads(g, cm0, cg, v_body, omega, spec.cd0, downwash, delta)
    return force.sum(-2), moment.sum(-2)


def rotor_table(vehicle):
    """The arrays of the rotors that loads reads at each call: positions, axes, spins, derate * k_t, k_q, rotor inertia, pitch.
    A plant that calls loads at each step passes the table once made."""
    spec, p = vehicle.spec, vehicle.prop
    props = getattr(vehicle, "props", None)
    if props is None:
        k_t, k_q, j_r = p.k_t, p.k_q, p.rotor_inertia
    else:
        k_t = np.array([pr.k_t for pr in props])
        k_q = np.array([pr.k_q for pr in props])
        j_r = np.array([pr.rotor_inertia for pr in props])
    pitch = np.array([pr.pitch for pr in props]) if props is not None and hasattr(props[0], "pitch") else spec.prop_pitch
    return (np.array([x.position for x in spec.rotors]), np.array([x.axis for x in spec.rotors]),
            np.array([x.spin for x in spec.rotors], dtype=float), vehicle.derate * k_t, k_q, j_r, pitch)


def loads(vehicle, cg, v_body, omega, rotor, rotor_accel=0.0, rotor_axes=None, wing_deltas=None, table=None):
    """Force and moment about the CG. rotor: speed of each rotor (rad/s). rotor_accel: its rate of change.
    v_body, omega [..., 3] and rotor [..., rotors]: for a batch of states.
    rotor_axes: optional [rotors, 3] current unit thrust directions (e.g. tilted rotors).
    wing_deltas: optional list of per-wing (d_cl, d_cm, d_cd) tuples from control surfaces.
    table: rotor_table(vehicle), when the caller has it."""
    spec = vehicle.spec
    v_body, omega = np.asarray(v_body, float), np.asarray(omega, float)
    if spec.rotors:
        position, axis, spin, derated_k_t, k_q, j_r, pitch = rotor_table(vehicle) if table is None else table
        r = position - cg
        axis = axis if rotor_axes is None else np.asarray(rotor_axes, float)
        thrust = derated_k_t * rotor**2
        if spec.wings:  # axial airflow lowers the thrust. Vehicles without a wing keep the static thrust (the stage 1 plant).
            axial = ((v_body[..., None, :] + cross(omega[..., None, :], r)) * axis).sum(-1)
            thrust = np.maximum(thrust - derated_k_t * rotor * axial * 2 * np.pi / (ZERO_THRUST_ADVANCE * pitch), 0.0)
        reaction = spin * (k_q * rotor**2 + j_r * rotor_accel)
        force = (thrust[..., None] * axis).sum(-2)
        moment = (cross(r, thrust[..., None] * axis) - reaction[..., None] * axis).sum(-2)
    else:
        shape = np.broadcast_shapes(v_body.shape[:-1], omega.shape[:-1])
        force = np.zeros((*shape, 3))
        moment = np.zeros((*shape, 3))
    if spec.wings:
        wing_force, wing_moment = wings_loads(spec, cg, v_body, omega, wing_deltas)
        force = force + wing_force - 0.5 * RHO * spec.body_drag_area * np.linalg.norm(v_body, axis=-1, keepdims=True) * v_body
        moment = moment + wing_moment
    return force, moment
