"""Forces and moments on the airframe: rotors, wing and body drag. Frame: the spec frame (hover frame, FRD).

The SITL plant (sitl.py) and the trim and linearization (flight.py) use the same function, `loads`.

# ponytail: the rotors do not blow on the wing, only on the control surfaces of a tailsitter (wash_strips), and the wing does not change the rotor inflow.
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


def rotor_drag(spec, prop, thrust, v, lean, diameter=None):
    """N, the drag (H-force) of one rotor in the plane of its disc, in level flight at v m/s with the disc leaned forward by lean rad.

    Blade elements of a rigid rotor: C_H = mu (sigma Cd / 4 + sigma a lambda theta / 4), theta the mean blade angle. The hover torque
    gives the profile part, C_Q = sigma Cd / 8 + 1.15 lambda C_T, and the thrust gives the blade angle: C_T = sigma a (theta / 3 - lambda / 2) / 2."""
    radius = 0.5 * (diameter or spec.prop_diameter)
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
    return float(getattr(w, "zero_lift", 0.0)), float(getattr(w, "stall", STALL)), float(getattr(w, "cm0", 0.0))


@functools.lru_cache(maxsize=64)
def _wing_set(keys: tuple, foils: tuple) -> tuple:
    """Cached plain-float strip tables of a wing set, plus pairwise offsets for downwash."""
    wings, positions = [], []
    for k, (zl, st, cm0) in zip(keys, foils):
        chord, _, _, aspect, pos, span_s, normal_s = _wing_geom(*k)
        span, area, dihedral = k[0], k[1], k[3]
        cx, _, cz = chord.tolist()
        strips = tuple((*p, *n, *s) for p, n, s in zip(pos.tolist(), normal_s.tolist(), span_s.tolist()))
        wings.append((cx, cz, 2.0 * math.pi * aspect / (2.0 + math.sqrt(4.0 + aspect * aspect)), 1.0 / (math.pi * aspect),
                      0.5 * RHO * area / STRIPS, area / span, zl, st, cm0, abs(math.cos(dihedral)), 2.0 / (math.pi * aspect) / STRIPS, strips))
        positions.append(k[5:8])
    behind = tuple(tuple((p[0] - q[0], p[1] - q[1], p[2] - q[2]) for q in positions) for p in positions)
    half_dist = tuple(tuple(0.5 * math.sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]) for b in row) for row in behind)
    return tuple(wings), behind, half_dist


def _spec_wing_set(spec) -> tuple:
    return _wing_set(tuple(_geom_key(w) for w in spec.wings), tuple(_foil_key(w) for w in spec.wings))


def _wing_eval(w, cgx: float, cgy: float, cgz: float, vbx: float, vby: float, vbz: float,
               ox: float, oy: float, oz: float, cd0: float, dw: float, delta_w):
    """Force, moment and wake of one wing from _wing_set in plain floats."""
    cx, cz, base_slope, inv_pa, q_fac, mc, zl, st, cm0, _, wake_fac, strips = w
    inv_poa = inv_pa / OSWALD
    slope, plate90, plateau, cp_shift = SLOPE * base_slope, PLATE_90, PLATEAU, (SEPARATED_CP - 0.25) * mc
    blend, stall_neg, has_dw = BLEND, STALL, dw != 0.0
    _hypot, _atan2, _exp, _sin, _cos = math.hypot, math.atan2, math.exp, math.sin, math.cos
    if delta_w is not None:
        d_cl, d_cm, d_cd = (x.tolist() if isinstance(x, np.ndarray) else x for x in delta_w)
    fx_s = fy_s = fz_s = mx_s = my_s = mz_s = cl_sum = pl_sum = 0.0
    for k, (px, py, pz, nx, ny, nz, sx, sy, sz) in enumerate(strips):
        rx, ry, rz = px - cgx, py - cgy, pz - cgz
        vx, vy, vz = vbx + oy * rz - oz * ry, vby + oz * rx - ox * rz, vbz + ox * ry - oy * rx
        vc, vn = vx * cx + vz * cz, vx * nx + vy * ny + vz * nz
        speed, alpha = _hypot(vc, vn), _atan2(-vn, vc)
        if has_dw:
            alpha -= dw
            ca, sa = _cos(alpha), _sin(alpha)
            vc, vn = speed * ca, -speed * sa
        else:
            ca, sa = (vc / speed, -vn / speed) if speed > 0.0 else (1.0, 0.0)
        up, dn = _exp(min(-blend * (alpha - st), 700.0)), _exp(min(blend * (alpha + stall_neg), 700.0))  # exp stops with an error above 709
        plate = (1.0 + up + dn) / ((1.0 + up) * (1.0 + dn))
        one_m_p, cl_att = 1.0 - plate, slope * (alpha - zl)
        normal = 2.0 * sa if plate90 is None else plate90 * sa / (0.56 + 0.44 * abs(sa))
        cl, cd = one_m_p * cl_att + plate * normal * ca, cd0 + one_m_p * cl_att * cl_att * inv_poa + plate * normal * sa
        if plateau is not None and abs(alpha) < 0.7853981633974483:
            keep = min(abs(cl_att), plateau)
            if keep > abs(cl):
                cl = math.copysign(keep, alpha)
        cl_sum, pl_sum, cm = cl_sum + cl, pl_sum + plate, cm0 * one_m_p
        if delta_w is not None:
            eff = 1.0 - 0.5 * plate
            cl, cd, cm = cl + eff * d_cl[k], cd + d_cd[k], cm + eff * d_cm[k]
        qa = q_fac * speed
        fc, fn = -qa * (cl * vn + cd * vc), qa * (cl * vc - cd * vn)
        fx, fy, fz = fc * cx + fn * nx, fn * ny, fc * cz + fn * nz
        ax, ay, az = (rx - plate * cp_shift * cx, ry, rz - plate * cp_shift * cz) if cp_shift else (rx, ry, rz)
        fx_s, fy_s, fz_s = fx_s + fx, fy_s + fy, fz_s + fz
        mx_s, my_s, mz_s = mx_s + ay * fz - az * fy, my_s + az * fx - ax * fz, mz_s + ax * fy - ay * fx
        if cm != 0.0:
            mcm = qa * speed * mc * cm
            mx_s, my_s, mz_s = mx_s + mcm * sx, my_s + mcm * sy, mz_s + mcm * sz
    return fx_s, fy_s, fz_s, mx_s, my_s, mz_s, wake_fac * cl_sum * (1.0 - pl_sum / STRIPS)


def _wings_loads_scalar(ws, cd0: float, cgx: float, cgy: float, cgz: float,
                        vbx: float, vby: float, vbz: float, ox: float, oy: float, oz: float, wing_deltas=None):
    """Single-state force and moment of all wings in ws, evaluating each front wing once for both its loads and its wake."""
    wings, behind, half_dist = ws
    n = len(wings)
    if n == 1:
        return _wing_eval(wings[0], cgx, cgy, cgz, vbx, vby, vbz, ox, oy, oz, cd0, 0.0, None if wing_deltas is None else wing_deltas[0])[:6]
    spd = math.sqrt(vbx * vbx + vby * vby + vbz * vbz)
    upstream = [[j for j in range(n) if wings[j][9] and -(behind[i][j][0] * vbx + behind[i][j][1] * vby + behind[i][j][2] * vbz) > spd * half_dist[i][j]]
                if (spd > 0.0 and wings[i][9]) else [] for i in range(n)]
    need_wake = {j for row in upstream for j in row}
    fx = fy = fz = mx = my = mz = 0.0
    wakes = [0.0] * n
    for i in range(n):
        if not upstream[i]:
            fxi, fyi, fzi, mxi, myi, mzi, wk = _wing_eval(wings[i], cgx, cgy, cgz, vbx, vby, vbz, ox, oy, oz, cd0, 0.0,
                                                          None if wing_deltas is None else wing_deltas[i])
            fx, fy, fz, mx, my, mz = fx + fxi, fy + fyi, fz + fzi, mx + mxi, my + myi, mz + mzi
            wakes[i] = wings[i][9] * wk
        elif i in need_wake:
            wakes[i] = wings[i][9] * _wing_eval(wings[i], cgx, cgy, cgz, vbx, vby, vbz, ox, oy, oz, cd0, 0.0, None)[6]
    for i in range(n):
        if upstream[i]:
            dw = wings[i][9] * sum(wakes[j] for j in upstream[i])
            fxi, fyi, fzi, mxi, myi, mzi, _ = _wing_eval(wings[i], cgx, cgy, cgz, vbx, vby, vbz, ox, oy, oz, cd0, dw,
                                                         None if wing_deltas is None else wing_deltas[i])
            fx, fy, fz, mx, my, mz = fx + fxi, fy + fyi, fz + fzi, mx + mxi, my + myi, mz + mzi
    return fx, fy, fz, mx, my, mz


def wing_loads(wing, cg, v_body, omega, cd0, downwash=0.0, strip_delta=None):
    """Force and moment about the CG from the wing, for the velocity of the CG through the air and the body rate.
    v_body, omega: [..., 3], for a batch of states. downwash: rad, [...] or a number, the angle that the wings ahead turn the airflow down by.
    strip_delta: optional (d_cl, d_cm, d_cd) arrays of shape (STRIPS,) from control-surface deflections.
    Also returns the downwash [...] of this wing on the wings behind it, without the part of the control surfaces."""
    w = _wing_set((_geom_key(wing),), (_foil_key(wing),))[0][0]
    cg3 = cg.tolist() if isinstance(cg, np.ndarray) else (float(cg[0]), float(cg[1]), float(cg[2]))
    vb, om, dw = np.asarray(v_body, float), np.asarray(omega, float), np.asarray(downwash, float)
    if vb.ndim == 1 and om.ndim == 1 and dw.ndim == 0:
        r = _wing_eval(w, *cg3, *vb.tolist(), *om.tolist(), float(cd0), float(dw), strip_delta)
        return np.array(r[:3]), np.array(r[3:6]), np.float64(r[6])
    b = np.broadcast_shapes(vb.shape[:-1], om.shape[:-1], dw.shape)
    arr = np.array([_wing_eval(w, *cg3, *v, *o, float(cd0), d, strip_delta) for v, o, d in zip(
        np.broadcast_to(vb, (*b, 3)).reshape(-1, 3).tolist(), np.broadcast_to(om, (*b, 3)).reshape(-1, 3).tolist(), np.broadcast_to(dw, b).reshape(-1).tolist())])
    return arr[:, :3].reshape(*b, 3), arr[:, 3:6].reshape(*b, 3), arr[:, 6].reshape(b)


def wings_loads(spec, cg, v_body, omega, wing_deltas=None):
    """Force and moment about the CG of all the wings, each with the downwash of the wings ahead of it in the airflow."""
    ws = _spec_wing_set(spec)
    cg3 = cg.tolist() if isinstance(cg, np.ndarray) else (float(cg[0]), float(cg[1]), float(cg[2]))
    vb, om = np.asarray(v_body, float), np.asarray(omega, float)
    if vb.ndim == 1 and om.ndim == 1:
        r = _wings_loads_scalar(ws, spec.cd0, *cg3, *vb.tolist(), *om.tolist(), wing_deltas)
        return np.array(r[:3]), np.array(r[3:6])
    b = np.broadcast_shapes(vb.shape[:-1], om.shape[:-1])
    arr = np.array([_wings_loads_scalar(ws, spec.cd0, *cg3, *v, *o, wing_deltas) for v, o in zip(
        np.broadcast_to(vb, (*b, 3)).reshape(-1, 3).tolist(), np.broadcast_to(om, (*b, 3)).reshape(-1, 3).tolist())])
    return arr[:, :3].reshape(*b, 3), arr[:, 3:6].reshape(*b, 3)


WASH_RADIUS = 0.75  # radius of the propeller wash / propeller radius: 0.71 far behind the propeller, 1 at it
WASH_ALIGN = math.cos(math.radians(15.0))  # a chord line more than this angle from the propeller axis: the blown wing is stalled


def wash_strips(spec, surface) -> list:
    """(strip, rotor) of the strips of a control surface that are in the wash of a propeller of a tailsitter. The pressure of the wash is the
    thrust / the disk area at each airspeed (momentum theory), so it adds to the pressure of the airspeed."""
    if spec.vtol is None or spec.vtol.kind != "tailsitter":
        return []
    w = spec.wings[surface.wing]
    chord, _, _, _, pos, _, _ = wing_geom(w)
    mask, out = surface_weights(w, surface.span_fraction, rudder=surface.kind == "rudder"), []
    for k in range(STRIPS):
        for i, r in enumerate(spec.rotors):
            axis, arm = np.asarray(r.axis, float), pos[k] - np.asarray(r.position, float)
            behind = -float(arm @ axis)
            radius = 0.5 * (r.prop_diameter or spec.prop_diameter)
            if mask[k] and float(chord @ axis) > WASH_ALIGN and behind > 0 and float(np.linalg.norm(arm + behind * axis)) < WASH_RADIUS * radius:
                out.append((k, i))  # both rotors of a coaxial pair: the thrust of the two goes through one disk
    return out


LONG_BODY = 4.0  # length / width of a body from which slender body theory applies. No normal multirotor frame is so long
FIN_SLOPE = 2.6  # 1/rad, lift slope of a fin with an aspect ratio of 2


def long_body(spec):
    """The constants of the moment of a long body and its fins for _loads_scalar, or None: axis of the body, rho * volume, 0.5 * rho * fin area * lift slope, fin position.
    A body that is not long gets a moment only when it has fins."""
    if spec.wings or spec.heli is not None or not spec.rotors:
        return None
    size = [float(x) for x in spec.body_size]
    k = max(range(3), key=size.__getitem__)
    if size[k] < LONG_BODY * max(size[:k] + size[k + 1:]) and not spec.fin_area:
        return None
    return (*(float(i == k) for i in range(3)), RHO * spec.air * size[0] * size[1] * size[2], 0.5 * RHO * spec.air * spec.fin_area * FIN_SLOPE,
            *([0.0] * 3 if spec.fin_position is None else map(float, spec.fin_position)))


def _long_body_loads(row, cgx, cgy, cgz, vx, vy, vz, ox, oy, oz):
    """Force and moment about the CG of a long body (slender body theory) and its fins.
    The body turns away from the airflow with q * volume * sin(2 * angle of attack) = rho * volume * (v . e) (v x e), e: its axis. This is the ideal value: a real body has a little less.
    The fins hold it: their force is in proportion to the airspeed along the body and to the airspeed across it at the fins, so they also damp the rotation."""
    ex, ey, ez, body, fin, px, py, pz = row
    along = body * (vx * ex + vy * ey + vz * ez)
    mx, my, mz = along * (vy * ez - vz * ey), along * (vz * ex - vx * ez), along * (vx * ey - vy * ex)
    if not fin:
        return 0.0, 0.0, 0.0, mx, my, mz
    rx, ry, rz = px - cgx, py - cgy, pz - cgz
    ux, uy, uz = vx + oy * rz - oz * ry, vy + oz * rx - ox * rz, vz + ox * ry - oy * rx
    axial = ux * ex + uy * ey + uz * ez
    f = -fin * abs(axial)
    fx, fy, fz = f * (ux - axial * ex), f * (uy - axial * ey), f * (uz - axial * ez)
    return fx, fy, fz, mx + ry * fz - rz * fy, my + rz * fx - rx * fz, mz + rx * fy - ry * fx


def rotor_table(vehicle):
    """Precomputed per-rotor constants that loads reads at each call. A plant that calls loads at each step passes it once made."""
    spec, p, props = vehicle.spec, vehicle.prop, getattr(vehicle, "props", None)
    has_pitch = props is not None and len(props) > 0 and hasattr(props[0], "pitch")
    return tuple((*map(float, r.position), *map(float, r.axis), d_kt := float(vehicle.derate[i]) * float(pr.k_t),
                  d_kt * 2.0 * math.pi / (ZERO_THRUST_ADVANCE * (float(pr.pitch) if has_pitch else float(spec.prop_pitch))),
                  float(r.spin) * float(pr.k_q), float(r.spin) * float(pr.rotor_inertia))
                 for i, r in enumerate(spec.rotors) for pr in (p if props is None else props[i],))


def _loads_scalar(spec, cgx: float, cgy: float, cgz: float, vbx: float, vby: float, vbz: float,
                  ox: float, oy: float, oz: float, rotor, rotor_accel, rotor_axes, wing_deltas, table, wing_set, body=None):
    """Single-state force and moment about the CG in plain floats. body: long_body(spec)."""
    fx, fy, fz, mx, my, mz = (0.0,) * 6 if body is None else _long_body_loads(body, cgx, cgy, cgz, vbx, vby, vbz, ox, oy, oz)
    has_wings = bool(spec.wings)
    if table:
        for i, (px, py, pz, ax, ay, az, d_kt, inflow_c, s_kq, s_jr) in enumerate(table):
            if rotor_axes is not None:
                ax, ay, az = rotor_axes[i]
            w = rotor[i]
            w2, rx, ry, rz = w * w, px - cgx, py - cgy, pz - cgz
            t = d_kt * w2
            if has_wings:
                axial = (vbx + oy * rz - oz * ry) * ax + (vby + oz * rx - ox * rz) * ay + (vbz + ox * ry - oy * rx) * az
                t = max(t - inflow_c * w * axial, 0.0)
            react = s_kq * w2 + (s_jr * rotor_accel[i] if rotor_accel is not None else 0.0)
            tx, ty, tz = t * ax, t * ay, t * az
            fx, fy, fz = fx + tx, fy + ty, fz + tz
            mx, my, mz = mx + ry * tz - rz * ty - react * ax, my + rz * tx - rx * tz - react * ay, mz + rx * ty - ry * tx - react * az
    if has_wings:
        wfx, wfy, wfz, wmx, wmy, wmz = _wings_loads_scalar(wing_set, spec.cd0, cgx, cgy, cgz, vbx, vby, vbz, ox, oy, oz, wing_deltas)
        dc = -0.5 * RHO * spec.body_drag_area * math.sqrt(vbx * vbx + vby * vby + vbz * vbz)
        fx, fy, fz, mx, my, mz = fx + wfx + dc * vbx, fy + wfy + dc * vby, fz + wfz + dc * vbz, mx + wmx, my + wmy, mz + wmz
    return fx, fy, fz, mx, my, mz


def loads(vehicle, cg, v_body, omega, rotor, rotor_accel=0.0, rotor_axes=None, wing_deltas=None, table=None):
    """Force and moment about the CG. rotor: speed of each rotor (rad/s). rotor_accel: its rate of change.
    v_body, omega [..., 3] and rotor [..., rotors]: for a batch of states.
    rotor_axes: optional [rotors, 3] current unit thrust directions (e.g. tilted rotors).
    wing_deltas: optional list of per-wing (d_cl, d_cm, d_cd) tuples from control surfaces.
    table: rotor_table(vehicle), when the caller has it."""
    spec = vehicle.spec
    vb, om, rot, ra = np.asarray(v_body, float), np.asarray(omega, float), np.asarray(rotor, float), np.asarray(rotor_accel, float)
    cg3 = cg.tolist() if isinstance(cg, np.ndarray) else (float(cg[0]), float(cg[1]), float(cg[2]))
    tbl = (rotor_table(vehicle) if table is None else table) if spec.rotors else None
    ws, body = _spec_wing_set(spec) if spec.wings else None, long_body(spec)
    axes_l = rotor_axes.tolist() if isinstance(rotor_axes, np.ndarray) else rotor_axes
    if vb.ndim == 1 and om.ndim == 1 and rot.ndim <= 1 and ra.ndim <= 1:
        r_l = rot.tolist() if tbl else None
        ra_l = (None if (ra.ndim == 0 and float(ra) == 0.0) else ([float(ra)] * len(tbl) if ra.ndim == 0 else ra.tolist())) if tbl else None
        r = _loads_scalar(spec, *cg3, *vb.tolist(), *om.tolist(), r_l, ra_l, axes_l, wing_deltas, tbl, ws, body)
        return np.array(r[:3]), np.array(r[3:6])
    b = np.broadcast_shapes(vb.shape[:-1], om.shape[:-1], *(rot.shape[:-1],) if tbl else (), *(ra.shape[:-1],) if (tbl and ra.ndim > 1) else ())
    n_r, vb_b = len(tbl) if tbl else 0, np.broadcast_to(vb, (*b, 3)).reshape(-1, 3).tolist()
    om_b = np.broadcast_to(om, (*b, 3)).reshape(-1, 3).tolist()
    r_b = np.broadcast_to(rot, (*b, n_r)).reshape(-1, n_r).tolist() if tbl else [None] * len(vb_b)
    ra_b = [None] * len(vb_b) if (not tbl or (ra.ndim == 0 and float(ra) == 0.0)) else np.broadcast_to(ra, (*b, n_r)).reshape(-1, n_r).tolist()
    arr = np.array([_loads_scalar(spec, *cg3, *v, *o, r, a, axes_l, wing_deltas, tbl, ws, body) for v, o, r, a in zip(vb_b, om_b, r_b, ra_b)])
    return arr[:, :3].reshape(*b, 3), arr[:, 3:6].reshape(*b, 3)
