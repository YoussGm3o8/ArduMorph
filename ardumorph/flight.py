"""Forward flight of a vehicle with a wing: level trim at an airspeed and the linear model about it.

States of the linear model: velocity of the CG (3, m/s), body rate (3, rad/s), roll and pitch angle (rad), in the spec frame.
Inputs: mixer roll, pitch, yaw command and throttle, as the firmware gives them to the motor mixer.
"""

from dataclasses import dataclass, replace

import numpy as np

from . import aero
from .physics import G, Vehicle, headroom, mass_properties, rotor_omegas, rotor_taus, vertical_gains
from .spec import SpecError, wing_axes


STEP = 0.5  # m/s, airspeed step of the trim continuation

# Altitude hold of the firmware (AC_PosControl, vertical axis) in QHOVER and QLOITER. ArduPlane 4.7 defaults; overridden when Q_P_D_POS_P/VEL_P are exported.
POS_P = 1.0  # 1/s, Q_P_D_POS_P
VEL_P = 5.0  # 1/s, Q_P_D_VEL_P
VEL_FILTER_HZ = 5.0  # low-pass on the speed error
ACC_FILTER_HZ = 10.0  # Q_P_D_ACC_FLTE
THROTTLE_FILTER_HZ = 2.0  # low-pass on the throttle to the mixer


@dataclass
class Trim:
    airspeed: float
    payload: float
    roll: float  # rad, attitude of the spec frame
    pitch: float  # rad; negative = tilted forward
    throttle: float
    command: np.ndarray  # mixer roll, pitch, yaw
    a: np.ndarray  # [8, 8]; [14, 14] from altitude_hold
    b: np.ndarray  # [8, 4]


def _rotation(roll, pitch):
    """Spec frame to the level frame (north = flight direction). Z-X-Y Euler: no singularity at pitch = -90 deg. [..., 3, 3]"""
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    zero = np.zeros_like(cr)
    return np.stack([np.stack(row, -1) for row in ([cp, zero, sp], [sr * sp, cr, -sr * cp], [-cr * sp, sr, cr * cp])], -2)


class _Body:
    def __init__(self, vehicle: Vehicle, payload: float):
        self.vehicle = vehicle
        self.mass, self.cg, self.inertia = mass_properties(vehicle.spec, payload)

    def demand(self, u):
        """Thrust demand of each motor for the mixer inputs u = roll, pitch, yaw, throttle [..., 4]."""
        factors = self.vehicle.factors
        return u[..., 3:] * factors[:, 3] + u[..., :3] @ factors[:, :3].T

    def derivative(self, x, u):
        """d/dt of the state x [..., 8] for the inputs u [..., 4]. The rotors are at their steady speed."""
        batch = np.broadcast_shapes(np.shape(x)[:-1], np.shape(u)[:-1])
        x, u = np.broadcast_to(x, (*batch, 8)), np.broadcast_to(u, (*batch, 4))
        v, omega, roll, pitch = x[..., :3], x[..., 3:6], x[..., 6], x[..., 7]
        rotor = rotor_omegas(self.vehicle, self.demand(u))
        force, moment = aero.loads(self.vehicle, self.cg, v, omega, rotor)
        gravity = G * _rotation(roll, pitch)[..., 2, :]
        v_dot = force / self.mass + gravity - aero.cross(omega, v)
        omega_dot = np.linalg.solve(self.inertia, (moment - aero.cross(omega, omega @ self.inertia.T))[..., None])[..., 0]
        p, q, r = omega[..., 0], omega[..., 1], omega[..., 2]
        roll_dot = np.cos(pitch) * p + np.sin(pitch) * r
        pitch_dot = q - np.tan(roll) * (-np.sin(pitch) * p + np.cos(pitch) * r)
        return np.concatenate([v_dot, omega_dot, roll_dot[..., None], pitch_dot[..., None]], -1)


def _jacobian(f, x, step):
    """Central differences. f takes a batch of points [..., len(x)]: all points in one call."""
    d = np.diag(np.broadcast_to(step, x.shape).astype(float))
    out = f(np.concatenate([x + d, x - d]))
    return ((out[:len(x)] - out[len(x):]) / (2 * np.diag(d))[:, None]).T


def trim(vehicle: Vehicle, airspeed: float, payload: float = 0.0, start: Trim | None = None) -> Trim:
    """Level flight with no turn at an airspeed (m/s). start: a trim at a near airspeed, as the first estimate."""
    body = _Body(vehicle, payload)
    case = vehicle.at_payload(payload / max(vehicle.spec.mass_max - vehicle.spec.mass_min, 1e-9))

    def state(z):  # z = roll, pitch, throttle, mixer roll, pitch, yaw
        v = airspeed * _rotation(z[..., 0], z[..., 1])[..., 0, :]
        return np.concatenate([v, np.zeros_like(v), z[..., :2]], -1), z[..., [3, 4, 5, 2]]

    residual = lambda z: body.derivative(*state(z))[..., :6]
    size = lambda q: float(np.abs(residual(q)).max())

    def solve(z):
        for _ in range(200):
            now = size(z)
            if now < 1e-8:
                return z
            change = np.linalg.lstsq(_jacobian(residual, z, 1e-6), -residual(z), rcond=None)[0]
            scale = min(1.0, 0.2 / np.abs(change).max())
            while scale > 1e-5 and size(z + scale * change) >= now:  # the lift curve is steep at the stall: shorten the Newton step
                scale /= 2
            if scale <= 1e-5:  # no shorter step lowers the residual: this start does not converge
                return None
            z = z + scale * change
        return None

    # The trim has two branches: wing in stall (low airspeed) and wing in attached flow. Near the stall airspeed one of them ends.
    hover = np.array([0.0, 0.0, case.hover, 0.0, 0.0, 0.0])
    starts = [hover] if start is None else [np.array([start.roll, start.pitch, start.throttle, *start.command])]
    throttles = [case.hover] if start is None else [case.hover, start.throttle]
    starts += [np.array([0.0, -vehicle.spec.incidence + angle, throttle, 0.0, 0.0, 0.0])
               for throttle in throttles for angle in np.radians([4.0, 10.0, 7.0, 13.0, 1.0])] + [hover]
    for z in map(solve, starts):
        if z is not None:
            break
    else:
        raise SpecError(f"no level trim at {airspeed:.1f} m/s: the motors cannot give the necessary thrust and pitching moment. "
                        "Possible causes: the propeller pitch is too low for this airspeed, or the wing is too far from the centre of gravity. "
                        "A lower cruise airspeed can also correct this")
    x, u = state(z)
    demand = body.demand(u)
    if demand.min() < 0 or demand.max() > 1:
        raise SpecError(f"level flight at {airspeed:.1f} m/s needs a motor thrust demand of {demand.min():.2f} to {demand.max():.2f}; the range is 0 to 1")
    a = _jacobian(lambda s: body.derivative(s, u), x, np.array([0.05] * 3 + [0.01] * 3 + [1e-3] * 2))
    b = _jacobian(lambda w: body.derivative(x, w), u, 1e-3)
    return Trim(airspeed, payload, z[0], z[1], z[2], z[3:6], a, b)


def altitude_hold(vehicle: Vehicle, t: Trim, pos_p: float = POS_P, vel_p: float = VEL_P) -> Trim:
    """The trim with the altitude hold of the firmware closed. Without it the throttle is fixed, and a climb or sink
    motion that the firmware holds looks unstable.

    Added states: altitude loss (m), filtered speed error, filtered acceleration error, integrator, filtered throttle,
    throttle after the motor lag. The throttle column of b is zero.
    """
    spec = vehicle.spec
    case = vehicle.at_payload(t.payload / max(spec.mass_max - spec.mass_min, 1e-9))
    _, kp, ki = vertical_gains(case.hover)
    omegas = rotor_omegas(vehicle, vehicle.demand(t.command, t.throttle))
    tau = float(np.mean(rotor_taus(vehicle, omegas)))
    up = np.cos(t.roll) * np.cos(t.pitch)
    boost = np.clip(10 * up, 0, 1) / max(up, 0.1)  # angle boost: the firmware divides the throttle by the cosine of the target tilt, and lowers it from 84 deg
    x = np.concatenate([_rotation(t.roll, t.pitch).T @ [t.airspeed, 0.0, 0.0], np.zeros(3), [t.roll, t.pitch]])
    sink = _jacobian(lambda s: (_rotation(s[..., 6], s[..., 7]) @ s[..., :3, None])[..., 0], x, 1e-4)[2]  # sink rate (m/s) for each state
    wv, wa, wt = (2 * np.pi * hz for hz in (VEL_FILTER_HZ, ACC_FILTER_HZ, THROTTLE_FILTER_HZ))
    h, ev, ea, integ, tf, thr = range(8, 14)
    a = np.zeros((14, 14))
    a[:8, :8], a[:8, thr] = t.a, t.b[:, 3]
    a[h, :8] = sink
    a[ev, :8], a[ev, h], a[ev, ev] = wv * sink, wv * pos_p, -wv  # speed error: the target is a climb at pos_p * altitude loss
    a[ea] = wa * sink @ a[:8]  # acceleration error: target vel_p * speed error, plus the sink acceleration
    a[ea, ev], a[ea, ea] = wa * vel_p, -wa
    a[integ, ea] = ki
    a[tf, ea], a[tf, integ], a[tf, tf] = wt * boost * kp, wt * boost, -wt
    a[thr, tf], a[thr, thr] = 1 / tau, -1 / tau
    b = np.zeros((14, 4))
    b[:8, :3] = t.b[:, :3]
    b[ea, :3] = wa * sink @ t.b[:, :3]  # the accelerometer shows the force of a mixer command at once
    return replace(t, a=a, b=b)


def scan(vehicle: Vehicle, payload: float, cruise: float, steps: int) -> list[Trim]:
    """steps + 1 trims from hover to the cruise airspeed in equal steps. Each trim starts from the one before it."""
    out = []
    for k in range(steps + 1):
        out.append(trim(vehicle, cruise * k / steps, payload, out[-1] if out else None))
    return out


def mass_scans(vehicle: Vehicle) -> dict:
    """The trim scans that the gain schedule comes from: {"minimum mass": [Trim, ...], "maximum mass": [...]}, in STEP airspeed steps.

    The heavy vehicle goes to an airspeed higher by sqrt(mass ratio): the wing then has the same angle of attack at each step.
    """
    spec = vehicle.spec
    steps = int(np.ceil(spec.cruise / STEP))
    cases = (("minimum mass", 0.0), ("maximum mass", spec.mass_max - spec.mass_min))
    return {name: scan(vehicle, payload, spec.cruise * np.sqrt((spec.mass_min + payload) / spec.mass_min), steps) for name, payload in cases}


def schedule(vehicle: Vehicle, payload: float, points: int = 6, cruise: float | None = None) -> list[Trim]:
    """`points` trims from hover to the cruise airspeed (default cruise_ms), in equal steps."""
    cruise = vehicle.spec.cruise if cruise is None else cruise
    fine = int(np.ceil(cruise / (STEP * (points - 1))))  # small airspeed steps between the points: the trim follows one branch through the stall
    return scan(vehicle, payload, cruise, (points - 1) * fine)[::fine]


def side_limit(vehicle: Vehicle) -> float | None:
    """m: a CG at this distance from the centre line takes all the roll control of a motors-only tailsitter in cruise. There the roll is
    about the propeller axes, and only the torque of the propellers controls it. None: another vehicle."""
    spec = vehicle.spec
    if not (spec.wings and spec.rotors and spec.vtol is None and not spec.surfaces and spec.cruise):
        return None
    out = []
    for case, payload in ((vehicle.min, 0.0), (vehicle.max, spec.mass_max - spec.mass_min)):
        t = trim(vehicle, spec.cruise, payload)
        free = headroom(vehicle.factors, vehicle.demand(t.command, t.throttle))[2]  # the pitch trim takes a part of the thrust of some motors
        out.append(abs(float(t.b[5, 2])) * case.inertia[2] * free / (case.mass * G))
    return float(min(out))


def roll_rate(vehicle: Vehicle, t: Trim) -> float:
    """Largest steady rate (rad/s) of a roll about the chord of the reference wing (the first wing) with no other rotation, inside the motor headroom at the trim.

    This is the bank rate of fixed-wing flight. The wing damps this rotation, and rotors in one plane give
    little torque about their thrust axis.
    """
    room = headroom(vehicle.factors, vehicle.demand(t.command, t.throttle))
    chord, _ = wing_axes(vehicle.spec.wings[0])
    command = np.linalg.solve(t.b[3:6, :3], -t.a[3:6, 3:6] @ chord)  # mixer command for 1 rad/s
    return float((room / np.maximum(np.abs(command), 1e-12)).min())


def rate_response(t: Trim, freq_hz):
    """[M, 3, 3] response from the mixer roll, pitch, yaw command to the body rates, without motor lag."""
    s = 2j * np.pi * np.asarray(freq_hz)
    eye = np.eye(len(t.a))
    return np.array([np.linalg.solve(si * eye - t.a, t.b[:, :3])[3:6] for si in s])
