"""Forward flight of a vehicle with a wing: level trim at an airspeed and the linear model about it.

States of the linear model: velocity of the CG (3, m/s), body rate (3, rad/s), roll and pitch angle (rad), in the spec frame.
Inputs: mixer roll, pitch, yaw command and throttle, as the firmware gives them to the motor mixer.
"""

from dataclasses import dataclass

import numpy as np

from . import aero
from .physics import G, Vehicle, mass_properties
from .spec import SpecError


STEP = 0.5  # m/s, airspeed step of the trim continuation


@dataclass
class Trim:
    airspeed: float
    payload: float
    roll: float  # rad, attitude of the spec frame
    pitch: float  # rad; negative = tilted forward
    throttle: float
    command: np.ndarray  # mixer roll, pitch, yaw
    a: np.ndarray  # [8, 8]
    b: np.ndarray  # [8, 4]


def _rotation(roll, pitch):
    """Spec frame to the level frame (north = flight direction)."""
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    return np.array([[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]])


class _Body:
    def __init__(self, vehicle: Vehicle, payload: float):
        self.vehicle = vehicle
        self.mass, self.cg, self.inertia = mass_properties(vehicle.spec, payload)

    def demand(self, u):
        """Thrust demand of each motor for the mixer inputs u = roll, pitch, yaw, throttle."""
        f = self.vehicle.factors
        return u[3] * f[:, 3] + f[:, :3] @ u[:3]

    def derivative(self, x, u):
        """d/dt of the state x for the inputs u. The rotors are at their steady speed."""
        v, omega, roll, pitch = x[:3], x[3:6], x[6], x[7]
        prop = self.vehicle.prop
        rotor = prop.omega(prop.duty(self.demand(u)))
        force, moment = aero.loads(self.vehicle, self.cg, v, omega, rotor)
        gravity = _rotation(roll, pitch).T @ [0.0, 0.0, G]
        v_dot = force / self.mass + gravity - np.cross(omega, v)
        omega_dot = np.linalg.solve(self.inertia, moment - np.cross(omega, self.inertia @ omega))
        p, q, r = omega
        roll_dot = p + (q * np.sin(roll) + r * np.cos(roll)) * np.tan(pitch)
        pitch_dot = q * np.cos(roll) - r * np.sin(roll)
        return np.concatenate([v_dot, omega_dot, [roll_dot, pitch_dot]])


def _jacobian(f, x, step):
    cols = []
    for i in range(len(x)):
        d = np.zeros(len(x))
        d[i] = step[i] if np.ndim(step) else step
        cols.append((f(x + d) - f(x - d)) / (2 * d[i]))
    return np.array(cols).T


def trim(vehicle: Vehicle, airspeed: float, payload: float = 0.0, start: Trim | None = None) -> Trim:
    """Level flight with no turn at an airspeed (m/s). start: a trim at a near airspeed, as the first estimate."""
    body = _Body(vehicle, payload)
    case = vehicle.at_payload(payload / max(vehicle.spec.mass_max - vehicle.spec.mass_min, 1e-9))

    def state(z):  # z = roll, pitch, throttle, mixer roll, pitch, yaw
        v = _rotation(z[0], z[1]).T @ [airspeed, 0.0, 0.0]
        return np.concatenate([v, np.zeros(3), z[:2]]), np.array([z[3], z[4], z[5], z[2]])

    residual = lambda z: body.derivative(*state(z))[:6]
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
            z = z + scale * change
        return None

    # The trim has two branches: wing in stall (low airspeed) and wing in attached flow. Near the stall airspeed one of them ends.
    hover = np.array([0.0, 0.0, case.hover, 0.0, 0.0, 0.0])
    starts = [hover] if start is None else [np.array([start.roll, start.pitch, start.throttle, *start.command])]
    starts += [np.array([0.0, -vehicle.spec.wing.incidence + angle, case.hover, 0.0, 0.0, 0.0]) for angle in np.radians([4.0, 10.0])] + [hover]
    for z in map(solve, starts):
        if z is not None:
            break
    else:
        raise SpecError(f"no level trim at {airspeed:.1f} m/s: the motors cannot give the necessary thrust and pitching moment. "
                        "Possible causes: the propeller pitch is too low for this airspeed, or the wing is too far from the centre of gravity. "
                        "A lower wing.cruise_ms can also correct this")
    x, u = state(z)
    demand = body.demand(u)
    if demand.min() < 0 or demand.max() > 1:
        raise SpecError(f"level flight at {airspeed:.1f} m/s needs a motor thrust demand of {demand.min():.2f} to {demand.max():.2f}; the range is 0 to 1")
    a = _jacobian(lambda s: body.derivative(s, u), x, np.array([0.05] * 3 + [0.01] * 3 + [1e-3] * 2))
    b = _jacobian(lambda w: body.derivative(x, w), u, 1e-3)
    return Trim(airspeed, payload, z[0], z[1], z[2], z[3:6], a, b)


def scan(vehicle: Vehicle, payload: float, cruise: float, steps: int) -> list[Trim]:
    """steps + 1 trims from hover to the cruise airspeed in equal steps. Each trim starts from the one before it."""
    out = []
    for k in range(steps + 1):
        out.append(trim(vehicle, cruise * k / steps, payload, out[-1] if out else None))
    return out


def schedule(vehicle: Vehicle, payload: float, points: int = 6, cruise: float | None = None) -> list[Trim]:
    """`points` trims from hover to the cruise airspeed (default wing.cruise_ms), in equal steps."""
    cruise = vehicle.spec.wing.cruise if cruise is None else cruise
    fine = int(np.ceil(cruise / (STEP * (points - 1))))  # small airspeed steps between the points: the trim follows one branch through the stall
    return scan(vehicle, payload, cruise, (points - 1) * fine)[::fine]


def roll_rate(vehicle: Vehicle, t: Trim) -> float:
    """Largest steady rate (rad/s) of a roll about the wing chord with no other rotation, inside the motor headroom at the trim.

    This is the bank rate of fixed-wing flight. The wing damps this rotation, and rotors in one plane give
    little torque about their thrust axis.
    """
    f = vehicle.factors
    demand = t.throttle * f[:, 3] + f[:, :3] @ t.command
    room = (np.minimum(demand, 1 - demand)[:, None] / np.maximum(np.abs(f[:, :3]), 1e-9)).min(axis=0)
    chord, _ = aero.wing_axes(vehicle.spec.wing)
    command = np.linalg.solve(t.b[3:6, :3], -t.a[3:6, 3:6] @ chord)  # mixer command for 1 rad/s
    return float((room / np.maximum(np.abs(command), 1e-12)).min())


def rate_response(t: Trim, freq_hz):
    """[M, 3, 3] response from the mixer roll, pitch, yaw command to the body rates, without motor lag."""
    s = 2j * np.pi * np.asarray(freq_hz)
    eye = np.eye(8)
    return np.array([np.linalg.solve(si * eye - t.a, t.b[:, :3])[3:6] for si in s])
