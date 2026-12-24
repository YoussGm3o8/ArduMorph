"""Power, range and endurance in level flight, and the climb rate at full throttle.

A rotor in forward flight: induced power with the inflow of Glauert, blade profile power, and the power that pulls the drag. The split of
the hover power is that of aero.rotor_drag, so at zero speed the power is the hover power. A wing: the drag of aero.level_drag and the
propeller of the plants.
"""

import math
from dataclasses import dataclass, replace

import numpy as np

from . import aero, export
from .physics import RHO, USABLE, G, MassCase, Vehicle, at_site, battery_capacity, hover_minutes, pack_ends

INDUCED = 1.15  # induced power over that of an ideal disc, as in aero.rotor_drag
INFLOW_GAIN = 0.7  # share of the ideal decrease of the induced power in forward flight. A fit to the published hover time and flight time or distance at a
# stated speed of 7 DJI drones (Mini 3 Pro, Mavic 2 Pro, 3, 3 Pro and 3E, Matrice 4E, Inspire 3; 11 values, RMS error 10 %). The ideal inflow (1.0) gives 16 %.
PROP_EFFICIENCY_MAX = 0.80  # a propeller of a plant with a given thrust only (vtol.cruise_motor_thrust_n) must not give more power than it takes
SPEEDS = 60


@dataclass
class Cruise:
    speed: np.ndarray  # m/s
    minutes: np.ndarray  # flight time at this speed on the usable part of the pack
    current: np.ndarray  # A from the battery, mean over the pack

    @property
    def km(self):
        return self.speed * self.minutes * 0.06

    @property
    def range_index(self) -> int:
        return int(np.argmax(self.km))

    @property
    def endurance_index(self) -> int:
        return int(np.argmax(self.minutes))


def _electric(torque, omega, prop):
    """W from the battery for a shaft torque (N m) at omega (rad/s)."""
    amps = torque * prop.kv + prop.no_load_current
    return (omega / prop.kv + amps * prop.resistance) * amps


def _rotor_power(vehicle: Vehicle, case: MassCase, v: float) -> float:
    """W from the battery of all the lift rotors in level flight at v m/s."""
    spec = vehicle.spec
    plist = [vehicle.prop] * len(spec.rotors) if vehicle.props is None else vehicle.props
    lean, thrust = export.level_trim(vehicle, case, v)
    share = np.array([d * float(p.thrust(x)) for d, p, x in zip(vehicle.derate, plist, case.demand)])
    lift = sum(s * -r.axis[2] for s, r in zip(share, spec.rotors))
    total = 0.0
    for rotor, prop, derate, part in zip(spec.rotors, plist, vehicle.derate, share / lift):
        t = part * thrust / derate
        disc = 2 * RHO * spec.air * math.pi * (0.5 * (rotor.prop_diameter or spec.prop_diameter)) ** 2
        axial, edge = v * math.sin(lean), v * math.cos(lean)
        half = math.pi * axial / (aero.ZERO_THRUST_ADVANCE * (prop.pitch or spec.prop_pitch))
        omega = half + math.sqrt(half**2 + t / prop.k_t)
        hover = math.sqrt(t / disc)
        # the rotors of a coaxial pair share the air of one disc: the forward speed helps them as one rotor with the thrust of the two
        load = t * sum(bool(np.linalg.norm(rotor.position[:2] - other.position[:2]) < 0.25 * (rotor.prop_diameter or spec.prop_diameter)) for other in spec.rotors)
        still = flow = math.sqrt(load / disc)
        for _ in range(50):  # Glauert: v_i = T / (2 rho A |V + v_i|), damped
            flow = 0.5 * (flow + load / (disc * math.hypot(edge, axial + flow)))
        induced = hover * (1 + INFLOW_GAIN * (flow / still - 1))
        profile = max(prop.k_q - INDUCED * prop.k_t * math.sqrt(prop.k_t / disc), 0.0) * omega**3
        tip = omega * 0.5 * (rotor.prop_diameter or spec.prop_diameter)
        total += _electric((INDUCED * t * induced + t * axial + profile * (1 + (edge / tip) ** 2)) / omega, omega, prop)
    return total + spec.avionics_power * (not spec.avionics_energy)


def _forward_motors(vehicle: Vehicle) -> list[tuple]:
    """(Propulsion, sine of the angle to the wing chord, static thrust in N) of each motor that pushes forward. A cruise motor with a given thrust
    is a lift motor of another size: the torque and the currents change with the thrust, at the same speed."""
    out = []
    for prop, derate, sine, given in aero._forward_motors(vehicle):
        thrust = float(derate * prop.k_t * prop.omega(1.0) ** 2)
        if given is not None:
            size, thrust = given * vehicle.spec.air / thrust, given * vehicle.spec.air
            prop = replace(prop, k_q=prop.k_q * size, no_load_current=prop.no_load_current * size, resistance=prop.resistance / size)
        if sine > 1e-6:
            out.append((prop, sine, thrust))
    return out


def _wing_power(vehicle: Vehicle, case: MassCase, v: float) -> float:
    """W from the battery of the forward motors in level flight on the wing at v m/s. inf: not enough thrust."""
    motors = _forward_motors(vehicle)
    drag, static = aero.level_drag(vehicle.spec, case.mass * G, v), [t for *_, t in motors]
    total = 0.0
    for (prop, sine, t0), part in zip(motors, np.array(static) / sum(static)):
        t, axial = part * drag / sine, v * sine
        k_t = t0 / float(prop.omega(1.0)) ** 2
        half = math.pi * axial / (aero.ZERO_THRUST_ADVANCE * (prop.pitch or vehicle.spec.prop_pitch))
        omega = half + math.sqrt(half**2 + t / k_t)
        torque = max(float(aero.inflow_torque(prop.k_q, omega, axial, prop.pitch or vehicle.spec.prop_pitch)), t * axial / (PROP_EFFICIENCY_MAX * omega))
        amps = torque * prop.kv + prop.no_load_current
        if omega / prop.kv + amps * prop.resistance > prop.volts:
            return math.inf
        total += _electric(torque, omega, prop)
    return total + vehicle.spec.avionics_power * (not vehicle.spec.avionics_energy)


def cruise(vehicle: Vehicle, case: MassCase) -> Cruise | None:
    """Level flight from hover (or the stall speed) to the top speed, in true airspeed. None: a helicopter, or a plane without motor data."""
    vehicle = at_site(vehicle)
    spec = vehicle.spec
    case = vehicle.min if case.mass <= spec.mass_min + 1e-9 else vehicle.max
    volts = 0.5 * spec.cells * (spec.cell_v_max + spec.cell_v_min)
    if spec.heli is not None:
        return None
    if spec.wings:
        top = aero.max_level_speed(vehicle)
        if not top or not _forward_motors(vehicle):
            return None
        slowest = max(1.2 * aero.stall_speed(spec, case.mass), spec.airspeed_min or 0.0)
        speed = np.linspace(min(slowest, top), top, SPEEDS) / math.sqrt(spec.air)  # the two limits are for sea level
        power = np.array([_wing_power(vehicle, case, float(v)) for v in speed])
        speed, power = speed[np.isfinite(power)], power[np.isfinite(power)]
        if not len(speed):
            return None
        minutes = 60 * USABLE * battery_capacity(spec) * volts / power
    else:
        top = export.level_speed(vehicle, case, min(export.ANGLE_MAX_DEFAULT, export.lean_limit(case)))
        speed = np.linspace(0.0, top, SPEEDS)
        power = np.array([_rotor_power(vehicle, case, float(v)) for v in speed])
        minutes = hover_minutes(vehicle, case) * power[0] / power
    return Cruise(speed, minutes, 60 * USABLE * battery_capacity(spec) / minutes)


def climb_rate(vehicle: Vehicle, case: MassCase) -> float | None:
    """m/s, the steady vertical climb of a multirotor at full throttle, or the climb of a plane at its best speed. None: no motor data."""
    vehicle = at_site(vehicle)
    spec = vehicle.spec
    case = vehicle.min if case.mass <= spec.mass_min + 1e-9 else vehicle.max
    weight = case.mass * G
    if spec.heli is not None:
        return None
    if spec.wings:
        motors = _forward_motors(vehicle)
        if not motors:
            return None
        full = lambda v: sum(max(t0 * (1 - v * sine / (aero.ZERO_THRUST_ADVANCE * (p.pitch or spec.prop_pitch) * float(p.omega(1.0)) / (2 * math.pi))), 0.0) * sine
                             for p, sine, t0 in motors)
        speeds = np.linspace(1.15 * aero.stall_speed(spec, case.mass) / math.sqrt(spec.air), 60.0, 200)
        best = max(v * min((full(v) - aero.level_drag(spec, weight, v)) / weight, 1.0) for v in speeds)  # not faster than straight up
        return best if best > 0 else None
    plist = [vehicle.prop] * len(spec.rotors) if vehicle.props is None else vehicle.props
    static, zero = pack_ends(vehicle, case).twr_full * weight, min(aero.ZERO_THRUST_ADVANCE * (p.pitch or spec.prop_pitch) * float(p.omega(1.0)) / (2 * math.pi) for p in plist)
    area = float(spec.body_size[0] * spec.body_size[1])
    lo, hi = 0.0, zero
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if static * (1 - mid / zero) > weight + 0.5 * RHO * spec.air * area * mid**2 else (lo, mid)
    return lo
