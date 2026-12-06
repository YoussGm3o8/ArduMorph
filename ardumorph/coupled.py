"""Three-axis loop model for forward flight.

A wing couples the roll, pitch and yaw loops, so one axis cannot be tuned alone.
This module gives, for each axis, the plant that its loop sees when the two other loops are closed:
the response that a one-axis SYSID chirp measures. tune.py then works on that plant as it does in hover.

The sampled single-axis plant of sim.py (motor lag, delay, filters, bending mode) stays as it is.
The rigid body ka / s of each axis is replaced by the 3 x 3 response of the flight.py linear model.
The change is a factor on the frequency response; it goes to 1 above the aerodynamic frequencies.
"""

import math
from dataclasses import dataclass, fields

import numpy as np
import torch

from . import sim, tune
from .flight import Trim, altitude_hold
from .physics import ACC_MAX_RANGE, Vehicle
from .sim import DT, Plant


def point_plants(vehicle: Vehicle, case, trim: Trim) -> Plant:
    """Roll, pitch and yaw plants [3] at a trim: authority, motor state, notch and headroom of that flight condition."""
    prop, f = vehicle.prop, vehicle.factors
    demand = trim.throttle * f[:, 3] + f[:, :3] @ trim.command
    omega = float(np.mean(prop.omega(prop.duty(demand))))
    room = (np.minimum(demand, 1 - demand)[:, None] / np.maximum(np.abs(f[:, :3]), 1e-9)).min(axis=0)
    ka = np.diag(trim.b[3:6, :3])
    base = tune.axis_plants(vehicle, case)
    t = lambda x: torch.as_tensor(np.asarray(x, dtype=np.float32)).expand(3).clone()
    return base.replace(
        ka=t(ka), sat=t(np.minimum(room, 1.0)),
        tau_m=t(vehicle.spec.tau_motor if vehicle.spec.tau_motor is not None else prop.tau(omega)),
        tau_z=t([0.0, 0.0, prop.rotor_inertia / (2 * prop.k_q * omega)]),
        # ESC telemetry: the notch is at the rotor frequency. Throttle notch (INS_HNTCH_MODE 1): the firmware moves it
        # with sqrt(throttle), so in an airflow it is not at the rotor frequency.
        notch_hz=t(omega / (2 * math.pi) if vehicle.spec.esc_telemetry
                   else vehicle.min.hover_hz * math.sqrt(max(trim.throttle, 1e-3) / vehicle.min.hover)),
        acc_max=t(np.minimum(0.5 * ka * room, ACC_MAX_RANGE)),
    )


@dataclass
class Coupled:
    """Responses of N flight conditions on a frequency grid, each [N, M, 3, 3]: row = rate or angle axis, column = input axis."""

    u_gyro: torch.Tensor  # mixer command -> filtered gyro
    u_angle: torch.Tensor  # mixer command -> angle
    d_gyro: torch.Tensor  # angular acceleration disturbance -> filtered gyro
    d_angle: torch.Tensor
    n_gyro: torch.Tensor  # [N, 3, M] gyro noise -> filtered gyro of the same axis

    def __getitem__(self, idx):
        return Coupled(*(getattr(self, f.name)[idx] for f in fields(self)))

    def to(self, device):
        return Coupled(*(getattr(self, f.name).to(device) for f in fields(self)))


def coupled(plant: Plant, trims: list, z) -> Coupled:
    """plant: [N * 3] point_plants of each trim (or a robust case of them), in trim order. z: [M] complex points."""
    n, m = len(trims), len(z)
    single = sim.plant_response(sim.discretize(plant), z)  # [N * 3, M] each
    ctype = single.u_gyro.dtype
    s = (torch.log(z.to(torch.complex128)) / DT)[:, None, None]  # the continuous frequency of each point
    a = torch.as_tensor(np.array([t.a for t in trims]), dtype=torch.complex128)[:, None]  # [N, 1, states, states]
    states = a.shape[-1]
    rhs = torch.zeros(n, 1, states, 6, dtype=torch.complex128)
    rhs[:, 0, :, :3] = torch.as_tensor(np.array([t.b[:, :3] for t in trims]))
    rhs[:, 0, 3:6, 3:] = torch.eye(3)  # disturbance: an angular acceleration on each axis
    rates = torch.linalg.solve(s * torch.eye(states) - a, rhs.expand(-1, m, -1, -1))[:, :, 3:6]  # [N, M, 3, 6]
    ka = torch.as_tensor(np.array([np.diag(t.b[3:6, :3]) for t in trims]))[:, None, None, :]
    factor_u = (rates[..., :3] * s / ka).to(ctype)  # 3 x 3 rigid body over ka / s of the input axis
    factor_d = (rates[..., 3:] * s).to(ctype)  # over 1 / s
    col = lambda x: x.view(n, 3, m).permute(0, 2, 1)[:, :, None, :]  # [N * 3, M] of the input axis -> [N, M, 1, 3]
    return Coupled(factor_u * col(single.u_gyro), factor_u * col(single.u_angle),
                   factor_d * col(single.d_gyro), factor_d * col(single.d_angle), single.n_gyro.view(n, 3, m))


def _controllers(plant: Plant, params, z, n, ctype):
    """PID [N, 3, M] and angle path gain [N, 3, M] of each axis."""
    pid, path, ang_p = sim.controller(plant, params, z)
    return pid.to(ctype).view(n, 3, -1), (path * ang_p).to(ctype).view(n, 3, -1)


def effective(c: Coupled, plant: Plant, params, z) -> sim.Response:
    """The plant of each axis with the two other loops closed: what a one-axis SYSID chirp measures.

    plant: [N * 3], gives the target filter of the controllers. params: [N * 3, 6]. Returns [N * 3, M] fields.
    """
    n = len(c.u_gyro)
    pid, gain = _controllers(plant, params, z, n, c.u_gyro.dtype)
    out = {f.name: [] for f in fields(sim.Response)}
    for i in range(3):
        o = [j for j in range(3) if j != i]
        k = pid[:, o].transpose(1, 2)  # [N, M, 2] controllers of the other axes
        # what the other controllers see: gyro + path * angle P * angle
        seen = lambda gyro, angle: gyro[:, :, o] + gain[:, o].transpose(1, 2)[..., None] * angle[:, :, o]  # [N, M, 2, 3]
        seen_u, seen_d = seen(c.u_gyro, c.u_angle), seen(c.d_gyro, c.d_angle)
        # the other loops: u_o = -K v_o and v_o = V u_o + (response to the input of axis i), so u_o = -(I + K V)^-1 K (that response)
        closed = torch.linalg.inv(torch.eye(2, dtype=k.dtype, device=k.device) + k[..., None] * seen_u[..., o]) * k[:, :, None, :]
        reduce = lambda direct, to_others, from_o: direct - torch.einsum("nmj,nmjk,nmk->nm", from_o, closed, to_others)
        for name, y, x in (("u_gyro", c.u_gyro, seen_u), ("u_angle", c.u_angle, seen_u), ("d_gyro", c.d_gyro, seen_d), ("d_angle", c.d_angle, seen_d)):
            source = c.u_gyro if "gyro" in name else c.u_angle  # response of this axis to the commands of the other axes
            out[name].append(reduce(y[:, :, i, i], x[..., i], source[:, :, i][..., o]))
        out["n_gyro"].append(c.n_gyro[:, i])
    return sim.Response(*(torch.stack(out[f.name], dim=1).flatten(0, 1) for f in fields(sim.Response)))


# Stability of the three closed loops together, by the Nyquist criterion for the determinant of (1 + loop matrix).
# The contour is a circle a little outside the unit circle, so the integrators of the loop are inside it.
_MARGIN = 1e-4  # a pole counts as unstable when it grows faster than _MARGIN / DT = 0.04 1/s
ZS = (1 + _MARGIN) * torch.exp(1j * torch.logspace(-7, math.log10(math.pi), 2400, dtype=torch.float64))


def unstable_poles(trims: list) -> torch.Tensor:
    """[N] number of poles of each linear model that grow faster than the margin of the contour."""
    return torch.tensor([int((np.linalg.eigvals(t.a).real > math.log1p(_MARGIN) / DT).sum()) for t in trims])


def stable(c: Coupled, plant: Plant, params, poles) -> torch.Tensor:
    """[N] bool. c: the coupled responses on ZS. poles: unstable_poles of the same trims."""
    n = len(c.u_gyro)
    pid, gain = _controllers(plant, params, ZS.to(params.device), n, c.u_gyro.dtype)
    seen = c.u_gyro + gain.transpose(1, 2)[..., None] * c.u_angle  # [N, M, 3, 3]
    det = torch.linalg.det(torch.eye(3, dtype=seen.dtype, device=seen.device) + seen * pid.transpose(1, 2)[:, :, None, :])
    turns = torch.angle(det[:, 1:] / det[:, :-1]).sum(1) / math.pi  # encirclements of 0: the lower half of the contour mirrors the upper half
    return (turns - poles.to(turns.device)).abs() < 0.25


class Coupling:
    """The tuning problem of one vehicle at N flight conditions, with the three loops of each condition coupled."""

    def __init__(self, vehicle: Vehicle, points: list, pair=None, hold=True):
        """points: (physics.MassCase, flight.Trim) of each condition. pair: [N] index of the condition with the other mass, or None.

        hold: the model has the altitude hold of the firmware (QHOVER, QLOITER). False: the throttle is fixed.
        """
        trims = [altitude_hold(vehicle, t) if hold else t for _, t in points]
        self.plant = Plant.cat([point_plants(vehicle, case, t) for case, t in points])  # [N * 3]
        cases = tune.robust_cases(self.plant)
        self.cases = len(cases) // len(self.plant)
        with torch.no_grad():
            self.robust = coupled(cases, trims * self.cases, tune.Z)
            self.nominal = coupled(self.plant, trims, tune.Z_FFT)
            self.contour = coupled(cases, trims * self.cases, ZS)  # stability is for each robust case
        self.poles = unstable_poles(trims)
        self.pair = None if pair is None else torch.as_tensor(pair)

    def _many(self, plant_like, params):
        return Plant.cat([plant_like] * self.cases), params.repeat(self.cases, 1)

    def _robust(self, params, index=None):
        c = self.robust if index is None else self.robust[torch.cat([index + k * len(self.poles) for k in range(self.cases)])]
        return effective(c, *self._many(self.plant, params), tune.Z)

    def _stable(self, params):
        n = len(self.poles)
        every = lambda index: torch.cat([index + k * n for k in range(self.cases)])
        check = lambda index: stable(self.contour[every(index)], *self._many(self.plant, params), self.poles[index].repeat(self.cases)).view(self.cases, n).all(0)
        ok = check(torch.arange(n))
        if self.pair is not None:  # the gains of each condition on the airframe at the other mass
            ok = ok & check(self.pair)
        return ok.repeat_interleave(3)

    def problem(self) -> tune.Problem:
        with torch.no_grad():
            signals = [torch.fft.rfft(x.double(), dim=1) for x in tune.scenarios(self.plant)]
        cross = None if self.pair is None else (lambda params: self._robust(params, self.pair))
        return tune.Problem(self.plant, self._robust, cross, lambda params: effective(self.nominal, self.plant, params, tune.Z_FFT),
                            *signals, stable=self._stable, together=3)
