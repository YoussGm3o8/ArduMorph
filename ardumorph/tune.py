"""Layer 2 optimizer: gradient tuning of the rate and angle loop of many axes at once.

Loss = tracking error and actuator jitter of the closed loop for an angle
step and return, a held torque step and gyro noise, plus penalties that hold the phase and
gain margins (paper Eq. 5).

The loop is linear in these scenarios, so the loss is computed from the
frequency response of the sampled loop (Parseval). It is exact, differentiable
and much faster than backpropagation through a rollout. test_tune.py checks it
against sim.rollout.

Margins use the loop broken at the mixer input with the angle loop closed.
That is what a SYSID mixer chirp (SID_AXIS 10 to 12) measures.
"""

import math
from dataclasses import dataclass, fields

import torch

from . import sim
from .physics import FLEX_HZ_M, accel_limits
from .sim import DT, Plant

PM_LIMIT, GM_LIMIT = 45.0, 6.0  # deg, dB: acceptance limits
PM_TARGET, GM_TARGET = 50.0, 7.0  # the optimizer aims above the limits
# Cross case: the gains of one mass case on the plant of the other mass case.
# The vehicle is in this state for a few seconds after a payload change, and at all times if the Lua script is off.
PM_CROSS_LIMIT, GM_CROSS_LIMIT = 25.0, 3.0
PM_CROSS_TARGET, GM_CROSS_TARGET = 30.0, 4.0
ANGLE_STEP = math.radians(20.0)
GUST = 0.3  # disturbance torque as a fraction of the hover authority
GYRO_NOISE = 0.03  # rad/s per sample on the raw gyro
W_ANGLE, W_RATE, W_JITTER, W_MARGIN = 1.0, 0.1, 500.0, 100.0
EXTRA_DELAY = DT  # robustness case: one more loop of delay
NOMINAL_DELAY = 0.002  # s: output latency of the flight controller and ESC
LEARNING_RATE = 0.1  # Adam, on the log of each parameter
STEPS = 4096  # scenario length in loop steps; long enough for slow integrators to settle
REF_STEPS = 800  # costs are means over 2 s

# rate P, I, D, FLTD, FLTE, angle P; 0 = fixed at 0.
# ArduCopter 4.7 documented ranges, but with lower limits of rate P, I, D extended:
# small airframes with high authority need gains below the documented minimum.
BOUNDS_RP = ((0.002, 0.5), (0.002, 2.0), (2e-5, 0.05), (5.0, 100.0), 0, (3.0, 12.0))
BOUNDS_YAW = ((0.02, 2.5), (0.002, 1.0), 0, 0, (1.0, 20.0), (3.0, 12.0))

# margins: log grid from 0.05 Hz to the Nyquist frequency
_w = 2 * math.pi * torch.logspace(math.log10(0.05), math.log10(0.999 / (2 * DT)), 384, dtype=torch.float64)
Z = torch.exp(1j * _w * DT).to(torch.complex64)
FREQ_HZ = (_w / (2 * math.pi)).float()
# cost: the FFT bins 0 to Nyquist of a STEPS-long signal. The loop has poles at z = 1, so the DC bin is moved off it.
_bins = torch.arange(STEPS // 2 + 1, dtype=torch.float64)
_bins[0] = 0.1
Z_FFT = torch.exp(2j * math.pi * _bins / STEPS).to(torch.complex128)
_BIN_WEIGHT = torch.full((STEPS // 2 + 1,), 2.0)
_BIN_WEIGHT[0] = _BIN_WEIGHT[-1] = 1.0  # DC and Nyquist have no mirror bin


def bounds(yaw):
    """Lower and upper bound tensors [B, 6]; a fixed parameter has lo = hi = 0."""
    table = lambda b: torch.tensor([(0.0, 0.0) if x == 0 else x for x in b], device=yaw.device)
    both = torch.where(yaw[:, None, None], table(BOUNDS_YAW), table(BOUNDS_RP))
    return both[..., 0], both[..., 1]


def decode(z, hi):
    """Optimizer variables (log of the parameter) to parameters; a fixed parameter stays 0."""
    return torch.where(hi > 0, torch.exp(z), 0.0)


def encode(params, lo, hi):
    return torch.where(hi > 0, torch.log(torch.maximum(torch.minimum(params, hi), lo).clamp(min=1e-9)), 0.0)


def margins(loop, soft=None):
    """Phase margin (deg), gain margin (dB) and closed-loop stability from the open-loop response [B, M].

    soft: temperature of a LogSumExp soft minimum over the crossings; None gives the exact minimum.
    """
    a, b = loop[:, :-1], loop[:, 1:]
    log_mag = torch.log(loop.abs().clamp(min=1e-12))
    la, lb = log_mag[:, :-1], log_mag[:, 1:]
    cross = la * lb < 0
    t = (la / (la - lb + 1e-12)).clamp(0, 1)
    at = a + t * (b - a)
    pm = torch.where(cross, torch.rad2deg(torch.angle(-at)).abs(), 180.0)

    cross = a.imag * b.imag < 0
    t = (a.imag / (a.imag - b.imag + 1e-12)).clamp(0, 1)
    real = a.real + t * (b.real - a.real)
    gm = torch.where(cross & (real < 0), (20 * torch.log10((-real).clamp(min=1e-9))).abs(), 60.0)

    if soft is None:
        pm, gm = pm.min(1).values, gm.min(1).values
    else:
        pm, gm = (-soft * torch.logsumexp(-x / soft, dim=1) for x in (pm, gm))

    # Nyquist: the loop has three integrators, so arg(1 + L) starts near -270 deg and must end at 0
    one = 1 + loop
    start = torch.angle(one[:, 0])
    start = torch.where(start > 0, start - 2 * math.pi, start)
    end = start + torch.angle(one[:, 1:] / one[:, :-1]).sum(1)
    return pm, gm, end.abs() < math.pi / 2


def robust_cases(p: Plant):
    """Each plant with: no bending mode, a soft mode, a stiff mode, extra delay. Shape [4B], case-major."""
    return Plant.cat([
        p,
        p.replace(flex_gain=torch.full_like(p.ka, sim.FLEX_GAIN)),
        p.replace(flex_gain=torch.full_like(p.ka, sim.FLEX_GAIN), flex_hz=2 * p.flex_hz),  # stiff frame
        p.replace(delay=p.delay + EXTRA_DELAY),
    ])


def worst_margins(p: Plant, params, robust: sim.Response, soft=None):
    """Margins over the robust cases. robust: plant response of robust_cases(p) on Z."""
    cases = len(robust.u_gyro) // len(p)
    loop = sim.loop_gain(Plant.cat([p] * cases), params.repeat(cases, 1), robust, Z.to(params.device))
    pm, gm, stable = (m.view(cases, len(p)) for m in margins(loop, soft))
    if soft is None:
        return pm.min(0).values, gm.min(0).values, stable.all(0)
    return -soft * torch.logsumexp(-pm / soft, 0), -soft * torch.logsumexp(-gm / soft, 0), stable.all(0)


def scenarios(p: Plant):
    """Angle step and return (through the input shaping) and a torque step held for 2.5 s (gust, CG offset). Returns shaped angle, shaped rate, disturbance, each [B, STEPS]."""
    t = torch.arange(STEPS, device=p.ka.device) * DT
    command = (ANGLE_STEP * ((t > 0.05) & (t < 1.0))).expand(len(p), -1)
    shaped_angle, shaped_rate = sim.shape(p, command)
    disturbance = (GUST * p.sat * p.ka)[:, None] * ((t > 0.05) & (t < 2.5))
    return shaped_angle, shaped_rate, disturbance


@dataclass
class Problem:
    """Everything about a batch of plants that does not depend on the tuned parameters.

    In forward flight the plant of an axis depends on the gains of the two other axes (coupled.py).
    The three responses are then functions of the parameters, and `stable` is the test of the three loops together.
    """

    plant: Plant
    robust: sim.Response  # robust cases on Z, for margins
    cross: sim.Response | None  # robust cases of the other mass case
    nominal: sim.Response  # nominal plant on Z_FFT, for the cost
    angle: torch.Tensor  # FFT of the scenario signals on Z_FFT
    rate: torch.Tensor
    gust: torch.Tensor
    stable: object = None  # function: parameters -> [B] bool
    together: int = 1  # plants in a row that are one flight condition: their parameters come from the same iteration


def _at(response, params):
    return response(params) if callable(response) else response


def problem(p: Plant, pair=None) -> Problem:
    """pair: [B] index of the plant of the same axis at the other mass case, or None for no cross-case limits."""
    with torch.no_grad():
        dev = p.ka.device
        fft = lambda x: torch.fft.rfft(x.double(), dim=1)
        robust = sim.plant_response(sim.discretize(robust_cases(p)), Z.to(dev))
        cross = None
        if pair is not None:
            cases = len(robust.u_gyro) // len(p)
            index = torch.cat([pair.to(dev) + k * len(p) for k in range(cases)])
            cross = sim.Response(*(getattr(robust, f.name)[index] for f in fields(sim.Response)))
        return Problem(p, robust, cross, sim.plant_response(sim.discretize(p), Z_FFT.to(dev)), *(fft(x) for x in scenarios(p)))


def performance(q: Problem, params):
    """Tracking and jitter cost per plant [B] (paper Eq. 5 without the margin terms)."""
    p, r = q.plant, _at(q.nominal, params)
    z = Z_FFT.to(params.device)
    pid, path, ang_p = sim.controller(p, params, z)
    closed = pid / (1 + pid * (r.u_gyro + path * ang_p * r.u_angle))  # command per unit of rate error at the PID input

    def signals(u, angle_in, rate_in, d, n):
        """Angle error, rate error and command step for a command u and the external inputs."""
        angle = r.u_angle * u + r.d_angle * d
        gyro = r.u_gyro * u + r.d_gyro * d + r.n_gyro * n
        angle_error = angle_in - angle
        return angle_error, path * (ang_p * angle_error + rate_in) - gyro, (1 - 1 / z) * u

    zero = torch.zeros((), device=params.device, dtype=torch.float64)
    doublet = signals(closed * path * (ang_p * q.angle + q.rate), q.angle, q.rate, zero, zero)
    gust = signals(-closed * (path * ang_p * r.d_angle + r.d_gyro) * q.gust, zero, zero, q.gust, zero)
    noise = signals(-closed * r.n_gyro, zero, zero, zero, 1.0)

    w = _BIN_WEIGHT.to(params.device)
    energy = lambda x: (w * (x.real**2 + x.imag**2)).sum(1)
    weights = (W_ANGLE / ANGLE_STEP**2, W_RATE * (sim.INPUT_TC / ANGLE_STEP) ** 2, W_JITTER)
    cost = 0.0
    for weight, a, b, c in zip(weights, doublet, gust, noise):
        transient = (energy(a) + energy(b)) / (STEPS * REF_STEPS)  # mean square over the reference time
        steady = 2 * GYRO_NOISE**2 * energy(c) / STEPS  # white noise in both scenarios
        cost = cost + weight * (transient + steady)
    return cost.float()


def initial_guess(p: Plant):
    """A stable start with integral action. A start with low integral gain converges to a worse result.

    Roll and pitch: the D term cancels the thrust lag. Crossover = 0.2 / remaining lag.
    The integrator corner and the angle P are 1/5 of the crossover.
    """
    fltd = torch.minimum(p.gyro_hz / 2, torch.full_like(p.ka, 100.0))
    dead = p.delay + 1.5 * DT + 1 / (2 * math.pi * p.gyro_hz)
    lag = torch.where(p.yaw, dead + p.tau_m, dead + 1 / (2 * math.pi * fltd))
    wc = 0.2 / lag
    kp = wc / p.ka
    return torch.stack([kp, kp * wc / 5, kp * p.tau_m, fltd, torch.full_like(kp, 10.0), wc / 5], dim=1)


@dataclass
class Tuned:
    params: torch.Tensor  # [B, 6] rate P, I, D, FLTD, FLTE, angle P
    pm: torch.Tensor  # deg, worst robust case
    gm: torch.Tensor  # dB, worst robust case
    pm_cross: torch.Tensor  # the same for the cross case; 180 / 60 when there is no pair
    gm_cross: torch.Tensor
    ok: torch.Tensor  # stable and inside all limits
    cost: torch.Tensor


def _evaluate(q: Problem, params, soft=None):
    """Margins of the own case and of the cross case, and the stability of both."""
    pm, gm, stable = worst_margins(q.plant, params, _at(q.robust, params), soft)
    if q.stable is not None:
        stable = q.stable(params) if soft is None else stable  # the soft margins do not use it
    if q.cross is None:
        return pm, gm, torch.full_like(pm, 180.0), torch.full_like(gm, 60.0), stable
    pm_c, gm_c, stable_c = worst_margins(q.plant, params, _at(q.cross, params), soft)
    return pm, gm, pm_c, gm_c, stable & stable_c if q.stable is None else stable


def _inside(pm, gm, pm_c, gm_c, stable):
    return stable & (pm >= PM_LIMIT) & (gm >= GM_LIMIT) & (pm_c >= PM_CROSS_LIMIT) & (gm_c >= GM_CROSS_LIMIT)


def check(p: Plant, params, pair=None, q: Problem | None = None) -> Tuned:
    """Exact margins and cost of given parameters. q: a prepared problem for p (coupled.Coupling.problem)."""
    with torch.no_grad():
        q = problem(p, pair) if q is None else q
        m = _evaluate(q, params)
        return Tuned(params, *m[:4], _inside(*m), performance(q, params))


def tune(p: Plant, init=None, iters=400, pair=None, q: Problem | None = None) -> Tuned:
    """Optimize every plant in the batch.

    init: [B, 6] start parameters, default initial_guess.
    pair: [B] index of the same axis at the other mass case; then the cross-case limits also apply.
    q: a prepared problem for p (coupled.Coupling.problem); pair is then not used.
    """
    q = problem(p, pair) if q is None else q
    lo, hi = bounds(p.yaw)
    z = encode(initial_guess(p) if init is None else init, lo, hi).requires_grad_()
    opt = torch.optim.Adam([z], lr=LEARNING_RATE)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, iters, eta_min=LEARNING_RATE / 20)
    z_lo, z_hi = encode(lo, lo, hi), encode(hi, lo, hi)
    short = lambda value, target: torch.relu((target - value) / target) ** 2

    best = None
    for it in range(iters + 1):
        params = decode(z, hi)
        cost = performance(q, params)
        pm, gm, pm_c, gm_c, _ = _evaluate(q, params, soft=2.0)
        penalty = short(pm, PM_TARGET) + short(gm, GM_TARGET) + short(pm_c, PM_CROSS_TARGET) + short(gm_c, GM_CROSS_TARGET)
        with torch.no_grad():
            m = _evaluate(q, params)
            now = Tuned(params.detach(), *m[:4], _inside(*m) & torch.isfinite(cost), cost.detach())
            if best is None:
                best = now
            else:  # inside the limits: the lowest cost. No point inside the limits yet: the newest point.
                group = lambda x: x.view(-1, q.together)
                now_ok, best_ok = group(now.ok).all(1), group(best.ok).all(1)
                lower = group(now.cost).sum(1) < group(best.cost).sum(1)
                better = ((now_ok & (~best_ok | lower)) | ~(now_ok | best_ok)).repeat_interleave(q.together)
                for f in fields(Tuned):
                    old, new = getattr(best, f.name), getattr(now, f.name)
                    setattr(best, f.name, torch.where(better.view(-1, *[1] * (old.dim() - 1)), new, old))
        if it == iters:
            break
        opt.zero_grad()
        (cost + W_MARGIN * penalty).sum().backward()
        opt.step()
        schedule.step()
        with torch.no_grad():  # keep the variables inside the bounds
            z.copy_(torch.maximum(torch.minimum(z, z_hi), z_lo))
    return best


def axis_plants(vehicle, case, delay=NOMINAL_DELAY) -> Plant:
    """Roll, pitch and yaw plants [3] of a physics.Vehicle at one physics.MassCase."""
    t = lambda x: torch.as_tensor(x, dtype=torch.float32).expand(3).clone()
    return Plant(
        ka=t(case.ka), tau_m=t(case.tau_m), tau_z=t([0.0, 0.0, case.tau_z]), delay=t(delay), sat=t(case.sat),
        gyro_hz=t(vehicle.gyro_filter_hz), notch_hz=t(case.hover_hz), fltt_hz=t(vehicle.target_filter_hz()),
        acc_max=t(accel_limits(case)), flex_hz=t(FLEX_HZ_M / vehicle.arm_length), flex_gain=t(0.0),
        yaw=torch.tensor([False, False, True]),
    )
