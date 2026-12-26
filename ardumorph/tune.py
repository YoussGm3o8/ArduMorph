"""Layer 2 optimizer: gradient tuning of the rate and angle loop of many axes at once.

Loss = tracking error and actuator jitter of the closed loop for an angle
step and return, a held torque step and gyro noise, plus penalties that hold the phase and
gain margins (paper Eq. 5).

The loop is linear in these scenarios, so the loss is computed from the
frequency response of the sampled loop (Parseval). It is exact, differentiable
and much faster than backpropagation through a rollout. test_tune.py checks it
against sim.rollout.

The gradient is by hand in numpy: _step for uncoupled loops (multirotors), coupled.Coupling._step for a vehicle with a wing.
The tests check the two against PyTorch. PyTorch gives the gradient in the training on a GPU.
The loss formulas are the same code for the two libraries.

Margins use the loop broken at the mixer input with the angle loop closed.
That is what a SYSID mixer chirp (SID_AXIS 10 to 12) measures.
"""

import contextlib
import functools
import math
from dataclasses import dataclass, fields, replace

import numpy as np

from . import sim
from .physics import FLEX_HZ_M, accel_limits
from .sim import DT, Plant, library, like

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
# Tune profiles: margin floor (deg, dB), targets (floor + 5 deg, + 1 dB) and the factor on W_JITTER. "sport" was flown in the
# perturbed SITL plant on 5 multirotors (docs/results.md): 1.15x disturbance-rejection bandwidth, 1.5x motor slew.
PROFILES = {"standard": (45.0, 6.0, 1.0), "sport": (35.0, 4.5, 0.1)}


@contextlib.contextmanager
def profile(name: str):
    """Use the margin floor and the motor-noise weight of a profile, then restore the module values."""
    global PM_LIMIT, GM_LIMIT, PM_TARGET, GM_TARGET, W_JITTER
    saved = PM_LIMIT, GM_LIMIT, PM_TARGET, GM_TARGET, W_JITTER
    pm, gm, jitter = PROFILES[name]
    PM_LIMIT, GM_LIMIT, PM_TARGET, GM_TARGET, W_JITTER = pm, gm, pm + 5, gm + 1, W_JITTER * jitter
    try:
        yield
    finally:
        PM_LIMIT, GM_LIMIT, PM_TARGET, GM_TARGET, W_JITTER = saved


EXTRA_DELAY = 0.005  # s: robustness case for ESC / output latency (+5 ms -> 7 ms total at 400 Hz+)
NOMINAL_DELAY = 0.002  # s: output latency of the flight controller and ESC
SLOW_MOTOR = 1.35  # robustness case: motor time constant times this (rotor inertia error, battery sag, ESC); SITL: +20 to 40 % is common
HIGH_GAIN = 1.2  # robustness case: control authority times this (thrust, torque and inertia errors of about 15 %)
LEARNING_RATE = 0.1  # Adam, on the log of each parameter
# The last bits of the linear algebra depend on the processor. Hundreds of steps make them larger, and two computers can end on two different tunes.
# Thus each step ends on a point of this grid, and the next step starts from equal numbers. The grid is much finer than a digit of the output (1e-3)
GRID = 1e-5
SOFT = 2.0  # deg and dB: temperature of the soft minimum of the margins in the loss
STEPS = 4096  # scenario length in loop steps; long enough for slow integrators to settle
REF_STEPS = 800  # costs are means over 2 s

# rate P, I, D, FLTD, FLTE, angle P; 0 = fixed at 0.
# ArduCopter 4.7 documented ranges, but with lower limits of rate P, I, D extended:
# small airframes with high authority need gains below the documented minimum.
BOUNDS_RP = ((0.002, 0.5), (0.002, 2.0), (2e-5, 0.05), (5.0, 100.0), 0, (3.0, 12.0))
BOUNDS_YAW = ((0.002, 2.5), (0.002, 1.0), 0, 0, (1.0, 20.0), (3.0, 12.0))
BOUNDS_YAW_D = ((0.002, 2.5), (0.002, 1.0), (2e-5, 0.02), (5.0, 50.0), 0, (3.0, 12.0))
# ArduCopter-Heli 4.7 (AC_AttitudeControl_Heli): RLL/PIT P<=0.35, I<=0.6, D<=0.03; YAW P<=0.60, I<=0.20.
BOUNDS_HELI_RP = ((0.002, 0.35), (0.002, 0.6), (2e-5, 0.03), (5.0, 50.0), (5.0, 50.0), (3.0, 12.0))
BOUNDS_HELI_YAW = ((0.002, 0.60), (0.002, 0.20), 0, 0, (5.0, 20.0), (3.0, 12.0))
BOUNDS_HELI_CYCLIC_YAW = ((0.002, 0.60), (0.002, 0.60), (2e-5, 0.02), (5.0, 50.0), (5.0, 20.0), (3.0, 12.0))


def _yaw_d(p: Plant) -> np.ndarray:
    """Servo-driven yaw axes (no rotor-inertia torque lead and >= 25 ms lag) benefit from yaw D. The elevons of a tailsitter leave a part of
    the lead: the yaw has a net lag then, which motors alone never have (physics: tau_z > tau_m). Both mass cases get the D when one of them
    needs it: the script interpolates FLTE between them, and 0 (no filter) at one end only makes a very low cutoff near that end."""
    motors = p.yaw & (p.tau_z > 0)
    return (p.yaw & (p.tau_z <= 0) & (p.tau_m >= 0.025)) | (motors & (motors & (p.tau_z < 0.75 * p.tau_m)).any())


# margins: log grid from 0.01 Hz to the Nyquist frequency
FREQ_HZ = np.geomspace(0.01, 0.999 / (2 * DT), 384)
Z = np.exp(2j * math.pi * FREQ_HZ * DT)
ZI_Z = 1 / Z
I_Z = DT / (1 - ZI_Z)
D_Z = (1 - ZI_Z) / DT
# cost: the FFT bins 0 to Nyquist of a STEPS-long signal, grouped at high frequencies (energy-matched, <1e-6 error).
@functools.lru_cache(maxsize=16)
def _fft_compression(steps: int):
    """Exact bins below 128 (0..12.5 Hz at 400 Hz), dyadic blocks above, plus Nyquist."""
    half = steps // 2
    raw_w = np.full(half + 1, 2.0)
    raw_w[0] = raw_w[-1] = 1.0
    if half <= 256:
        edges = list(range(half + 2))
    else:
        edges = list(range(0, 128))
        pos, stride = 128, 2
        while pos < half:
            nxt = min(pos * 2, half)
            edges.extend(range(pos, nxt, stride))
            pos, stride = nxt, min(stride * 2, 16)
        edges.extend([half, half + 1])
    edges = np.array(edges)
    starts, ends = edges[:-1], edges[1:]
    mids = (starts + ends - 1) // 2
    bins = mids.astype(float)
    bins[0] = 0.1  # the loop has poles at z = 1, so the DC bin is moved off it
    z_fft = np.exp(2j * math.pi * bins / steps)
    w_new = np.array([raw_w[a:b].sum() for a, b in zip(starts, ends)])
    multi = np.flatnonzero((ends - starts) > 1)
    return z_fft, w_new, raw_w, starts, ends, mids, multi


Z_FFT, _BIN_WEIGHT, _RAW_W, _FFT_STARTS, _FFT_ENDS, _FFT_MIDS, _FFT_MULTI = _fft_compression(STEPS)
ZI_FFT = 1 / Z_FFT
I_FFT = DT / (1 - ZI_FFT)
D_FFT = (1 - ZI_FFT) / DT


def fft_signals(signals, dt: float = DT):
    """rfft of each signal [B, steps], compressed onto the Z_FFT grid of `dt`."""
    steps = _grid(dt)[10]
    _, w_new, raw_w, starts, ends, mids, multi = _fft_compression(steps)
    out = []
    for sig in signals:
        x = np.fft.rfft(sig, axis=1)
        res = x[:, mids].copy()
        for k in multi:
            a, b = int(starts[k]), int(ends[k])
            block = x[:, a:b]
            rms = np.sqrt((raw_w[a:b] * (block.real**2 + block.imag**2)).sum(1) / w_new[k])
            mid = res[:, k]
            mag = np.abs(mid)
            res[:, k] = np.where(mag > 1e-30, rms * (mid / np.maximum(mag, 1e-30)), rms)
        out.append(res)
    return tuple(out)


@functools.lru_cache(maxsize=16)
def _grid(dt: float):
    """Frequency grid and precomputed PID z-terms for a loop period `dt`."""
    if dt == DT:
        return FREQ_HZ, Z, Z_FFT, ZI_Z, I_Z, D_Z, ZI_FFT, I_FFT, D_FFT, _BIN_WEIGHT, STEPS, REF_STEPS
    steps = max(512, int(round(STEPS * DT / dt / 2) * 2))
    ref_steps = max(100, int(round(REF_STEPS * DT / dt)))
    freq_hz = np.geomspace(0.01, 0.999 / (2 * dt), 384)
    z = np.exp(2j * math.pi * freq_hz * dt)
    zi_z = 1 / z
    z_fft, w, *_ = _fft_compression(steps)
    zi_fft = 1 / z_fft
    return freq_hz, z, z_fft, zi_z, dt / (1 - zi_z), (1 - zi_z) / dt, zi_fft, dt / (1 - zi_fft), (1 - zi_fft) / dt, w, steps, ref_steps


def bounds(yaw, yaw_d=None):
    """Lower and upper bound arrays [B, 6]; a fixed parameter has lo = hi = 0."""
    table = lambda b: np.array([(0.0, 0.0) if x == 0 else x for x in b])
    both = np.where(yaw[:, None, None], table(BOUNDS_YAW), table(BOUNDS_RP))
    if yaw_d is not None:
        both = np.where((yaw & yaw_d)[:, None, None], table(BOUNDS_YAW_D), both)
    return both[..., 0], both[..., 1]


def heli_bounds(yaw, dual=False):
    """AC_AttitudeControl_Heli lower and upper bound arrays [B, 6]. dual: the yaw of a tandem helicopter comes from the cyclic, so it has a D gain."""
    table = lambda b: np.array([(0.0, 0.0) if x == 0 else x for x in b])
    both = np.where(yaw[:, None, None], table(BOUNDS_HELI_CYCLIC_YAW if dual else BOUNDS_HELI_YAW), table(BOUNDS_HELI_RP))
    return both[..., 0], both[..., 1]


def decode(z, hi):
    """Optimizer variables (log of the parameter) to parameters; a fixed parameter stays 0."""
    xp = library(z)
    return xp.where(like(hi > 0, z), xp.exp(z), 0.0)


def encode(params, lo, hi):
    return np.where(hi > 0, np.log(np.maximum(np.clip(params, lo, hi), 1e-9)), 0.0)


def _soft_min(x, soft):
    """Soft minimum (LogSumExp) over the last axis, with the temperature soft."""
    xp = library(x)
    low = xp.amin(x, -1)
    return low - soft * xp.log(xp.exp((low[..., None] - x) / soft).sum(-1))


def _on_negative_axis(a, b):
    """Where the segment a to b (which changes the sign of the imaginary part) crosses the real axis at Re < 0."""
    return (b.real * a.imag - a.real * b.imag) * (a.imag - b.imag) < 0


def margins(loop, soft=None, signed=False):
    """Phase margin (deg), gain margin (dB) and closed-loop stability from the open-loop response [B, M].

    soft: temperature of a LogSumExp soft minimum over the crossings; None gives the exact minimum.
    signed: for open-loop-stable plants during optimization, make unstable-side gain crossings negative so the optimizer escapes them.
    """
    xp = library(loop)
    size = loop.real**2 + loop.imag**2
    pm, gm = xp.full_like(size[:, 1:], 180.0), xp.full_like(size[:, 1:], 60.0)
    # gain crossings: |L| goes through 1 between two points. Only these points need the logarithm and the angle.
    cross = (size[:, :-1] - 1) * (size[:, 1:] - 1) < 0
    a, b, la, lb = loop[:, :-1][cross], loop[:, 1:][cross], xp.log(size[:, :-1][cross] + 1e-24), xp.log(size[:, 1:][cross] + 1e-24)
    pm[cross] = abs(xp.rad2deg(xp.angle(-(a + la / (la - lb) * (b - a)))))
    # phase crossings: L goes through the negative real axis
    cross = (loop.imag[:, :-1] * loop.imag[:, 1:] < 0) & _on_negative_axis(loop[:, :-1], loop[:, 1:])
    a, b = loop[:, :-1][cross], loop[:, 1:][cross]
    real = a.real + a.imag / (a.imag - b.imag) * (b.real - a.real)
    db = 20 * xp.log10(xp.clip(-real, 1e-9, None))
    if signed:  # first upward crossing from -270 deg needs |real| > 1 (+db); later crossings need |real| < 1 (-db)
        lower = (cross.cumsum(1) == 1) & (loop[:, :-1].imag > 0) & (size[:, :1] > 1)
        db = xp.where(lower[cross], db, -db)
    else:
        db = abs(db)
    gm[cross] = xp.where(real < 0, db, 60.0)
    pm, gm = (xp.amin(x, -1) if soft is None else _soft_min(x, soft) for x in (pm, gm))
    if soft is not None:  # the optimizer does not use the soft margins to find if the loop is stable
        return pm, gm, pm > 0

    return pm, gm, _nyquist_stable(loop, size)


def _nyquist_stable(loop, size):
    """Closed-loop stability from the winding of 1 + L [B, M]; size is |L|^2.

    Integrating loops start near -270 deg (+90 wrapped) with |L(0.01 Hz)| > 1 and end at 0. Wrap only Quadrant-II
    loops or integrating loops (|L| falls as frequency rises). A non-integrating Quadrant-I loop (fixed-wing yaw
    damper: L ~ +j w) must keep its +90 deg start even when |L(0.01 Hz)| > 1."""
    xp = library(loop)
    one = 1 + loop
    start = xp.angle(one[:, 0])
    integrating = size[:, 0] > size[:, 1]
    wrap = (start > 0) & (size[:, 0] > 1) & ((loop.real[:, 0] < 0) | integrating)
    start = xp.where(wrap, start - 2 * math.pi, start)
    end = start + xp.angle(one[:, 1:] * one[:, :-1].conj()).sum(1)
    return abs(end) < math.pi / 2


def robust_cases(p: Plant, dt: float = DT):
    """Each plant with: no bending mode, a soft mode, a stiff mode, extra output delay (>= 5 ms or 1 loop), a slow motor, a high control authority. Shape [6B], case-major."""
    return Plant.cat([
        p,
        p.replace(flex_gain=np.full_like(p.ka, sim.FLEX_GAIN)),
        p.replace(flex_gain=np.full_like(p.ka, sim.FLEX_GAIN), flex_hz=2 * p.flex_hz),  # stiff frame
        p.replace(delay=p.delay + max(dt, EXTRA_DELAY)),
        p.replace(tau_m=p.tau_m * SLOW_MOTOR),
        p.replace(ka=p.ka * HIGH_GAIN, delay=p.delay + max(dt, EXTRA_DELAY)),  # the two errors together: a corner the SITL seeds reach
    ])


def worst_margins(p: Plant, params, robust: sim.Response, soft=None, signed=False, dt: float = DT, ff_cases=None, angle_delay_steps: int | None = None):
    """Margins over the robust cases. robust: plant response of robust_cases(p) on Z."""
    z = _grid(dt)[1]
    by_case = robust.map(lambda x: x.reshape(-1, len(p), x.shape[-1]))
    ff = None if ff_cases is None else ff_cases.reshape(-1, len(p), 1)
    loop = sim.loop_gain(p, params, by_case, z, dt, ff=ff, angle_delay_steps=angle_delay_steps)  # [cases, B, M]
    pm, gm, stable = (m.reshape(-1, len(p)).T for m in margins(loop.reshape(-1, loop.shape[-1]), soft, signed))
    low = (lambda x: library(x).amin(x, -1)) if soft is None else (lambda x: _soft_min(x, soft))
    return low(pm), low(gm), stable.all(1)


def scenarios(p: Plant, dt: float = DT):
    """Angle step and return (through the input shaping) and a torque step held for 2.5 s (gust, CG offset). Returns shaped angle, shaped rate, disturbance, each [B, STEPS]."""
    steps = _grid(dt)[10]
    t = np.arange(steps) * dt
    command = np.broadcast_to(ANGLE_STEP * ((t > 0.05) & (t < 1.0)), (len(p), steps))
    shaped_angle, shaped_rate = sim.shape(p, command, dt)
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
    angle: np.ndarray  # FFT of the scenario signals on Z_FFT
    rate: np.ndarray
    gust: np.ndarray
    stable: object = None  # function: parameters -> [B] bool
    together: int = 1  # plants in a row that are one flight condition: their parameters come from the same iteration
    step: object = None  # function (z, hi) -> Tuned (without stable), loss [B], gradient [B, 6]; None: _step or PyTorch
    dt: float = DT
    robust_ff: np.ndarray | None = None  # optional per-robust-case FF [cases*B] (e.g. airspeed-scaled FW FF)
    angle_delay_steps: int | None = None  # override outer angle-to-rate delay steps (0 for ArduPlane fixed-wing)


def _at(response, params):
    return response(params) if callable(response) else response


def problem(p: Plant, pair=None, dt: float = DT) -> Problem:
    """pair: [B] index of the plant of the same axis at the other mass case, or None for no cross-case limits."""
    _, z, z_fft, *_ = _grid(dt)
    robust = sim.plant_response(sim.discretize(robust_cases(p, dt), dt), z)
    cross = None
    if pair is not None:
        cases = len(robust.u_gyro) // len(p)
        index = np.concatenate([pair + k * len(p) for k in range(cases)])
        cross = robust.map(lambda x: x[index])
    return Problem(p, robust, cross, sim.plant_response(sim.discretize(p, dt), z_fft), *fft_signals(scenarios(p, dt), dt), dt=dt)


def performance(q: Problem, params):
    """Tracking and jitter cost per plant [B] (paper Eq. 5 without the margin terms)."""
    p, r = q.plant, _at(q.nominal, params).map(lambda x: like(x, params))
    _, _, z_fft, _, _, _, _, _, _, bin_w, steps, ref_steps = _grid(q.dt)
    z, w, q_angle, q_rate, q_gust = (like(x, params) for x in (z_fft, bin_w, q.angle, q.rate, q.gust))
    pid, path, ang_p = sim.controller(p, params, z_fft, q.dt, angle_delay_steps=q.angle_delay_steps)
    ff = params[:, 6:7] if params.shape[1] > 6 else (like(p.ff[:, None], params) if p.ff is not None else 0.0)
    has_ff = (params.shape[1] > 6) or (p.ff is not None and bool(np.any(p.ff != 0)))
    power = lambda x: x.real**2 + x.imag**2
    transient = 1 / (steps * ref_steps)  # mean square over the reference time
    steady = 2 * GYRO_NOISE**2 * (DT / q.dt) / steps  # constant continuous-time gyro noise PSD across loop rates
    jitter_scale = (DT / q.dt) ** 2  # command slew rate (du/dt) weight invariant to loop rate

    if not has_ff:
        ratio = 1 / (1 + pid * (r.u_gyro + path * ang_p * r.u_angle))  # rate error over the rate error of the open loop
        angle = r.u_angle * pid * ratio
        step = path * (ang_p * q_angle + q_rate)
        gust = (path * ang_p * r.d_angle + r.d_gyro) * q_gust
        angle_error = transient * (power(q_angle - angle * step) + power(r.d_angle * q_gust - angle * gust)) + steady * power(angle * r.n_gyro)
        rate_error = power(ratio) * (transient * (power(step) + power(gust)) + steady * power(r.n_gyro))
        command_step = rate_error * power(pid) * power(1 - 1 / z) * jitter_scale
    else:
        one, terms = _ff_terms(pid, ang_p, ff, r, path, q_angle, q_rate, q_gust)
        parts = [0.0, 0.0, 0.0]  # angle, rate and command error
        for group, noise, num, _, _ in terms:
            parts[group] = parts[group] + (steady if noise else transient) * power(num)
        angle_error, rate_error = parts[0] / power(one), parts[1] / power(one)
        command_step = parts[2] / power(one) * power(1 - 1 / z) * jitter_scale
    cost = W_ANGLE / ANGLE_STEP**2 * angle_error + W_RATE * (sim.INPUT_TC / ANGLE_STEP) ** 2 * rate_error + W_JITTER * command_step
    return (w * cost).sum(1)


def initial_guess(p: Plant, dt: float = DT):
    """A stable start with integral action. A start with low integral gain converges to a worse result.

    Roll and pitch: the D term cancels the thrust lag. Crossover = 0.2 / remaining lag.
    The integrator corner and the angle P are 1/5 of the crossover.
    """
    yaw_d = _yaw_d(p)
    fltd = np.where(yaw_d, np.minimum(p.gyro_hz / 2, 50.0), np.minimum(p.gyro_hz / 2, 100.0))
    dead = p.delay + 1.5 * dt + 1 / (2 * math.pi * p.gyro_hz)
    lag = np.where(p.yaw & ~yaw_d, dead + p.tau_m, dead + 1 / (2 * math.pi * fltd))
    wc = 0.2 / lag
    kp = wc / p.ka
    return np.stack([kp, kp * wc / 5, kp * p.tau_m, fltd, np.full_like(kp, 10.0), wc / 5], axis=1)


@dataclass
class Tuned:
    params: np.ndarray  # [B, 6] rate P, I, D, FLTD, FLTE, angle P
    pm: np.ndarray  # deg, worst robust case
    gm: np.ndarray  # dB, worst robust case
    pm_cross: np.ndarray  # the same for the cross case; 180 / 60 when there is no pair
    gm_cross: np.ndarray
    ok: np.ndarray  # stable and inside all limits
    cost: np.ndarray


def _evaluate(q: Problem, params, soft=None, contour=True):
    """Margins of the own case and of the cross case, and the stability of both. contour=False: q.stable is not run (all stable)."""
    signed = soft is not None and q.stable is None
    pm, gm, stable = worst_margins(q.plant, params, _at(q.robust, params), soft, signed, q.dt, ff_cases=q.robust_ff, angle_delay_steps=q.angle_delay_steps)
    if q.stable is not None and soft is None:  # the soft margins do not use it
        stable = q.stable(params) if contour else np.ones(len(stable), bool)
    if q.cross is None:
        return pm, gm, library(pm).full_like(pm, 180.0), library(gm).full_like(gm, 60.0), stable
    pm_c, gm_c, stable_c = worst_margins(q.plant, params, _at(q.cross, params), soft, signed, q.dt, angle_delay_steps=q.angle_delay_steps)
    return pm, gm, pm_c, gm_c, stable & stable_c if q.stable is None else stable


def _inside(pm, gm, pm_c, gm_c, stable):
    return stable & (pm >= PM_LIMIT) & (gm >= GM_LIMIT) & (pm_c >= PM_CROSS_LIMIT) & (gm_c >= GM_CROSS_LIMIT)


def check(p: Plant, params, pair=None, q: Problem | None = None, contour=True) -> Tuned:
    """Exact margins and cost of given parameters. q: a prepared problem for p (coupled.Coupling.problem).
    contour=False: ok does not include q.stable."""
    q = problem(p, pair) if q is None else q
    if q.step is not None:  # the fast exact margins and cost of the tuner
        now = q.step(params, np.ones_like(params))[0]
        now.ok = now.ok & (q.stable(params) if contour and q.stable is not None else True)
        return now
    m = _evaluate(q, params, contour=contour)
    return Tuned(params, *m[:4], _inside(*m), performance(q, params))


def _loss(q: Problem, params):
    """Cost and margin penalty of each plant [B]."""
    pm, gm, pm_c, gm_c, _ = _evaluate(q, params, soft=SOFT)
    short = lambda value, target: library(value).clip((target - value) / target, 0, None) ** 2
    penalty = short(pm, PM_TARGET) + short(gm, GM_TARGET) + short(pm_c, PM_CROSS_TARGET) + short(gm_c, GM_CROSS_TARGET)
    return performance(q, params) + W_MARGIN * penalty


def _backward(q: Problem, z, hi, device):
    """Gradient of the loss from PyTorch."""
    import torch

    v = torch.tensor(z, device=device, requires_grad=True)
    _loss(q, decode(v, hi)).sum().backward()
    return v.grad.cpu().numpy()


def _on_device(q: Problem, device) -> Problem:
    """The problem with its large arrays on a PyTorch device."""
    import torch

    put = lambda x: torch.as_tensor(x, device=device)
    return replace(q, robust=q.robust.map(put), cross=q.cross and q.cross.map(put), nominal=q.nominal.map(put), angle=put(q.angle), rate=put(q.rate), gust=put(q.gust))


# The gradient of the loss by hand, for plants with no coupling (multirotors). Finite differences need 7 losses for each step.
# G of a real function f of a complex x is df/d(re x) + i df/d(im x): then df = Re(conj(G) dx).
power = lambda x: x.real**2 + x.imag**2


def _lowpass(hz, zi, dt: float = DT):
    """AC_PID first-order lowpass response [B, M], skipping division where hz <= 0 (gain = 1)."""
    mask = hz[:, 0] > 0
    if mask.all():
        a = sim.alpha(hz, dt)
        return a / (1 - (1 - a) * zi)
    out = np.ones((len(hz), zi.shape[-1]), dtype=complex)
    if mask.any():
        a = sim.alpha(hz[mask], dt)
        out[mask] = a / (1 - (1 - a) * zi)
    return out


def _pid(params, z, dt: float = DT, pre=None):
    """PID response C [B, M] at z (sim.controller), and its terms for _pid_gradient."""
    kp, ki, kd, fltd, flte = (params[:, k:k + 1] for k in range(5))
    if pre is not None:
        zi, i_fac, d_fac = pre
    elif dt == DT and z is Z_FFT:
        zi, i_fac, d_fac = ZI_FFT, I_FFT, D_FFT
    elif dt == DT and z is Z:
        zi, i_fac, d_fac = ZI_Z, I_Z, D_Z
    else:
        zi = 1 / z
        i_fac, d_fac = dt / (1 - zi), (1 - zi) / dt
    lp_d, lp_e = _lowpass(fltd, zi, dt), _lowpass(flte, zi, dt)
    i, d = ki * i_fac, kd * lp_d * d_fac
    c = (kp + i + d) * lp_e
    return c, (kp, i, d, lp_d, lp_e)


def _pid_gradient(g, c, terms, total=lambda x: x.real.sum(-1)):
    """G of a real function by the log of P, I, D, FLTD and FLTE [B, 5], from its G by C (g, [B, M]) and _pid(): the sum
    of Re(conj(g) dC/dlog(x)). total: the sum over the points. The slopes of C: kp lp_e, i lp_e, d lp_e, d (1 - lp_d) lp_e, c (1 - lp_e)."""
    kp, i, d, lp_d, lp_e = terms
    h = g.conj() * lp_e
    hd = h * d
    return np.stack([total(h * kp), total(h * i), total(hd), total(hd * (1 - lp_d)), total(g.conj() * c * (1 - lp_e))], -1)


def _fold(q: Problem):
    """performance() in a form with the angle P (k) and C apart. The cost of each frequency bin is

        (n0 + n1 k + n2 k^2 + 2 Re(C d) + |C|^2 (m0 + m1 k + m2 k^2)) / |1 + C (Gg + k Ga)|^2.

    Returns Gg, Ga, (n0, n1, n2), (m0, m1, m2), d, and precomputed Z margin responses (gyro_z, ga_z).
    """
    _, z, z_fft, _, _, _, _, _, _, w, steps, ref_steps = _grid(q.dt)
    r = q.nominal
    path = sim.controller(q.plant, np.zeros((len(q.plant), 6)), z_fft, q.dt, angle_delay_steps=q.angle_delay_steps)[1]
    ga = path * r.u_angle
    transient, steady = 1 / (steps * ref_steps), 2 * GYRO_NOISE**2 * (DT / q.dt) / steps
    w_angle, w_rate, w_jitter = W_ANGLE / ANGLE_STEP**2, W_RATE * (sim.INPUT_TC / ANGLE_STEP) ** 2, W_JITTER * (DT / q.dt) ** 2 * power(1 - 1 / z_fft)
    # rate error times |1 + C H|^2: step = k a1 + a0 and gust = k b1 + b0 (performance), and the noise
    a1, a0, b1, b0 = path * q.angle, path * q.rate, path * r.d_angle * q.gust, r.d_gyro * q.gust
    rate = (transient * (power(a0) + power(b0)) + steady * power(r.n_gyro), 2 * transient * (a1 * a0.conj() + b1 * b0.conj()).real,
            transient * (power(a1) + power(b1)))
    # angle error times |1 + C H|^2: |p0 + C p1|^2 + |q0 + C q1|^2 + |C Ua Ng|^2. The angle P cancels.
    p0, p1 = q.angle, r.u_gyro * q.angle - ga * q.rate
    q0, q1 = r.d_angle * q.gust, (r.u_gyro * r.d_angle - r.u_angle * r.d_gyro) * q.gust
    n = (w * (w_angle * transient * (power(p0) + power(q0)) + w_rate * rate[0]), w * w_rate * rate[1], w * w_rate * rate[2])
    m = (w * (w_angle * (transient * (power(p1) + power(q1)) + steady * power(r.u_angle * r.n_gyro)) + w_jitter * rate[0]),
         w * w_jitter * rate[1], w * w_jitter * rate[2])
    path_z = sim.controller(q.plant, np.zeros((len(q.plant), 6)), z, q.dt, angle_delay_steps=q.angle_delay_steps)[1]
    responses = [q.robust] + ([q.cross] if q.cross is not None else [])
    gyro_z, angle_z = (np.concatenate([getattr(resp, name) for resp in responses]).reshape(len(responses), -1, len(q.plant), len(z))
                       for name in ("u_gyro", "u_angle"))
    return r.u_gyro, ga, n, m, w * w_angle * transient * (p1 * p0.conj() + q1 * q0.conj()), gyro_z, path_z * angle_z


def _soft_sparse(row, value, rows, size, constant):
    """_soft_min over rows of `size` entries: `value` at the entries of `row`, `constant` at all others.

    Returns the minimum, the soft minimum and the weight of each value (the slope of the soft minimum by it).
    """
    others = size - np.bincount(row, minlength=rows)
    low = np.where(others > 0, constant, np.inf)
    np.minimum.at(low, row, value)
    e = np.exp((low[row] - value) / SOFT)
    total = others * np.exp((low - constant) / SOFT) + np.bincount(row, e, rows)
    return low, low - SOFT * np.log(total), e / total[row]


def _margins_with_slopes(loop, signed, stable=True):
    """margins(loop) and margins(loop, SOFT, signed) together, and G of the two soft margins by the loop [R, M].

    Only the samples at the crossings have a G: it is (row, column, G at the column, G at the next column) of each crossing.
    Returns the exact pm, gm (unsigned) and stability, the soft pm, gm, and their G. stable=False: no stability (None).
    The stability is found only for rows that meet the cross limits: a row below them fails _inside for its plant.
    """
    rows, size = len(loop), loop.shape[1] - 1
    a, b, power_l = loop[:, :-1], loop[:, 1:], power(loop)
    # phase margin at the gain crossings: c is -L where |L| = 1, by interpolation of log |L|^2
    r_pm, m_pm = np.nonzero((power_l[:, :-1] - 1) * (power_l[:, 1:] - 1) < 0)
    ca, cb, sa, sb = a[r_pm, m_pm], b[r_pm, m_pm], power_l[r_pm, m_pm] + 1e-24, power_l[r_pm, m_pm + 1] + 1e-24
    la, lb = np.log(sa), np.log(sb)
    t = la / (la - lb)
    c = -(ca + t * (cb - ca))
    pm = abs(np.rad2deg(np.angle(c)))
    kappa = -1j * np.rad2deg(np.sign(np.angle(c))) / c  # d pm = Re(kappa dc)
    dt = (kappa * (ca - cb)).real / (la - lb) ** 2  # d pm / dt, over (la - lb)^2
    pm_a, pm_b = np.conj(kappa * (t - 1)) - 2 * dt * lb / sa * ca, np.conj(-kappa * t) + 2 * dt * la / sb * cb
    # gain margin at the phase crossings: L on the negative real axis
    phase = (a.imag * b.imag < 0) & _on_negative_axis(a, b)
    r_gm, m_gm = np.nonzero(phase)
    pa, pb = a[r_gm, m_gm], b[r_gm, m_gm]
    u = pa.imag / (pa.imag - pb.imag)
    real = pa.real + u * (pb.real - pa.real)
    db = 20 * np.log10(np.clip(-real, 1e-9, None))
    if signed:
        sign = np.where(((phase.cumsum(1) == 1) & (a.imag > 0) & (power_l[:, :1] > 1))[r_gm, m_gm], 1.0, -1.0)
    else:
        sign = np.where(db < 0, -1.0, 1.0)
    d_real = np.where(-real > 1e-9, sign * 20 / (math.log(10) * real), 0.0)  # d gm_signed / d real
    du = (pb.real - pa.real) / (pa.imag - pb.imag) ** 2
    gm_a, gm_b = d_real * ((1 - u) - 1j * du * pb.imag), d_real * (u + 1j * du * pa.imag)

    pm_min, soft_pm, w_pm = _soft_sparse(r_pm, pm, rows, size, 180.0)
    gm_min = _soft_sparse(r_gm, np.where(real < 0, abs(db), 60.0), rows, size, 60.0)[0]
    _, soft_gm, w_gm = _soft_sparse(r_gm, np.where(real < 0, sign * db, 60.0), rows, size, 60.0)
    if stable:
        rows_ok = np.flatnonzero((pm_min >= PM_CROSS_LIMIT) & (gm_min >= GM_CROSS_LIMIT))
        stable = np.zeros(rows, bool)
        stable[rows_ok] = _nyquist_stable(loop[rows_ok], power_l[rows_ok])
    else:
        stable = None
    return pm_min, gm_min, stable, soft_pm, soft_gm, (r_pm, m_pm, w_pm * pm_a, w_pm * pm_b), (r_gm, m_gm, w_gm * gm_a, w_gm * gm_b)


def _ff_terms(c, k, ff, r, path, q_angle, q_rate, q_gust):
    """Closed-loop responses with rate feedforward ff: each is a numerator over one = 1 + C (Gg + k Ga) + ff k Ga.

    Returns one and the terms (group, noise, numerator, d numerator/dC, d numerator/dk): group 0 is the angle error, 1 the rate
    error and 2 the rate command; noise marks the gyro noise terms (steady weight), the others are the step and the gust.
    performance() and _cost_grad_ff() use the same terms."""
    gg, ga = r.u_gyro, path * r.u_angle
    a1, a0 = path * q_angle, path * q_rate
    b1, b0 = path * r.d_angle * q_gust, r.d_gyro * q_gust
    step_s = k * a1 + a0
    one = 1 + c * (gg + k * ga) + ff * k * ga
    return one, (
        (0, False, q_angle + c * (gg * q_angle - ga * q_rate) - ff * ga * q_rate, gg * q_angle - ga * q_rate, 0.0),
        (0, False, r.d_angle * q_gust + c * (gg * r.d_angle - r.u_angle * r.d_gyro) * q_gust, (gg * r.d_angle - r.u_angle * r.d_gyro) * q_gust, 0.0),
        (0, True, c * r.u_angle * r.n_gyro, r.u_angle * r.n_gyro, 0.0),
        (1, False, (1 - ff * gg) * step_s, 0.0, (1 - ff * gg) * a1),
        (1, False, -b0 + k * (ff * (gg * b1 - ga * b0) - b1), 0.0, ff * (gg * b1 - ga * b0) - b1),
        (1, True, -(1 + ff * k * ga) * r.n_gyro, 0.0, -ff * ga * r.n_gyro),
        (2, False, (c + ff) * step_s, step_s, (c + ff) * a1),
        (2, False, -(c * (k * b1 + b0) + ff * k * b1), -(k * b1 + b0), -(c + ff) * b1),
        (2, True, -c * r.n_gyro, -r.n_gyro, 0.0),
    )


def _cost_grad_ff(q: Problem, params, c, k):
    """Exact cost [B], dCost/dC [B, M], and dCost/dk [B] when Plant.ff is non-zero."""
    p, r = q.plant, q.nominal
    _, _, z_fft, _, _, _, _, _, _, w, steps, ref_steps = _grid(q.dt)
    path = sim.controller(p, np.zeros((len(p), 6)), z_fft, q.dt, angle_delay_steps=q.angle_delay_steps)[1]
    ff = p.ff[:, None]
    gg, ga = r.u_gyro, path * r.u_angle
    h = gg + k * ga
    one, terms = _ff_terms(c, k, ff, r, path, q.angle, q.rate, q.gust)
    inv_den = 1.0 / power(one)
    d_dk = (c + ff) * ga
    transient, steady = 1 / (steps * ref_steps), 2 * GYRO_NOISE**2 * (DT / q.dt) / steps
    weight = (w * (W_ANGLE / ANGLE_STEP**2), w * (W_RATE * (sim.INPUT_TC / ANGLE_STEP) ** 2), w * (W_JITTER * (DT / q.dt) ** 2 * power(1 - 1 / z_fft)))
    cost = np.zeros(len(p))
    g_c = np.zeros_like(c)
    g_k = np.zeros(len(p))
    for group, noise, num, dnc, dnk in terms:
        wt = weight[group] * (steady if noise else transient)
        p_num = power(num)
        cost += (wt * p_num * inv_den).sum(1)
        g_c += wt * (2 * num * np.conj(dnc) * inv_den - 2 * p_num * inv_den**2 * one * h.conj())
        g_k += (wt * (2 * (num.conj() * dnk).real * inv_den - 2 * p_num * inv_den**2 * (one.conj() * d_dk).real)).sum(1)
    return cost, g_c, g_k


def _step(q: Problem, fold, params, hi):
    """Exact margins and cost (check, without q.stable), the loss and its gradient by the optimizer variables (log of
    the parameters, a zero where hi is zero), for plants with no coupling. fold: _fold(q). Returns Tuned, loss [B], gradient [B, 6]."""
    k = params[:, 5:6]
    gg, ga, n, m, d, gyro_z, ga_z = fold
    _, z, z_fft, zi_z, i_z, d_z, zi_fft, i_fft, d_fft, *_ = _grid(q.dt)
    has_ff = q.plant.ff is not None and bool(np.any(q.plant.ff != 0))
    # cost
    c, terms = _pid(params, z_fft, q.dt, (zi_fft, i_fft, d_fft))
    if not has_ff:
        h = gg + k * ga
        one = 1 + c * h
        den, size = power(one), power(c)
        m_k = m[0] + k * (m[1] + k * m[2])
        num = n[0] + k * (n[1] + k * n[2]) + 2 * (c * d).real + size * m_k
        cost = (num / den).sum(1)
        g_c = 2 * (d.conj() + c * m_k) / den - 2 * num / den**2 * one * h.conj()
        g_k = ((n[1] + 2 * k * n[2] + size * (m[1] + 2 * k * m[2])) / den - 2 * num / den**2 * (one.conj() * c * ga).real).sum(1)
    else:
        cost, g_c, g_k = _cost_grad_ff(q, params, c, k)
    gradient = np.concatenate([_pid_gradient(g_c, c, terms), (k[:, 0] * g_k)[:, None]], 1)
    # margins of the robust cases, then of the cross cases
    c, terms = _pid(params, z, q.dt, (zi_z, i_z, d_z))
    h = gyro_z + k * ga_z  # [groups, cases, B, M]
    if has_ff:
        if q.robust_ff is not None and h.shape[0] == 1:
            ff_z = q.robust_ff.reshape(1, -1, len(params), 1)
        else:
            ff_z = q.plant.ff[None, None, :, None]
        loops = c * h + ff_z * k * ga_z
    else:
        ff_z = None
        loops = c * h
    *margins, stable, penalty, (row, col, g_l) = _penalty(loops, signed=True)
    now = Tuned(params, *margins, _inside(*margins, stable), cost)
    at = np.unravel_index(row, h.shape[:3])  # group, case, plant of each G
    b = at[2]
    kp, i, d, lp_d, lp_e = terms
    gradient[:, :5] += _pid_gradient(g_l * h[(*at, col)].conj(), c[b, col], (kp[b, 0], i[b, col], d[b, col], lp_d[b, col], lp_e[b, col]),
                                     lambda x: np.bincount(b, x.real, len(params)))
    if ff_z is not None:
        ff_at = ff_z[at[0], at[1], b, 0] if ff_z.shape[1] > 1 else ff_z[0, 0, b, 0]
        c_eff = c[b, col] + ff_at
    else:
        c_eff = c[b, col]
    gradient[:, 5] += k[:, 0] * np.bincount(b, (g_l.conj() * ga_z[(*at, col)] * c_eff).real, len(params))
    return now, cost + penalty, np.where(hi > 0, gradient, 0.0)


def _penalty(loops, signed, stable=True):
    """Margins of loops [groups, cases, B, M] (the robust cases, then the cross cases), the margin penalty of the loss, and its G.

    Returns the exact pm, gm, pm_cross, gm_cross and stability [B] (as check), the penalty [B] and G by the loops
    as (row of loops.reshape(-1, M), column, G): the entries that are not zero.
    """
    groups, cases, b, m = loops.shape
    pm, gm, stable, soft_pm, soft_gm, g_pm, g_gm = _margins_with_slopes(loops.reshape(-1, m), signed, stable)
    pm, gm, soft_pm, soft_gm = (x.reshape(groups, cases, b) for x in (pm, gm, soft_pm, soft_gm))
    pm, gm = pm.min(1), gm.min(1)
    pm_c, gm_c = (pm[1], gm[1]) if groups > 1 else (np.full(b, 180.0), np.full(b, 60.0))
    penalty = np.zeros(b)
    targets = ((PM_TARGET, GM_TARGET), (PM_CROSS_TARGET, GM_CROSS_TARGET))
    rows, cols, values = [], [], []
    for k, (value, (r, col, g_a, g_b)) in enumerate(((soft_pm, g_pm), (soft_gm, g_gm))):
        weight = np.zeros((groups, cases, b))  # G of the penalty by each soft margin
        for group in range(groups):
            target = targets[group][k]
            low = _soft_min(value[group].T, SOFT)  # soft minimum over the cases, as worst_margins
            short = np.clip((target - low) / target, 0, None)
            penalty += W_MARGIN * short**2
            w = np.exp((low - value[group]) / SOFT)
            weight[group] = -2 * W_MARGIN * short / target * w / w.sum(0)
        f = weight.ravel()[r]
        rows += [r, r]
        cols += [col, col + 1]
        values += [f * g_a, f * g_b]
    return pm[0], gm[0], pm_c, gm_c, None if stable is None else stable.reshape(groups, cases, b).all((0, 1)), penalty, tuple(np.concatenate(x) for x in (rows, cols, values))


def tune(p: Plant, init=None, iters=400, pair=None, q: Problem | None = None, device=None, progress=None, bounds_override=None) -> Tuned:
    """Optimize every plant in the batch.

    init: [B, 6] start parameters, default initial_guess.
    pair: [B] index of the same axis at the other mass case; then the cross-case limits also apply.
    q: a prepared problem for p (coupled.Coupling.problem); pair is then not used.
    device: a PyTorch device for the gradients of a large batch (a GPU). progress: a function that gets the completed fraction.
    bounds_override: optional (lo, hi) arrays [B, 6] replacing default multirotor bounds.
    """
    q = problem(p, pair) if q is None else q
    step = q.step
    if device and device != "cpu":
        q_device = _on_device(q, device)
        gradient = lambda z: _backward(q_device, z, hi, device)
        step = None
    elif step is None:
        fold = _fold(q)
        step = lambda params, hi: _step(q, fold, params, hi)
    lo, hi = bounds(p.yaw, _yaw_d(p)) if bounds_override is None else bounds_override
    snap = lambda z: np.clip(np.round(z / GRID) * GRID, z_lo, z_hi)  # on the grid, and inside the bounds
    z_lo, z_hi = encode(lo, lo, hi), encode(hi, lo, hi)
    z = snap(encode(initial_guess(p, q.dt) if init is None else init, lo, hi))
    mean, square = np.zeros_like(z), np.zeros_like(z)  # Adam

    history = []
    for it in range(iters + 1):
        if step is None:
            now = check(p, decode(z, hi), q=q, contour=False)
        else:
            now, _, g = step(decode(z, hi), hi)
        now.ok = now.ok & np.isfinite(now.cost)
        history.append(now)
        if it == iters:
            break
        if progress:
            progress(it / iters)
        g = gradient(z) if step is None else g
        g = np.where(np.isfinite(g), g, 0.0)
        mean, square = 0.9 * mean + 0.1 * g, 0.999 * square + 0.001 * g**2
        rate = LEARNING_RATE / 20 + (LEARNING_RATE - LEARNING_RATE / 20) * (1 + math.cos(math.pi * it / iters)) / 2  # cosine decay
        move = rate * (mean / (1 - 0.9 ** (it + 1))) / (np.sqrt(square / (1 - 0.999 ** (it + 1))) + 1e-8)
        z = snap(z - move)
    return _best(history, q)


def _best(history: list[Tuned], q: Problem) -> Tuned:
    """For each flight condition (q.together plants): the iteration inside the limits with the lowest cost, else the last one.

    q.stable is the slowest check, so it runs on the candidates only, lowest cost first: one call if the best candidate is stable.
    """
    k = q.together
    group = lambda x: x.reshape(-1, k)
    ok = np.array([group(h.ok).all(1) for h in history])  # [iterations, conditions]
    cost = np.array([group(h.cost).sum(1) for h in history])
    queues = [sorted(np.flatnonzero(ok[:, g]), key=lambda t: cost[t, g]) for g in range(ok.shape[1])]  # stable sort: the first of equal costs
    chosen, found = np.full(ok.shape[1], len(history) - 1), np.zeros(ok.shape[1], bool)
    while tries := {g: queue.pop(0) for g, queue in enumerate(queues) if queue and not found[g]}:
        params = history[-1].params.copy()
        for g, t in tries.items():
            params[g * k:(g + 1) * k] = history[t].params[g * k:(g + 1) * k]
        stable = np.ones(len(tries), bool) if q.stable is None else group(q.stable(params)).all(1)[list(tries)]
        for (g, t), good in zip(tries.items(), stable):
            chosen[g], found[g] = (t, True) if good else (chosen[g], False)
    rows = chosen.repeat(k)
    best = Tuned(*(np.array([getattr(history[t], f.name)[r] for r, t in enumerate(rows)]) for f in fields(Tuned)))
    if q.stable is not None and not found.all():  # the last iteration with its own stability
        best.ok = np.where(found.repeat(k), True, history[-1].ok & q.stable(history[-1].params))
    return best


def axis_plants(vehicle, case, delay=NOMINAL_DELAY) -> Plant:
    """Roll, pitch and yaw plants [3] of a physics.Vehicle at one physics.MassCase."""
    t = lambda x: np.broadcast_to(np.asarray(x, dtype=float), 3).copy()
    tau_m = getattr(case, "tau_axes", None)
    damping = getattr(case, "damping", None)
    ff = getattr(case, "ff", None)
    flap = getattr(case, "tau_flap", None)
    return Plant(
        ka=t(case.ka), tau_m=t(case.tau_m if tau_m is None else tau_m), tau_z=t([0.0, 0.0, case.tau_z]), delay=t(delay), sat=t(case.sat),
        gyro_hz=t(vehicle.gyro_filter_hz), notch_hz=t(np.clip(case.hover_hz, 10.0, 495.0)), fltt_hz=t(vehicle.target_filter_hz()),
        acc_max=t(accel_limits(case)), flex_hz=t(vehicle.spec.bending_hz or FLEX_HZ_M / vehicle.arm_length), flex_gain=t(0.0),
        yaw=np.array([False, False, True]),
        damping=None if damping is None else t(damping),
        ff=None if ff is None else t(ff),
        tau_flap=None if flap is None else t(flap),
    )
