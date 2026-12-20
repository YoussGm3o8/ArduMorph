"""Single-axis ArduCopter 4.7 attitude loop and airframe plant, batched.

Controller: AC_PID::update_all, the angle P loop with sqrt_controller and the
stabilize input shaping, at the 400 Hz loop rate.
Plant: thrust lag, rigid body, one arm bending mode, harmonic notch and gyro
low-pass. It is linear between loop steps, so it is discretized exactly.

The plant is in numpy. The functions of the tuned parameters (alpha, controller, loop_gain) also take PyTorch tensors:
the optimizer can then get its gradients from PyTorch (tune.py).

# ponytail: one axis at a time, no cross-axis coupling. The 6-DoF SITL plant (sitl.py) checks coupling.
# ponytail: notch and gyro low-pass use their analog prototypes; add the sampled filters if a board runs them near crossover.
"""

import functools
import math
import sys
from dataclasses import dataclass, fields, replace

import numpy as np

DT = 1 / 400
FLEX_DAMPING = 0.03
FLEX_GAIN = -3.0  # peak of the bending mode over the rigid response, out of phase
NOTCH_A2 = 10 ** (-40 / 20)  # INS_HNTCH_ATT = 40 dB
NOTCH_Q = math.sqrt(16 / 9) / (16 / 9 - 1)  # INS_HNTCH_BW = FREQ / 2
INPUT_TC = 0.15  # ATC_INPUT_TC
HISTORY = 6  # command samples kept for the transport delay


def library(x):
    """The array library of x: numpy or torch."""
    return np if isinstance(x, (np.ndarray, np.generic)) else sys.modules["torch"]


def like(x, reference):
    """The array x in the library and on the device of reference."""
    return x if library(reference) is np else sys.modules["torch"].as_tensor(x, device=reference.device)


# state index: thrust (or blade flap), rate, angle, flex, flex rate, notch, notch rate, low-pass, low-pass rate, servo, angle to the airflow
M_, W_, TH_, Q_, QD_, V_, VD_, L_, LD_, S_, AF_ = range(11)
N_STATES = 11


@dataclass
class Plant:
    """One control axis of one vehicle at one mass. Every field is an array of shape [B]."""

    ka: np.ndarray  # rad/s^2 per unit command
    tau_m: np.ndarray  # s, thrust lag
    tau_z: np.ndarray  # s, torque lead (yaw rotor inertia), 0 for roll and pitch
    delay: np.ndarray  # s, command to thrust transport delay
    sat: np.ndarray  # command limit
    gyro_hz: np.ndarray  # INS_GYRO_FILTER
    notch_hz: np.ndarray  # harmonic notch centre
    fltt_hz: np.ndarray  # ATC_RAT_x_FLTT
    acc_max: np.ndarray  # rad/s^2, ATC_ACC_x_MAX
    flex_hz: np.ndarray  # bending mode, used when flex_gain != 0
    flex_gain: np.ndarray
    yaw: np.ndarray  # bool
    damping: np.ndarray | None = None  # 1/s, natural rate damping (helicopters and fixed-wing)
    stiffness: np.ndarray | None = None  # rad^2/s^2, aerodynamic restoring stiffness (-M_alpha / Iyy, -N_beta / Izz)
    # 1/s, rate at which the flight path follows the body (lift slope / (mass x airspeed)): the stiffness acts on the angle to the
    # airflow, which goes back to trim at this rate, not on the attitude. None or 0: the flight path does not move
    path_rate: np.ndarray | None = None
    ff: np.ndarray | None = None  # fixed rate feedforward gain included in closed-loop margin and cost checks
    # s, blade flapping lag of a helicopter rotor (0: none). The servo lag is then tau_m - tau_flap, and the damping acts
    # through the tip-path plane: tau_flap * dflap/dt = servo - flap - damping / ka * rate (sitl._HeliRotor)
    tau_flap: np.ndarray | None = None

    def __getitem__(self, idx):
        opt = ("damping", "stiffness", "path_rate", "ff", "tau_flap")
        return Plant(*(None if f.name in opt and getattr(self, f.name) is None else getattr(self, f.name)[idx] for f in fields(self)))

    def __len__(self):
        return len(self.ka)

    @staticmethod
    def cat(plants):
        opt = ("damping", "stiffness", "path_rate", "ff", "tau_flap")
        vals = []
        for f in fields(Plant):
            if f.name in opt:
                has = any(getattr(p, f.name) is not None for p in plants)
                vals.append(np.concatenate([np.zeros(len(p)) if getattr(p, f.name) is None else getattr(p, f.name) for p in plants]) if has else None)
            else:
                vals.append(np.concatenate([getattr(p, f.name) for p in plants]))
        return Plant(*vals)

    replace = replace  # plant.replace(field=value) is a changed copy


@dataclass
class Discrete:
    """x[k+1] = a x[k] + b_old u[k-n-1] + b_new u[k-n] + b_dist d[k] + b_noise n[k]."""

    a: np.ndarray  # [B, N_STATES, N_STATES]
    b_old: np.ndarray  # [B, N_STATES]
    b_new: np.ndarray
    b_dist: np.ndarray
    b_noise: np.ndarray
    steps: np.ndarray  # [B] whole loop steps of delay


def expm(a):
    """Matrix exponential of a stack of matrices [..., n, n]: scaling and squaring of the Taylor series."""
    scale = max(0, math.ceil(math.log2(max(float(np.abs(a).sum(-1).max()), 1e-9))) + 2)
    x = a / 2.0**scale
    term = out = np.broadcast_to(np.eye(a.shape[-1]), a.shape)
    for k in range(1, 15):
        term = term @ x / k
        out = out + term
    for _ in range(scale):
        out = out @ out
    return out


def discretize(p: Plant, dt: float = DT) -> Discrete:
    b = len(p)
    a = np.zeros((b, N_STATES + 3, N_STATES + 3))  # states + 3 held inputs (u, d, n)
    u, d, n = N_STATES, N_STATES + 1, N_STATES + 2
    ka, tau = p.ka, p.tau_m
    lead = p.tau_z / tau
    flap = np.zeros(b) if p.tau_flap is None else p.tau_flap
    has_flap = flap > 0
    servo = np.where(has_flap, np.maximum(tau - flap, 1e-3), 1.0)
    wf = 2 * math.pi * p.flex_hz
    has_notch = p.notch_hz > 0
    w0 = np.where(has_notch, 2 * math.pi * p.notch_hz, 0.0)
    wc = 2 * math.pi * p.gyro_hz
    gf = 2 * FLEX_DAMPING * p.flex_gain

    a[:, S_, S_], a[:, S_, u] = -1 / servo, np.where(has_flap, 1 / servo, 0.0)  # without a flap the servo state is unused
    tau_in = np.where(has_flap, flap, tau)
    a[:, M_, M_] = -1 / tau_in
    a[:, M_, u], a[:, M_, S_] = np.where(has_flap, 0.0, 1 / tau_in), np.where(has_flap, 1 / tau_in, 0.0)
    accel = {M_: ka * (1 - lead), u: ka * lead}  # angular acceleration from thrust state and command
    for col, val in accel.items():
        a[:, W_, col] = val
        a[:, QD_, col] = gf * val
    if p.damping is not None:
        a[:, W_, W_] = np.where(has_flap, 0.0, -p.damping)
        a[:, M_, W_] = np.where(has_flap, -p.damping / (ka * np.where(has_flap, flap, 1.0)), 0.0)
    if p.stiffness is not None:
        a[:, W_, AF_] = -p.stiffness
        a[:, AF_, W_] = 1.0
        a[:, AF_, AF_] = 0.0 if p.path_rate is None else -p.path_rate
    a[:, W_, d] = 1.0
    a[:, TH_, W_] = 1.0
    a[:, Q_, QD_] = 1.0
    a[:, QD_, Q_], a[:, QD_, QD_] = -wf**2, a[:, QD_, QD_] - 2 * FLEX_DAMPING * wf
    raw = {W_: 1.0, QD_: 1.0, n: 1.0}  # raw gyro = rigid rate + bending rate + noise
    a[:, V_, VD_] = np.where(has_notch, 1.0, 0.0)
    a[:, VD_, V_], a[:, VD_, VD_] = -w0**2, np.where(has_notch, -w0 / NOTCH_Q, -1.0)
    notch_gain = np.where(has_notch, (NOTCH_A2 - 1) * w0 / NOTCH_Q, 0.0)  # notch output = raw + notch_gain * vd
    a[:, L_, LD_] = 1.0
    a[:, LD_, L_], a[:, LD_, LD_] = -wc**2, -math.sqrt(2) * wc
    for col, val in raw.items():
        a[:, VD_, col] = a[:, VD_, col] + np.where(has_notch, val, 0.0)
        a[:, LD_, col] = a[:, LD_, col] + wc**2 * val
    a[:, LD_, VD_] = a[:, LD_, VD_] + wc**2 * notch_gain

    steps = np.floor(p.delay / dt)
    frac = p.delay - steps * dt
    full = expm(a * dt)
    late = expm(a * (dt - frac)[:, None, None])  # part of the step that sees the new command
    early = expm(a * frac[:, None, None])
    k = N_STATES
    b_new = late[:, :k, u]
    b_old = np.einsum("bij,bj->bi", late[:, :k, :k], early[:, :k, u])
    return Discrete(full[:, :k, :k], b_old, b_new, full[:, :k, d], full[:, :k, n], steps.astype(int))


def alpha(hz, dt: float = DT):
    """AC_PID low-pass coefficient; 0 Hz disables the filter."""
    x = 2 * math.pi * dt * hz
    return x / (1 + x) + (hz <= 0)


def sqrt_controller(error, p, second_ord_lim, dt: float = DT):
    """AP_Math sqrt_controller with p > 0 and second_ord_lim > 0."""
    linear_dist = second_ord_lim / p**2
    size = np.abs(error)
    root = np.sqrt(np.maximum(2 * second_ord_lim * (size - linear_dist / 2), 1e-12))
    rate = np.where(size > linear_dist, np.sign(error) * root, error * p)
    return np.clip(rate, -size / dt, size / dt)


def angle_accel_limit(p: Plant):
    """Acceleration limit of the angle P loop: ATC_ACC_x_MAX / 2 inside the firmware bounds."""
    lo, hi = np.where(p.yaw, math.radians(10.0), math.radians(40.0)), np.where(p.yaw, math.radians(120.0), math.radians(720.0))
    return np.clip(p.acc_max / 2, lo, hi)


def shape(p: Plant, command, dt: float = DT):
    """Stabilize-mode input shaping of an angle demand [B, T]. Returns target angle and feedforward rate [B, T]."""
    out = np.stack([_shape(acc, row.tobytes(), dt) for acc, row in zip(p.acc_max.tolist(), np.asarray(command, float))], 1)
    return out[0], out[1]


@functools.lru_cache(maxsize=64)
def _shape(acc, command: bytes, dt: float = DT):
    """shape() of one plant, with Python floats: a loop over time steps, faster than numpy on one value. Same steps as sqrt_controller."""
    p, angle, rate, out = 1 / INPUT_TC, 0.0, 0.0, []
    linear_dist = acc / p**2
    for c in np.frombuffer(command).tolist():
        angle = angle + rate * dt
        error = c - angle
        size = abs(error)
        desired = math.copysign(math.sqrt(max(2 * acc * (size - linear_dist / 2), 1e-12)), error) if size > linear_dist else error * p
        desired = min(max(desired, -size / dt), size / dt)
        rate = min(max(desired, rate - acc * dt), rate + acc * dt)
        out.append((angle, rate))
    return np.array(out).T


def rollout(p: Plant, d: Discrete, params, shaped_angle, shaped_rate, disturbance, noise, dt: float = DT, angle_delay_steps: int | None = None):
    """Run the closed loop in time.

    params: [B, 6] = rate P, I, D, FLTD (Hz), FLTE (Hz), angle P (optional 7th col: rate FF).
    shaped_angle, shaped_rate: output of shape(). disturbance: [B, T] rad/s^2. noise: [B, T] rad/s on the raw gyro.
    angle_delay_steps: override outer angle-to-rate delay steps (0 for ArduPlane fixed-wing same-step execution).
    Returns angle error, rate error, command and filtered gyro rate, each [B, T].
    """
    kp, ki, kd, fltd, flte, ang_p = params[:, :6].T
    ff = params[:, 6] if params.shape[1] > 6 else (p.ff if p.ff is not None else 0.0)
    a_t, a_e, a_d = alpha(p.fltt_hz, dt), alpha(flte, dt), alpha(fltd, dt)
    acc_ctl = angle_accel_limit(p)
    b, steps = shaped_angle.shape
    angle_steps = (max(1, round(DT / dt)) if dt < DT else 1) if angle_delay_steps is None else angle_delay_steps
    target_f = error_f = deriv = integ = np.zeros(b)
    rt_hist = np.zeros((max(angle_steps, 1), b))
    x = np.zeros((b, N_STATES))
    hist_len = max(HISTORY, int(d.steps.max()) + 2)
    hist = np.zeros((b, hist_len))
    rows = np.arange(b)
    out = np.empty((4, b, steps))
    for k in range(steps):
        gyro, angle = x[:, L_], x[:, TH_]
        angle_error = shaped_angle[:, k] - angle
        if angle_steps == 0:
            rate_target = sqrt_controller(angle_error, ang_p, acc_ctl, dt) + shaped_rate[:, k]
        else:
            rate_target = rt_hist[0]

        # rate loop (AC_PID::update_all)
        target_f = target_f + a_t * (rate_target - target_f)
        error_last = error_f
        error_f = error_f + a_e * (target_f - gyro - error_f)
        deriv = deriv + a_d * ((error_f - error_last) / dt - deriv)
        pd = error_f * kp + deriv * kd + target_f * ff
        limited = np.abs(pd + integ) >= p.sat
        grow = ~limited | (integ * error_f < 0)
        integ = np.where(grow, np.clip(integ + error_f * ki * dt, -0.5, 0.5), integ)  # IMAX = 0.5
        u = np.clip(pd + integ, -p.sat, p.sat)

        out[:, :, k] = angle_error, target_f - gyro, u, gyro
        if angle_steps > 0:
            next_rt = sqrt_controller(angle_error, ang_p, acc_ctl, dt) + shaped_rate[:, k]
            if angle_steps == 1:
                rt_hist[0] = next_rt
            else:
                rt_hist[:-1] = rt_hist[1:]
                rt_hist[-1] = next_rt

        hist = np.concatenate([u[:, None], hist[:, :-1]], axis=1)
        x = (np.einsum("bij,bj->bi", d.a, x)
             + d.b_old * hist[rows, d.steps + 1, None] + d.b_new * hist[rows, d.steps, None]
             + d.b_dist * disturbance[:, k, None] + d.b_noise * noise[:, k, None])
    return tuple(out)


@dataclass
class Response:
    """Frequency response of the sampled plant, each [B, M]: input (command, disturbance, noise) to gyro or angle."""

    u_gyro: np.ndarray
    u_angle: np.ndarray
    d_gyro: np.ndarray
    d_angle: np.ndarray
    n_gyro: np.ndarray

    def map(self, change):
        return Response(*(change(getattr(self, f.name)) for f in fields(self)))


CACHE = 2048  # plants x points in one part of plant_response
# The states feed forward in this order: a and the discrete a are block lower triangular with these diagonal blocks.
# A blade flap couples thrust (flap), rate and angle into one block.
BLOCKS = ([S_], [M_], [W_, AF_], [TH_], [Q_, QD_], [V_, VD_], [L_, LD_])
BLOCKS_FLAP = ([S_], [M_, W_, TH_], [Q_, QD_], [V_, VD_], [L_, LD_])


def plant_response(d: Discrete, z, disturbance=True) -> Response:
    """z: [M] complex points on the unit circle. (z I - a) x = input, by forward substitution over BLOCKS.
    disturbance=False: the command only; d_gyro, d_angle and n_gyro are None."""
    a = d.a.T[..., None]  # [N, N, B, 1]: a[j, i] is the entry of row i, column j
    blocks = BLOCKS_FLAP if np.any(d.a[:, M_, W_] != 0) else BLOCKS
    out = []
    for zc in np.array_split(z, math.ceil(len(z) * len(d.a) / CACHE)):  # parts that stay in the processor cache
        n = d.steps[:, None]
        command = d.b_old.T[..., None] * zc ** -(n + 1) + d.b_new.T[..., None] * zc**-n  # [N, B, M]
        inputs = (command, d.b_dist.T[..., None], d.b_noise.T[..., None]) if disturbance else (command,)
        rhs = np.stack(np.broadcast_arrays(*inputs), 1)  # [N, inputs, B, M]
        x = np.zeros_like(rhs)
        done = []
        for block in blocks:
            first = block[0]
            r = [rhs[i] + sum(a[j, i] * x[j] for j in done) for i in block]  # the states before the block
            done += block
            if len(block) == 3:  # (z I - a_block) x = r for each plant and point
                m = np.stack([np.stack([np.broadcast_to((zc if i == k else 0) - a[k, i], r[0].shape[1:]) for k in block], -1) for i in block], -2)
                x[block] = np.moveaxis(np.linalg.solve(m[None], np.moveaxis(np.stack(r), 0, -1)[..., None])[..., 0], -1, 0)
            elif len(block) == 1:
                x[first] = r[0] / (zc - a[first, first])
            else:  # 2 x 2: (z - a00) x0 - a01 x1 = r0, -a10 x0 + (z - a11) x1 = r1
                i, k = block
                det = (zc - a[i, i]) * (zc - a[k, k]) - a[k, i] * a[i, k]
                x[i] = ((zc - a[k, k]) * r[0] + a[k, i] * r[1]) / det
                x[k] = (a[i, k] * r[0] + (zc - a[i, i]) * r[1]) / det
        out.append(x[[L_, TH_]])
    x = np.concatenate(out, -1)  # [2, inputs, B, M]
    return Response(x[0, 0], x[1, 0], *((x[0, 1], x[1, 1], x[0, 2]) if disturbance else (None,) * 3))


def controller(p: Plant, params, z, dt: float = DT, angle_delay_steps: int | None = None):
    """Terms of the control law at z [M]: PID with error filter, target path (FLTT and outer-loop delay), angle P. Each [B, M] or [B, 1]."""
    kp, ki, kd, fltd, flte, ang_p = (params[:, k:k + 1] for k in range(6))
    zi = like(1 / z[None, :], params)
    lowpass = lambda al: al / (1 - (1 - al) * zi)
    pid = (kp + ki * dt / (1 - zi) + kd * lowpass(alpha(fltd, dt)) * (1 - zi) / dt) * lowpass(alpha(flte, dt))
    # Under FSTRATE_ENABLE (dt < DT), only the inner rate PID accelerates while the outer angle P loop stays at 400 Hz (DT).
    # For ArduPlane fixed-wing loops (angle_delay_steps=0), the angle P error feeds rate_target in the same loop step.
    steps = (max(1, round(DT / dt)) if dt < DT else 1) if angle_delay_steps is None else angle_delay_steps
    angle_delay = 1.0 if steps == 0 else zi ** steps
    return pid, lowpass(like(alpha(p.fltt_hz, dt)[:, None], params)) * angle_delay, ang_p


def loop_gain(p: Plant, params, r: Response, z, dt: float = DT, ff=None, angle_delay_steps: int | None = None):
    """Open-loop response with the loop broken at the mixer input and the angle loop closed. [..., B, M]."""
    pid, target_path, ang_p = controller(p, params, z, dt, angle_delay_steps=angle_delay_steps)
    if ff is None:
        ff = params[:, 6:7] if params.shape[1] > 6 else (like(p.ff[:, None], params) if p.ff is not None else 0.0)
    else:
        ff = like(ff, params)
    return pid * like(r.u_gyro, params) + (pid + ff) * target_path * ang_p * like(r.u_angle, params)
