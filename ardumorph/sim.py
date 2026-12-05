"""Single-axis ArduCopter 4.7 attitude loop and airframe plant, batched in PyTorch.

Controller: AC_PID::update_all, the angle P loop with sqrt_controller and the
stabilize input shaping, at the 400 Hz loop rate.
Plant: thrust lag, rigid body, one arm bending mode, harmonic notch and gyro
low-pass. It is linear between loop steps, so it is discretized exactly.

# ponytail: one axis at a time, no cross-axis coupling. The 6-DoF SITL plant (sitl.py) checks coupling.
# ponytail: notch and gyro low-pass use their analog prototypes; add the sampled filters if a board runs them near crossover.
"""

import math
from dataclasses import dataclass, fields

import torch

DT = 1 / 400
FLEX_DAMPING = 0.03
FLEX_GAIN = -3.0  # peak of the bending mode over the rigid response, out of phase
NOTCH_A2 = 10 ** (-40 / 20)  # INS_HNTCH_ATT = 40 dB
NOTCH_Q = math.sqrt(16 / 9) / (16 / 9 - 1)  # INS_HNTCH_BW = FREQ / 2
INPUT_TC = 0.15  # ATC_INPUT_TC
HISTORY = 6  # command samples kept for the transport delay

# state index: thrust, rate, angle, flex, flex rate, notch, notch rate, low-pass, low-pass rate
M_, W_, TH_, Q_, QD_, V_, VD_, L_, LD_ = range(9)


@dataclass
class Plant:
    """One control axis of one vehicle at one mass. Every field is a tensor of shape [B]."""

    ka: torch.Tensor  # rad/s^2 per unit command
    tau_m: torch.Tensor  # s, thrust lag
    tau_z: torch.Tensor  # s, torque lead (yaw rotor inertia), 0 for roll and pitch
    delay: torch.Tensor  # s, command to thrust transport delay
    sat: torch.Tensor  # command limit
    gyro_hz: torch.Tensor  # INS_GYRO_FILTER
    notch_hz: torch.Tensor  # harmonic notch centre
    fltt_hz: torch.Tensor  # ATC_RAT_x_FLTT
    acc_max: torch.Tensor  # rad/s^2, ATC_ACC_x_MAX
    flex_hz: torch.Tensor  # bending mode, used when flex_gain != 0
    flex_gain: torch.Tensor
    yaw: torch.Tensor  # bool

    def to(self, device):
        return Plant(*(getattr(self, f.name).to(device) for f in fields(self)))

    def __getitem__(self, idx):
        return Plant(*(getattr(self, f.name)[idx] for f in fields(self)))

    def __len__(self):
        return len(self.ka)

    @staticmethod
    def cat(plants):
        return Plant(*(torch.cat([getattr(p, f.name) for p in plants]) for f in fields(Plant)))

    def replace(self, **changes):
        return Plant(*(changes.get(f.name, getattr(self, f.name)) for f in fields(self)))


@dataclass
class Discrete:
    """x[k+1] = a x[k] + b_old u[k-n-1] + b_new u[k-n] + b_dist d[k] + b_noise n[k]."""

    a: torch.Tensor  # [B, 9, 9]
    b_old: torch.Tensor  # [B, 9]
    b_new: torch.Tensor
    b_dist: torch.Tensor
    b_noise: torch.Tensor
    steps: torch.Tensor  # [B] whole loop steps of delay


def discretize(p: Plant) -> Discrete:
    f64 = lambda t: t.double()
    b = len(p)
    a = torch.zeros(b, 12, 12, dtype=torch.float64, device=p.ka.device)  # 9 states + 3 held inputs (u, d, n)
    u, d, n = 9, 10, 11
    ka, tau = f64(p.ka), f64(p.tau_m)
    lead = f64(p.tau_z) / tau
    wf = 2 * math.pi * f64(p.flex_hz)
    w0 = 2 * math.pi * f64(p.notch_hz)
    wc = 2 * math.pi * f64(p.gyro_hz)
    gf = 2 * FLEX_DAMPING * f64(p.flex_gain)

    a[:, M_, M_], a[:, M_, u] = -1 / tau, 1 / tau
    accel = {M_: ka * (1 - lead), u: ka * lead}  # angular acceleration from thrust state and command
    for col, val in accel.items():
        a[:, W_, col] = val
        a[:, QD_, col] = gf * val
    a[:, W_, d] = 1.0
    a[:, TH_, W_] = 1.0
    a[:, Q_, QD_] = 1.0
    a[:, QD_, Q_], a[:, QD_, QD_] = -wf**2, a[:, QD_, QD_] - 2 * FLEX_DAMPING * wf
    raw = {W_: 1.0, QD_: 1.0, n: 1.0}  # raw gyro = rigid rate + bending rate + noise
    a[:, V_, VD_] = 1.0
    a[:, VD_, V_], a[:, VD_, VD_] = -w0**2, -w0 / NOTCH_Q
    notch_gain = (NOTCH_A2 - 1) * w0 / NOTCH_Q  # notch output = raw + notch_gain * vd
    a[:, L_, LD_] = 1.0
    a[:, LD_, L_], a[:, LD_, LD_] = -wc**2, -math.sqrt(2) * wc
    for col, val in raw.items():
        a[:, VD_, col] = a[:, VD_, col] + val
        a[:, LD_, col] = a[:, LD_, col] + wc**2 * val
    a[:, LD_, VD_] = a[:, LD_, VD_] + wc**2 * notch_gain

    delay = f64(p.delay)
    steps = torch.floor(delay / DT)
    frac = delay - steps * DT
    full = torch.linalg.matrix_exp(a * DT)
    late = torch.linalg.matrix_exp(a * (DT - frac)[:, None, None])  # part of the step that sees the new command
    early = torch.linalg.matrix_exp(a * frac[:, None, None])
    b_new = late[:, :9, u]
    b_old = torch.einsum("bij,bj->bi", late[:, :9, :9], early[:, :9, u])
    f32 = lambda t: t.float()
    return Discrete(f32(full[:, :9, :9]), f32(b_old), f32(b_new), f32(full[:, :9, d]), f32(full[:, :9, n]), steps.long())


def alpha(hz):
    """AC_PID low-pass coefficient; 0 Hz disables the filter."""
    rc = 1 / (2 * math.pi * hz.clamp(min=1e-6))
    return torch.where(hz > 0, DT / (DT + rc), torch.ones_like(hz))


def sqrt_controller(error, p, second_ord_lim):
    """AP_Math sqrt_controller with p > 0 and second_ord_lim > 0."""
    linear_dist = second_ord_lim / p**2
    root = torch.sqrt((2 * second_ord_lim * (error.abs() - linear_dist / 2)).clamp(min=1e-12))
    rate = torch.where(error.abs() > linear_dist, torch.sign(error) * root, error * p)
    limit = error.abs() / DT
    return torch.maximum(torch.minimum(rate, limit), -limit)


def angle_accel_limit(p: Plant):
    """Acceleration limit of the angle P loop: ATC_ACC_x_MAX / 2 inside the firmware bounds."""
    lo = torch.where(p.yaw, math.radians(10.0), math.radians(40.0))
    hi = torch.where(p.yaw, math.radians(120.0), math.radians(720.0))
    return torch.maximum(torch.minimum(p.acc_max / 2, hi), lo)


def shape(p: Plant, command):
    """Stabilize-mode input shaping of an angle demand [B, T]. Returns target angle and feedforward rate [B, T]."""
    angle = rate = torch.zeros(len(p), device=command.device)
    out = []
    for k in range(command.shape[1]):
        angle = angle + rate * DT
        desired = sqrt_controller(command[:, k] - angle, 1 / INPUT_TC, p.acc_max)
        rate = torch.maximum(torch.minimum(desired, rate + p.acc_max * DT), rate - p.acc_max * DT)
        out.append((angle, rate))
    return tuple(torch.stack(s, dim=1) for s in zip(*out))


def rollout(p: Plant, d: Discrete, params, shaped_angle, shaped_rate, disturbance, noise):
    """Run the closed loop in time.

    params: [B, 6] = rate P, I, D, FLTD (Hz), FLTE (Hz), angle P.
    shaped_angle, shaped_rate: output of shape(). disturbance: [B, T] rad/s^2. noise: [B, T] rad/s on the raw gyro.
    Returns angle error, rate error, command and filtered gyro rate, each [B, T].
    """
    kp, ki, kd, fltd, flte, ang_p = params.unbind(1)
    a_t, a_e, a_d = alpha(p.fltt_hz), alpha(flte), alpha(fltd)
    acc_ctl = angle_accel_limit(p)
    b, steps = shaped_angle.shape
    zero = torch.zeros(b, device=shaped_angle.device)
    x = torch.zeros(b, 9, device=shaped_angle.device)
    hist = torch.zeros(b, HISTORY, device=shaped_angle.device)
    target_f, error_f, deriv, integ, rate_target = zero, zero, zero, zero, zero
    idx_new, idx_old = d.steps[:, None], d.steps[:, None] + 1
    out = []
    for k in range(steps):
        gyro, angle = x[:, L_], x[:, TH_]

        # rate loop (AC_PID::update_all); it uses the rate target of the previous loop
        target_f = target_f + a_t * (rate_target - target_f)
        error_last = error_f
        error_f = error_f + a_e * (target_f - gyro - error_f)
        deriv = deriv + a_d * ((error_f - error_last) / DT - deriv)
        pd = error_f * kp + deriv * kd
        limited = (pd + integ).abs() >= p.sat
        grow = ~limited | (integ * error_f < 0)
        integ = torch.where(grow, (integ + error_f * ki * DT).clamp(-0.5, 0.5), integ)  # IMAX = 0.5
        u = torch.maximum(torch.minimum(pd + integ, p.sat), -p.sat)

        # angle P loop
        angle_error = shaped_angle[:, k] - angle
        out.append((angle_error, target_f - gyro, u, gyro))
        rate_target = sqrt_controller(angle_error, ang_p, acc_ctl) + shaped_rate[:, k]

        hist = torch.cat([u[:, None], hist[:, :-1]], dim=1)
        x = (torch.einsum("bij,bj->bi", d.a, x)
             + d.b_old * hist.gather(1, idx_old) + d.b_new * hist.gather(1, idx_new)
             + d.b_dist * disturbance[:, k, None] + d.b_noise * noise[:, k, None])
    return tuple(torch.stack(s, dim=1) for s in zip(*out))


@dataclass
class Response:
    """Frequency response of the sampled plant, each [B, M]: input (command, disturbance, noise) to gyro or angle."""

    u_gyro: torch.Tensor
    u_angle: torch.Tensor
    d_gyro: torch.Tensor
    d_angle: torch.Tensor
    n_gyro: torch.Tensor


def plant_response(d: Discrete, z) -> Response:
    """z: [M] complex points on the unit circle."""
    a = d.a.to(torch.complex128)
    eye = torch.eye(9, dtype=torch.complex128, device=a.device)
    n = d.steps[:, None, None].double()
    cols = []
    for zc in z.to(torch.complex128).split(64):
        zc = zc[None, :, None]
        command = d.b_old[:, None, :] * zc ** -(n + 1) + d.b_new[:, None, :] * zc**-n
        fixed = lambda b: b[:, None, :].expand(-1, zc.shape[1], -1).to(torch.complex128)
        rhs = torch.stack([command, fixed(d.b_dist), fixed(d.b_noise)], dim=-1)
        cols.append(torch.linalg.solve(zc[..., None] * eye - a[:, None], rhs))
    x = torch.cat(cols, 1).to(z.dtype)  # [B, M, 9, 3]
    return Response(x[:, :, L_, 0], x[:, :, TH_, 0], x[:, :, L_, 1], x[:, :, TH_, 1], x[:, :, L_, 2])


def controller(p: Plant, params, z):
    """Terms of the control law at z [M]: PID with error filter, target path (FLTT and one loop of delay), angle P. Each [B, M] or [B, 1]."""
    real = z.real.dtype  # the closed-loop cost needs double precision at low frequency
    kp, ki, kd, fltd, flte, ang_p = (c[:, None].to(real) for c in params.unbind(1))
    zi = 1 / z[None, :]
    lowpass = lambda al: al / (1 - (1 - al) * zi)
    pid = (kp + ki * DT / (1 - zi) + kd * lowpass(alpha(fltd)) * (1 - zi) / DT) * lowpass(alpha(flte))
    return pid, lowpass(alpha(p.fltt_hz.to(real))[:, None]) * zi, ang_p


def loop_gain(p: Plant, params, r: Response, z):
    """Open-loop response with the loop broken at the mixer input and the angle loop closed. [B, M]."""
    pid, target_path, ang_p = controller(p, params, z)
    return pid * (r.u_gyro + target_path * ang_p * r.u_angle)
