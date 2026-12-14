"""Three-axis loop model for forward flight.

A wing couples the roll, pitch and yaw loops, so one axis cannot be tuned alone.
This module gives, for each axis, the plant that its loop sees when the two other loops are closed:
the response that a one-axis SYSID chirp measures. tune.py then works on that plant as it does in hover.

The sampled single-axis plant of sim.py (motor lag, delay, filters, bending mode) stays as it is.
The rigid body ka / s of each axis is replaced by the 3 x 3 response of the flight.py linear model.
The change is a factor on the frequency response; it goes to 1 above the aerodynamic frequencies.
"""

import atexit
import functools
import math
import operator
import os
import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, fields

import numpy as np

from . import sim, tune
from .flight import POS_P, VEL_P, Trim, altitude_hold
from .physics import ACC_MAX_RANGE, Vehicle, headroom, rotor_omegas, rotor_tau_zs, rotor_taus
from .sim import DT, Plant, library, like


def point_plants(vehicle: Vehicle, case, trim: Trim) -> Plant:
    """Roll, pitch and yaw plants [3] at a trim: authority, motor state, notch and headroom of that flight condition."""
    demand = vehicle.demand(trim.command, trim.throttle)
    omegas = rotor_omegas(vehicle, demand)
    taus = rotor_taus(vehicle, omegas)
    tau_zs = rotor_tau_zs(vehicle, omegas)
    omega = float(np.mean(omegas))
    if vehicle.props is not None or any(r.tau_motor is not None for r in vehicle.spec.rotors):
        taus = np.array([float(r.tau_motor) if r.tau_motor is not None else float(tv) for r, tv in zip(vehicle.spec.rotors, taus)])
        tau_m = np.full(3, float(np.mean(taus)))
        for a in range(3):
            w = np.abs(vehicle.factors[:, a])
            if w.sum() > 0:
                tau_m[a] = float((w @ taus) / w.sum())
    else:
        tau_m = float(np.mean(taus))
    room = headroom(vehicle.factors, demand)
    ka = np.diag(trim.b[3:6, :3])
    base = tune.axis_plants(vehicle, case)
    t = lambda x: np.broadcast_to(np.asarray(x, dtype=float), 3).copy()
    return base.replace(
        ka=t(ka), sat=t(np.minimum(room, 1.0)),
        tau_m=t(tau_m),
        tau_z=t([0.0, 0.0, float(np.mean(tau_zs))]),
        # ESC telemetry: the notch is at the rotor frequency. Throttle notch (INS_HNTCH_MODE 1): the firmware moves it
        # with sqrt(throttle), so in an airflow it is not at the rotor frequency.
        notch_hz=t(np.clip(omega / (2 * math.pi) if vehicle.spec.esc_telemetry
                           else vehicle.min.hover_hz * math.sqrt(max(trim.throttle, 1e-3) / vehicle.min.hover), 10.0, 495.0)),
        acc_max=t(np.minimum(0.5 * ka * room, ACC_MAX_RANGE)),
    )


@dataclass
class Coupled:
    """Responses of N flight conditions on a frequency grid, each [N, M, 3, 3]: row = rate or angle axis, column = input axis."""

    u_gyro: np.ndarray  # mixer command -> filtered gyro
    u_angle: np.ndarray  # mixer command -> angle
    d_gyro: np.ndarray  # angular acceleration disturbance -> filtered gyro
    d_angle: np.ndarray
    n_gyro: np.ndarray  # [N, 3, M] gyro noise -> filtered gyro of the same axis

    def __getitem__(self, idx):
        return Coupled(*(getattr(self, f.name)[idx] for f in fields(self)))


def coupled(plant: Plant, trims: list, z, single: sim.Response | None = None, disturbance=True, dt: float = DT) -> Coupled:
    """plant: [N * 3] point_plants of each trim in trim order, or [cases * N * 3]: robust cases of them. z: [M] complex points.

    single: sim.plant_response of the plant on z, if it is known. disturbance=False: d_gyro and d_angle are None."""
    n, m = len(plant) // 3, len(z)
    single = sim.plant_response(sim.discretize(plant, dt), z) if single is None else single  # [N * 3, M] each
    s = (np.log(z) / dt)[:, None, None]  # the continuous frequency of each point
    rates = np.array([_rates(t, s[:, 0, 0], disturbance) for t in trims])  # [N, M, 3, 6 or 3]
    ka = np.array([np.diag(t.b[3:6, :3]) for t in trims])[:, None, None, :]
    cases = n // len(trims)  # the robust cases have the same rigid body
    factor_u = np.tile(rates[..., :3] * s / ka, (cases, 1, 1, 1))  # 3 x 3 rigid body over ka / s of the input axis
    col = lambda x: x.reshape(n, 3, m).transpose(0, 2, 1)[:, :, None, :]  # [N * 3, M] of the input axis -> [N, M, 1, 3]
    d_gyro = d_angle = None
    if disturbance:
        factor_d = np.tile(rates[..., 3:] * s, (cases, 1, 1, 1))  # over 1 / s
        d_gyro, d_angle = factor_d * col(single.d_gyro), factor_d * col(single.d_angle)
    n_gyro = None if single.n_gyro is None else single.n_gyro.reshape(n, 3, m)
    return Coupled(factor_u * col(single.u_gyro), factor_u * col(single.u_angle), d_gyro, d_angle, n_gyro)


def _rates(t: Trim, s, disturbance):
    """Body rates of the rigid body (s I - a)^-1 b at the continuous frequencies s [M]: [M, 3, inputs]. The inputs are the
    mixer commands and, with disturbance, an angular acceleration on each axis. By the eigenvectors of a when they are
    well conditioned (an error near 1e-12), else by a solve at each frequency."""
    states = len(t.a)
    rhs = np.zeros((states, 6))
    rhs[:, :3] = t.b[:, :3]
    rhs[3:6, 3:] = np.eye(3)
    rhs = rhs if disturbance else rhs[:, :3]
    lam, vec = np.linalg.eig(t.a)
    if np.linalg.cond(vec) > 1e6:
        return np.linalg.solve(s[:, None, None] * np.eye(states) - t.a, rhs)[:, 3:6]
    w = vec[3:6].T[:, :, None] * np.linalg.solve(vec, rhs)[:, None, :]  # [states, 3, inputs]
    return ((1 / (s[:, None] - lam)) @ w.reshape(states, -1)).reshape(len(s), 3, -1)


def _controllers(plant: Plant, params, z, n, dt: float = DT):
    """PID and angle path gain of each axis, each [N, M, 3]."""
    pid, path, ang_p = sim.controller(plant, params, z, dt)
    return tuple(x.reshape(n, 3, -1).swapaxes(1, 2) for x in (pid, path * ang_p))


def effective(c: Coupled, plant: Plant, params, z, dt: float = DT) -> sim.Response:
    """The plant of each axis with the two other loops closed: what a one-axis SYSID chirp measures.

    plant: [N * 3], gives the target filter of the controllers. params: [N * 3, 6]. Returns [N * 3, M] fields.
    """
    n, xp = len(c.u_gyro), library(params)
    c = Coupled(*(like(getattr(c, f.name), params) for f in fields(c)))
    pid, gain = _controllers(plant, params, z, n, dt)
    out = {f.name: [] for f in fields(sim.Response)}
    for i in range(3):
        o = [j for j in range(3) if j != i]
        k = pid[:, :, o]  # [N, M, 2] controllers of the other axes
        # what the other controllers see: gyro + path * angle P * angle
        seen = lambda gyro, angle: gyro[:, :, o] + gain[:, :, o][..., None] * angle[:, :, o]  # [N, M, 2, 3]
        seen_u, seen_d = seen(c.u_gyro, c.u_angle), seen(c.d_gyro, c.d_angle)
        # the other loops: u_o = -K v_o and v_o = V u_o + (response to the input of axis i), so u_o = -(I + K V)^-1 K (that response)
        closed = xp.linalg.inv(xp.eye(2) + k[..., None] * seen_u[..., o]) * k[:, :, None, :]
        reduce = lambda direct, to_others, from_o: direct - xp.einsum("nmj,nmjk,nmk->nm", from_o, closed, to_others)
        for name, y, x in (("u_gyro", c.u_gyro, seen_u), ("u_angle", c.u_angle, seen_u), ("d_gyro", c.d_gyro, seen_d), ("d_angle", c.d_angle, seen_d)):
            source = c.u_gyro if "gyro" in name else c.u_angle  # response of this axis to the commands of the other axes
            out[name].append(reduce(y[:, :, i, i], x[..., i], source[:, :, i][..., o]))
        out["n_gyro"].append(c.n_gyro[:, i])
    return sim.Response(*(xp.stack(out[f.name], 1).reshape(3 * n, -1) for f in fields(sim.Response)))


# Stability of the three closed loops together, by the Nyquist criterion for the determinant of (1 + loop matrix).
# The contour is a circle a little outside the unit circle, so the integrators of the loop are inside it.
_MARGIN = 1e-4  # a pole counts as unstable when it grows faster than _MARGIN / DT = 0.04 1/s
ZS = (1 + _MARGIN) * np.exp(1j * np.geomspace(1e-7, math.pi, 2400))


def unstable_poles(trims: list, dt: float = DT) -> np.ndarray:
    """[N] number of poles of each linear model that grow faster than the margin of the contour."""
    return np.array([int((np.linalg.eigvals(t.a).real > math.log1p(_MARGIN) / dt).sum()) for t in trims])


def stable(c: Coupled, plant: Plant, params, poles, cases=1, dt: float = DT) -> np.ndarray:
    """[N] bool. c: the coupled responses on ZS. poles: unstable_poles of the same trims.
    cases: c has this number of robust cases of the plant and the params, one after the other."""
    pid, path, ang_p = sim.controller(plant, params, ZS, dt)
    pid, gain = (np.tile(x.reshape(-1, 3, len(ZS)).swapaxes(0, 1), (1, cases, 1)) for x in (pid, path * ang_p))  # [axis, N, M]
    m = [[(i == j) + (c.u_gyro[..., i, j] + gain[i] * c.u_angle[..., i, j]) * pid[j] for j in range(3)] for i in range(3)]  # I + loops
    det = sum(m[0][j] * (m[1][(j + 1) % 3] * m[2][(j + 2) % 3] - m[1][(j + 2) % 3] * m[2][(j + 1) % 3]) for j in range(3))
    turns = np.angle(det[:, 1:] / det[:, :-1]).sum(1) / math.pi  # encirclements of 0: the lower half of the contour mirrors the upper half
    return np.abs(turns - poles) < 0.25


# b x b matrices (b = 1, 2 or 3) as lists of rows of arrays: each entry is one contiguous array.
# Two times faster than einsum on arrays [b, b, ...], and the inverse four times faster than numpy's.
def _mul(a, b):
    return [[functools.reduce(operator.add, (a[i][k] * b[k][j] for k in range(len(b)))) for j in range(len(b[0]))] for i in range(len(a))]


def _transpose(a):
    return [list(row) for row in zip(*a)]


def _inv(a):
    """Inverse by the adjugate."""
    b = len(a)
    if b == 1:
        return [[1 / a[0][0]]]
    if b == 2:
        d = 1 / (a[0][0] * a[1][1] - a[0][1] * a[1][0])
        return [[a[1][1] * d, -a[0][1] * d], [-a[1][0] * d, a[0][0] * d]]
    at = lambda i, j: a[i % 3][j % 3]
    cofactor = [[at(i + 1, j + 1) * at(i + 2, j + 2) - at(i + 1, j + 2) * at(i + 2, j + 1) for j in range(3)] for i in range(3)]
    d = 1 / (a[0][0] * cofactor[0][0] + a[0][1] * cofactor[0][1] + a[0][2] * cofactor[0][2])
    return [[cofactor[j][i] * d for j in range(3)] for i in range(3)]


def _matrices(c: Coupled, axes):
    """u_gyro, u_angle, d_gyro, d_angle of the axes (a list), each entry [N, M]."""
    return [[[np.ascontiguousarray(x[..., i, j]) for j in axes] for i in axes] for x in (c.u_gyro, c.u_angle, c.d_gyro, c.d_angle)]


CHUNK = 6  # flight conditions in one part of the tuner step (Coupling.problem)
_THREADS: ThreadPoolExecutor | None = None


def _get_threads() -> ThreadPoolExecutor | None:
    """Lazily initialize the worker pool (disabled on Emscripten/Pyodide) and register clean exit shutdown."""
    global _THREADS
    if sys.platform == "emscripten":
        return None
    if _THREADS is None:
        _THREADS = ThreadPoolExecutor(os.cpu_count())
        atexit.register(_THREADS.shutdown, wait=False)
    return _THREADS


class Coupling:
    """The tuning problem of one vehicle at N flight conditions, with the three loops of each condition coupled."""

    def __init__(self, vehicle: Vehicle, points: list, pair=None, hold=True, like=None, pos_p: float = POS_P, vel_p: float = VEL_P):
        """points: (physics.MassCase, flight.Trim) of each condition. pair: [N] index of the condition with the other mass, or None.

        hold: the model has the altitude hold of the firmware (QHOVER, QLOITER). False: the throttle is fixed.
        like: a Coupling of the same points: its responses of the single axes are the same.
        pos_p, vel_p: vertical position/velocity P gains (Q_P_D_POS_P, Q_P_D_VEL_P) used when hold=True.
        """
        self.dt = vehicle.dt
        _, self._z, self._z_fft, zi_z, i_z, d_z, zi_fft, i_fft, d_fft, self._bin_w, self._steps, self._ref_steps = tune._grid(self.dt)
        self._pre_z = (zi_z, i_z, d_z)
        self._pre_fft = (zi_fft, i_fft, d_fft)
        trims = [altitude_hold(vehicle, t, pos_p=pos_p, vel_p=vel_p) if hold else t for _, t in points]
        self.plant = Plant.cat([point_plants(vehicle, case, t) for case, t in points])  # [N * 3]
        cases = tune.robust_cases(self.plant, self.dt)
        self.cases = len(cases) // len(self.plant)
        self._trims = trims
        self._cases = cases
        self._like = like
        self._contour = None
        if like:
            self.single = like.single
        else:
            d = sim.discretize(cases, self.dt)
            self.single = (sim.plant_response(d, self._z), sim.plant_response(sim.discretize(self.plant, self.dt), self._z_fft), None)
        self.robust = coupled(cases, trims, self._z, self.single[0], dt=self.dt)
        self.nominal = coupled(self.plant, trims, self._z_fft, self.single[1], dt=self.dt)
        self.poles = unstable_poles(trims, dt=self.dt)
        self.pair = None if pair is None else np.asarray(pair)

    @property
    def contour(self):
        if self._contour is None:
            single_zs = self._like.single[2] if (self._like and self._like.single[2] is not None) else None
            if single_zs is None:
                single_zs = sim.plant_response(sim.discretize(self._cases, self.dt), ZS, disturbance=False)
                if self._like is not None:
                    self._like.single = (self._like.single[0], self._like.single[1], single_zs)
                self.single = (self.single[0], self.single[1], single_zs)
            c = coupled(self._cases, self._trims, ZS, single_zs, disturbance=False, dt=self.dt)
            # the same arrays [N, M, 3, 3], in memory as [3, 3, N, M]: stable() then reads each entry as one contiguous array
            entries = lambda x: np.moveaxis(np.ascontiguousarray(np.moveaxis(x, (-2, -1), (0, 1))), (0, 1), (-2, -1))
            self._contour = Coupled(entries(c.u_gyro), entries(c.u_angle), None, None, None)
        return self._contour

    def _many(self, plant_like, params):
        return Plant.cat([plant_like] * self.cases), library(params).tile(params, (self.cases, 1))

    def _every(self, index):
        """Index of the conditions in all robust cases."""
        return np.concatenate([index + k * len(self.poles) for k in range(self.cases)])

    def _robust(self, params, index=None):
        c = self.robust if index is None else self.robust[self._every(index)]
        return effective(c, *self._many(self.plant, params), self._z, dt=self.dt)

    def _stable(self, params):
        n = len(self.poles)
        check = lambda gains: stable(self.contour, self.plant, gains, np.tile(self.poles, self.cases), self.cases, dt=self.dt).reshape(self.cases, n).all(0)
        ok = check(params)
        if self.pair is not None:  # the gains of each condition on the airframe at the other mass: airframe j gets the gains of
            other = np.argsort(self.pair)  # the condition i with pair[i] = j
            ok = ok & check(params.reshape(n, 3, -1)[other].reshape(params.shape))[self.pair]
        return ok.repeat(3)

    def problem(self) -> tune.Problem:
        signals = tune.fft_signals(tune.scenarios(self.plant, self.dt), self.dt)
        cross = None if self.pair is None else (lambda params: self._robust(params, self.pair))
        q = tune.Problem(self.plant, self._robust, cross, lambda params: effective(self.nominal, self.plant, params, self._z_fft, dt=self.dt),
                         *signals, stable=self._stable, together=3, dt=self.dt)
        # A wing that is symmetric left to right: pitch is apart from roll and yaw, and the step works on a 2 x 2 and a 1 x 1 block.
        size = lambda c, i, j: max(np.abs(getattr(c, f)[..., i, j]).max() for f in ("u_gyro", "u_angle", "d_gyro", "d_angle"))
        apart = all(size(c, i, j) <= 1e-8 * size(c, slice(None), slice(None)) for c in (self.nominal, self.robust) for i, j in ((0, 1), (1, 0), (1, 2), (2, 1)))
        n = len(self.poles)
        path = [sim.controller(self.plant, np.zeros((len(self.plant), 6)), z, self.dt)[1] for z in (self._z_fft, self._z)]  # the target filter
        blocks = []
        # the robust cases [group, case, N, M]: group 1 is the cross cases, on the airframe of the other mass
        groups = lambda x: np.stack([x, x[:, self.pair]]) if self.pair is not None else x[None]
        for axes in ([0, 2], [1]) if apart else ([0, 1, 2],):
            ab = range(len(axes))
            nom = _matrices(self.nominal, axes)
            index = lambda x: x.reshape(n, 3, -1)[:, axes].swapaxes(0, 1)  # [3N, M] -> [b, N, M]
            p_fft, p_z = index(path[0]), index(path[1])
            ug, ua, dg, da = nom
            ua_p = [[ua[i][j] * p_fft[i] for j in ab] for i in ab]
            da_p = [[da[i][j] * p_fft[i] for j in ab] for i in ab]
            ug_z, ua_z = [[[groups(x.reshape(self.cases, n, -1)) for x in row] for row in m] for m in _matrices(self.robust, axes)[:2]]
            ua_pz = [[ua_z[i][j] * p_z[i] for j in ab] for i in ab]
            blocks.append((np.array(axes), (ug, ua, dg, da, ua_p, da_p), (ug_z, ua_pz), p_fft,
                           *(index(x) for x in (q.angle, q.rate, q.gust)), self.nominal.n_gyro[:, axes].swapaxes(0, 1)))
        # The loss of a condition depends on its gains only: the step works on chunks of CHUNK conditions, small enough
        # for the processor cache, in threads (numpy works without the global lock).
        chunks = [np.arange(i, min(i + CHUNK, n)) for i in range(0, n, CHUNK)]
        part = lambda x, conds: [part(y, conds) for y in x] if isinstance(x, (list, tuple)) else np.ascontiguousarray(x[..., conds, :])
        chunked = [(conds, [(axes, part(nom, conds), part(rob, conds), *(part(x, conds) for x in rest)) for axes, nom, rob, *rest in blocks]) for conds in chunks]
        q.step = lambda params, hi: self._chunked(chunked, params, hi)
        return q

    def _chunked(self, chunked, params, hi):
        """_step on each chunk of conditions, then the results in one batch."""
        rows = lambda conds: (3 * conds[:, None] + np.arange(3)).ravel()
        run = lambda chunk: self._step(chunk[1], params[rows(chunk[0])], hi[rows(chunk[0])])
        pool = _get_threads() if len(chunked) > 1 else None
        parts = list(pool.map(run, chunked) if pool is not None else map(run, chunked))
        join = np.concatenate  # the chunks are in order
        now = tune.Tuned(*(join([getattr(p[0], f.name) for p in parts]) for f in fields(tune.Tuned)))
        return now, join([p[1] for p in parts]), join([p[2] for p in parts])

    def _step(self, blocks, params, hi):
        """tune._step for coupled loops: exact margins and cost, the loss and its gradient by the optimizer variables.

        The loops of a condition in matrix form: S = Ug + diag(gain) Ua is what the controllers see, K = diag(C) and
        T = (I + K S)^-1. The plant of axis i with the other loops closed (effective) is in T: 1 + C_i S_eff,i = 1 / T_ii.
        Gradient by hand: d(T) = -T d(I + K S) T, then tune._pid_gradient. blocks: the axes that are coupled, and their data (problem).
        """
        k, n = params[:, 5], len(params) // 3
        power = tune.power
        c_fft, terms_fft = tune._pid(params, self._z_fft, self.dt, self._pre_fft)
        c_z, terms_z = tune._pid(params, self._z, self.dt, self._pre_z)
        cost, g_c_fft, g_c_z, g_k = np.zeros(3 * n), np.zeros_like(c_fft), np.zeros_like(c_z), np.zeros(3 * n)
        transient, steady = 1 / (self._steps * self._ref_steps), 2 * tune.GYRO_NOISE**2 / self._steps
        bin_w, w_angle, jitter = self._bin_w, tune.W_ANGLE / tune.ANGLE_STEP**2, tune.W_JITTER * power(1 - 1 / self._z_fft)
        w_rate_base = tune.W_RATE * (sim.INPUT_TC / tune.ANGLE_STEP) ** 2
        loops, saved = None, []
        for axes, nominal, robust, path, qa, qr, qg, ng in blocks:
            rows = 3 * np.arange(n)[None] + axes[:, None]  # [b, N]: the parameter row of each axis
            ug, ua, dg, da, ua_p, da_p = nominal
            ug_z, ua_pz = robust
            loops = np.zeros((*ug_z[0][0].shape[:2], 3 * n, ug_z[0][0].shape[-1]), complex) if loops is None else loops
            if len(axes) == 1:  # a 1 x 1 block: scalar arithmetic, no matrix inverse
                r0, kk = rows[0], k[rows[0]][:, None]
                signals = (qa[0], qr[0], qg[0], ng[0])
                weights = (transient, steady, bin_w, w_angle, jitter, w_rate_base)
                cost[r0], g_c_fft[r0], g_k[r0] = _siso_cost(c_fft[r0], kk, path[0], nominal, signals, weights)
                cz, sz = c_z[r0], ug_z[0][0] + kk * ua_pz[0][0]
                loops[:, :, r0] = cz * sz
                saved.append((r0, cz, sz, ua_pz[0][0], axes[0], True))
                continue

            ab = range(len(axes))
            each = lambda f: [[f(i, j) for j in ab] for i in ab]
            diagonal = lambda f: np.array([f(i) for i in ab])  # [b, N, M]
            # cost: performance() of each axis, from the closed loops of the axes of the block
            c, kk = c_fft[rows], k[rows][..., None]
            s, sd = each(lambda i, j: ug[i][j] + kk[i] * ua_p[i][j]), each(lambda i, j: dg[i][j] + kk[i] * da_p[i][j])
            t = _inv(each(lambda i, j: c[i] * s[i][j] + (i == j)))
            w = each(lambda i, j: t[i][j] * c[j])  # T K: an input at a controller -> the commands
            x = _mul(w, sd)
            ratio, theta = diagonal(lambda i: t[i][i]), diagonal(lambda i: sum(ua[i][j] * w[j][i] for j in ab))  # rate error / open loop; error -> angle
            gust_rate = diagonal(lambda i: sd[i][i] - sum(s[i][j] * x[j][i] for j in ab))
            gust_angle = diagonal(lambda i: da[i][i] - sum(ua[i][j] * x[j][i] for j in ab))
            step = path * (kk * qa + qr)
            w_rate = bin_w * (w_rate_base + jitter * power(c))
            error = qa - theta * step
            rate = transient * (power(ratio * step) + power(gust_rate * qg)) + steady * power(ratio * ng)
            cost[rows] = (bin_w * w_angle * (transient * (power(error) + power(gust_angle * qg)) + steady * power(theta * ng)) + w_rate * rate).sum(-1)
            # Back with the conjugate of G (a = conj(G)): a conjugate transpose of G is then a plain transpose, without a copy.
            # a of the cost by each closed-loop term
            a_ratio = 2 * w_rate * ratio.conj() * (transient * power(step) + steady * power(ng))
            a_theta = 2 * bin_w * w_angle * (steady * theta.conj() * power(ng) - transient * error.conj() * step)
            a_gust_rate = 2 * transient * w_rate * gust_rate.conj() * power(qg)
            a_gust_angle = 2 * transient * bin_w * w_angle * gust_angle.conj() * power(qg)
            a_step = 2 * transient * (w_rate * power(ratio) * step.conj() - bin_w * w_angle * error.conj() * theta)
            a_c = list(2 * bin_w * jitter * c.conj() * rate)  # the jitter weight
            # back through ratio = T_ii, theta = (Ua W)_ii, gust_rate = (Sd - S X)_ii, gust_angle = (Da - Ua X)_ii, X = W Sd, W = T K
            a_x = each(lambda i, j: -s[j][i] * a_gust_rate[j] - ua[j][i] * a_gust_angle[j])
            a_sd = _mul(_transpose(w), a_x)
            a_w = [[e + ua[j][i] * a_theta[j] for j, e in enumerate(row)] for i, row in enumerate(_mul(a_x, _transpose(sd)))]
            a_t = each(lambda i, j: a_w[i][j] * c[j] + (a_ratio[i] if i == j else 0))
            tt = _transpose(t)
            a_m = _mul(_mul(tt, a_t), tt)  # T = M^-1, M = I + K S: a of M is -this
            for i in ab:
                a_sd[i][i] += a_gust_rate[i]
                a_c[i] = a_c[i] + sum(t[j][i] * a_w[j][i] - s[i][j] * a_m[i][j] for j in ab)
                a_gain = sum(-ua[i][j] * (x[j][i] * a_gust_rate[i] + c[i] * a_m[i][j]) + da[i][j] * a_sd[i][j] for j in ab)
                g_c_fft[rows[i]] = a_c[i].conj()
                g_k[rows[i]] = ((a_gain * path[i]).real + (a_step[i] * path[i] * qa[i]).real).sum(-1)

            # margins of the robust cases and the cross cases: the loop of axis i is 1 / T_ii - 1
            c = c_z[rows]
            s = each(lambda i, j: ug_z[i][j] + kk[i] * ua_pz[i][j])
            t = _inv(each(lambda i, j: c[i] * s[i][j] + (i == j)))
            for i in ab:
                loops[:, :, rows[i]] = 1 / t[i][i] - 1
            saved.append((rows, ab, c, s, t, ua_pz, axes, False))
        *margins, _, penalty, (row, m, g_l) = tune._penalty(loops, signed=False)
        group, case, r = np.unravel_index(row, loops.shape[:3])  # only these samples have a G
        cond, axis = np.divmod(r, 3)
        for item in saved:
            if item[-1]:  # 1 x 1 SISO block
                r0, cz, sz, uapz, ax, _ = item
                e = axis == ax
                at = (group[e], case[e], cond[e], m[e])
                np.add.at(g_c_z, (r0[cond[e]], m[e]), g_l[e] * sz[at].conj())
                g_k += np.bincount(r0[cond[e]], (g_l[e].conj() * uapz[at] * cz[cond[e], m[e]]).real, len(g_k))
                continue
            rows, ab, c, s, t, ua_pz, axes, _ = item
            for i in ab:  # the G of loops of axis i: back through T_ii = 1 / (1 + L_i), then G of M = -T^H G_T T^H
                e = axis == axes[i]
                at = (group[e], case[e], cond[e], m[e])
                g_t = -g_l[e] / t[i][i][at].conj() ** 2
                for a in ab:
                    g_m = [-t[i][a][at].conj() * g_t * t[b][i][at].conj() for b in ab]  # row a of G of M
                    np.add.at(g_c_z, (rows[a][cond[e]], m[e]), sum(s[a][b][at].conj() * g_m[b] for b in ab))
                    inner = sum(ua_pz[a][b][at].conj() * g_m[b] for b in ab) * c[a][cond[e], m[e]].conj()
                    g_k += np.bincount(rows[a][cond[e]], inner.conj().real, len(g_k))
        gradient = np.concatenate([tune._pid_gradient(g_c_fft, c_fft, terms_fft) + tune._pid_gradient(g_c_z, c_z, terms_z), (k * g_k)[:, None]], 1)
        now = tune.Tuned(params, *margins, tune._inside(*margins, np.ones(len(params), bool)), cost)
        return now, cost + penalty, np.where(hi > 0, gradient, 0.0)


def _siso_cost(c, kk, path, nominal, signals, weights):
    """Cost of a 1 x 1 block and its gradient by C and by the angle P: the scalar case of the matrix step in CoupledProblem._step."""
    ug, ua, dg, da, ua_p, da_p = (m[0][0] for m in nominal)
    qa, qr, qg, ng = signals
    transient, steady, bin_w, w_angle, jitter, w_rate_base = weights
    power = tune.power
    s, sd = ug + kk * ua_p, dg + kk * da_p
    t = 1 / (1 + c * s)
    w = t * c
    x = w * sd
    theta = ua * w
    gust_rate, gust_angle = sd - s * x, da - ua * x
    step = path * (kk * qa + qr)
    w_rate = bin_w * (w_rate_base + jitter * power(c))
    error = qa - theta * step
    rate = transient * (power(t * step) + power(gust_rate * qg)) + steady * power(t * ng)
    cost = (bin_w * w_angle * (transient * (power(error) + power(gust_angle * qg)) + steady * power(theta * ng)) + w_rate * rate).sum(-1)
    a_ratio = 2 * w_rate * t.conj() * (transient * power(step) + steady * power(ng))
    a_theta = 2 * bin_w * w_angle * (steady * theta.conj() * power(ng) - transient * error.conj() * step)
    a_gust_rate = 2 * transient * w_rate * gust_rate.conj() * power(qg)
    a_gust_angle = 2 * transient * bin_w * w_angle * gust_angle.conj() * power(qg)
    a_step = 2 * transient * (w_rate * power(t) * step.conj() - bin_w * w_angle * error.conj() * theta)
    a_x = -s * a_gust_rate - ua * a_gust_angle
    a_sd = w * a_x + a_gust_rate
    a_w = a_x * sd + ua * a_theta
    a_m = t * (a_w * c + a_ratio) * t
    a_c = 2 * bin_w * jitter * c.conj() * rate + t * a_w - s * a_m
    a_gain = -ua * (x * a_gust_rate + c * a_m) + da * a_sd
    g_k = ((a_gain * path).real + (a_step * path * qa).real).sum(-1)
    return cost, a_c.conj(), g_k
