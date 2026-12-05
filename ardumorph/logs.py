"""Dataflash log analysis: tracking metrics and open-loop response from SYSID chirps.

Works on SITL logs and on real flight logs (LOG_BITMASK must include fast attitude and PID).
"""

import math
import os
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
import torch
from pymavlink import DFReader

from . import tune

AXES = ("roll", "pitch", "yaw")
_RATE = {"roll": ("RDes", "R", "ROut"), "pitch": ("PDes", "P", "POut"), "yaw": ("YDes", "Y", "YOut")}
_PID = {"roll": "PIDR", "pitch": "PIDP", "yaw": "PIDY"}  # ArduCopter
_PID_PLANE = {"roll": "PIQR", "pitch": "PIQP", "yaw": "PIQY"}  # QuadPlane; PIDR in a Plane log is the fixed-wing controller


def read(path, types) -> dict:
    """Messages of the given types as {type: {field: array}}; TimeUS becomes t in seconds. Do not change the arrays."""
    return _read(str(path), tuple(types), os.path.getmtime(path))  # the time keeps a new log at an old path out of the cache


@lru_cache(maxsize=8)
def _read(path, types, modified) -> dict:
    log = DFReader.DFReader_binary(path)
    rows = {t: [] for t in types}
    while (m := log.recv_match(type=list(types))) is not None:
        rows[m.get_type()].append(m.to_dict())
    out = {}
    for name, msgs in rows.items():
        if not msgs:
            continue
        fields = [f for f, v in msgs[0].items() if isinstance(v, (int, float))]
        out[name] = {f: np.array([m[f] for m in msgs], dtype=float) for f in fields}
        out[name]["t"] = out[name].pop("TimeUS") * 1e-6
    return out


@dataclass
class AxisData:
    """One control axis at the loop rate. Rates in rad/s, commands in mixer units."""

    t: np.ndarray
    rate_target: np.ndarray  # rate demand before the target filter
    rate: np.ndarray  # gyro rate used by the controller
    pid: np.ndarray  # P + I + D output
    out: np.ndarray  # mixer input: PID output + SYSID injection


def axis_data(path, axis: str, window=None) -> AxisData:
    """window: (start, end) in seconds since boot, default the whole log."""
    log = read(path, ("RATE", _PID[axis], _PID_PLANE[axis]))
    pid_name = _PID_PLANE[axis] if _PID_PLANE[axis] in log else _PID[axis]
    if "RATE" not in log or pid_name not in log:
        raise ValueError(f"the log has no RATE or {pid_name} messages; set LOG_BITMASK bits 0 and 12 (Copter) or 0, 1 and 20 (Plane)")
    rate, pid = log["RATE"], log[pid_name]
    des, act, out = _RATE[axis]
    # RATE and PID rows of one loop have different time stamps on hardware: take the PID row of the same loop
    same_loop = np.searchsorted(pid["t"], rate["t"]).clip(max=len(pid["t"]) - 1)
    pid_sum = (pid["P"] + pid["I"] + pid["D"])[same_loop]
    k = slice(None) if window is None else (rate["t"] >= window[0]) & (rate["t"] <= window[1])
    return AxisData(rate["t"][k], np.radians(rate[des])[k], np.radians(rate[act])[k], pid_sum[k], rate[out][k])


def tracking(data: AxisData) -> dict:
    """Rate tracking error and command noise of a flight segment."""
    error = data.rate_target - data.rate
    return {
        "rate_error_rms_deg_s": float(np.degrees(np.sqrt(np.mean(error**2)))),
        "rate_target_rms_deg_s": float(np.degrees(np.sqrt(np.mean(data.rate_target**2)))),
        "command_step_rms": float(np.sqrt(np.mean(np.diff(data.pid) ** 2))),
    }


class NoChirp(ValueError):
    pass


MAX_DROPPED = 0.01  # largest fraction of lost log rows in a chirp. SITL flights: 1% lost moved a margin by about 2 deg and 1 dB


def open_loop(data: AxisData, chirp, points=100):
    """Open-loop response at the mixer input from a SYSID mixer chirp (SID_AXIS 10 to 12).

    chirp: (SID_F_START_HZ, SID_F_STOP_HZ). The analysis band is 1.5 times the start to 0.9 times the stop frequency.
    The chirp d adds to the PID output u: out = u + d. Then L = -S_du / S_d,out (cross spectra with d as reference),
    averaged in log-spaced frequency bands. Returns frequency (Hz) and complex L.
    """
    band = (1.5 * chirp[0], 0.9 * chirp[1])
    d = data.out - data.pid
    active = np.flatnonzero(np.abs(d) > 1e-6)
    if len(active) < 1000:
        raise NoChirp("the log has no SYSID mixer chirp on this axis")
    sl = slice(active[0], active[-1] + 1)
    t = data.t[sl]
    dt = float(np.median(np.diff(t)))
    grid = np.arange(t[0], t[-1] + 0.5 * dt, dt)  # a logger that is too slow drops rows: put the samples at their times
    if len(t) < (1 - MAX_DROPPED) * len(grid):
        raise ValueError(f"the log lost {100 * (1 - len(t) / len(grid)):.0f}% of the rows in the chirp: fly the chirp again")
    d, u, o = (np.interp(grid, t, x[sl]) for x in (d, data.pid, data.out))
    window = np.hanning(len(grid))
    fd, fu, fo = (np.fft.rfft(window * (x - x.mean())) for x in (d, u, o))
    freq = np.fft.rfftfreq(len(grid), dt)
    edges = np.geomspace(band[0], band[1], points + 1)
    centre, loop = [], []
    for lo, hi in zip(edges[:-1], edges[1:]):
        k = (freq >= lo) & (freq < hi)
        if k.any():
            centre.append(np.sqrt(lo * hi))
            loop.append(-np.sum(np.conj(fd[k]) * fu[k]) / np.sum(np.conj(fd[k]) * fo[k]))
    return np.array(centre), np.array(loop)


class NoCrossover(ValueError):
    """The loop gain does not cross 1 in the measured band."""


def margins(loop) -> tuple[float, float]:
    """Phase margin (deg) and gain margin (dB) of a measured open-loop response.

    The gain margin is infinite when the response does not cross -180 deg in the measured band.
    """
    pm, gm, _ = tune.margins(torch.as_tensor(loop)[None])
    if pm >= 180.0:
        raise NoCrossover("the measured band has no gain crossover: the chirp band does not cover the loop crossover")
    return float(pm), float(gm) if gm < 60.0 else math.inf


RATE_BAND = np.radians(2.0)  # rad/s: smallest rate error band of settle_time


def settle_time(data: AxisData, event: float, before=3.0, after=6.0) -> float:
    """Seconds after `event` until the rate error is back inside its band from before the event, and stays there.

    The band is 1.5 times the largest error before the event, and not less than RATE_BAND.
    """
    error = np.abs(data.rate_target - data.rate)
    band = max(1.5 * error[(data.t > event - before) & (data.t < event)].max(), RATE_BAND)
    late = (data.t > event) & (data.t < event + after) & (error > band)
    if not late.any():
        return 0.0
    last = float(data.t[late].max() - event)
    return math.inf if last > after - 0.1 else last  # still outside the band at the end of the window
