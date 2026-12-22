"""Dataflash log analysis: tracking metrics and open-loop response from SYSID chirps.

Works on SITL logs and on real flight logs (LOG_BITMASK must include fast attitude and PID).
"""

import math
import os
import struct
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np

from . import tune

AXES = ("roll", "pitch", "yaw")
_RATE = {"roll": ("RDes", "R", "ROut"), "pitch": ("PDes", "P", "POut"), "yaw": ("YDes", "Y", "YOut")}
_PID = {"roll": "PIDR", "pitch": "PIDP", "yaw": "PIDY"}  # ArduCopter
_PID_PLANE = {"roll": "PIQR", "pitch": "PIQP", "yaw": "PIQY"}  # QuadPlane; PIDR in a Plane log is the fixed-wing controller


def read(path, types) -> dict:
    """Messages of the given types as {type: {field: array}}; TimeUS becomes t in seconds. Do not change the arrays."""
    return _read(str(path), tuple(types), os.path.getmtime(path))  # the time keeps a new log at an old path out of the cache


# dataflash format characters: numpy type and scale. The types without a scale are text or arrays.
_FORMATS = {"b": ("i1", 1), "B": ("u1", 1), "M": ("u1", 1), "h": ("<i2", 1), "H": ("<u2", 1), "i": ("<i4", 1), "I": ("<u4", 1), "q": ("<i8", 1), "Q": ("<u8", 1),
            "g": ("<f2", 1), "f": ("<f4", 1), "d": ("<f8", 1), "c": ("<i2", 0.01), "C": ("<u2", 0.01), "e": ("<i4", 0.01), "E": ("<u4", 0.01), "L": ("<i4", 1e-7),
            "n": ("S4", None), "N": ("S16", None), "Z": ("S64", None), "a": ("S64", None)}
_SYNC, _FMT, _FMT_SIZE = b"\xa3\x95", 128, 89


def _scan(data: bytes, types: tuple[str, ...]) -> dict:
    """Scan dataflash binary bytes for the requested message types and return {name: (structured_array, scales)}."""
    size, layout, rows = {_FMT: _FMT_SIZE}, {}, {}
    at = 0
    while 0 <= at <= len(data) - 3:
        kind = data[at + 2]
        if data[at:at + 2] != _SYNC or kind not in size:  # bytes that are not a message
            at = data.find(_SYNC, at + 1)
            continue
        if at + size[kind] > len(data):  # the log stops in a message
            break
        if kind == _FMT:
            number, length, name, codes, columns = struct.unpack_from("<BB4s16s64s", data, at + 3)
            name, codes, columns = (x.rstrip(b"\0").decode("ascii", "replace") for x in (name, codes, columns))
            size[number] = max(length, 3)
            columns = columns.split(",")
            if name in types and len(columns) == len(codes) and all(c in _FORMATS for c in codes):
                dtype = np.dtype([(column, _FORMATS[c][0]) for column, c in zip(columns, codes)])
                if dtype.itemsize == length - 3:
                    layout[number], rows[number] = (name, dtype, {column: _FORMATS[c][1] for column, c in zip(columns, codes)}), []
        elif kind in rows:
            rows[kind].append(at + 3)
        at += size[kind]
    raw = np.frombuffer(data, dtype="u1")
    tables = {}
    for number, (name, dtype, scales) in layout.items():
        if rows[number]:
            tables[name] = (raw[np.array(rows[number])[:, None] + np.arange(dtype.itemsize)].copy().view(dtype)[:, 0], scales)
    return tables


@lru_cache(maxsize=2)
def _read(path, types, modified) -> dict:
    out = {}
    for name, (table, scales) in _scan(Path(path).read_bytes(), types).items():
        # numbers scaled; text (n, N, Z) decoded, the null bytes at the end dropped
        fields = {column: table[column] * float(scale) if scale else np.char.decode(table[column], "ascii", "replace") for column, scale in scales.items()}
        if "TimeUS" in fields:
            fields["t"] = fields.pop("TimeUS") * 1e-6
        for arr in fields.values():
            arr.flags.writeable = False
        out[name] = fields
    return out


def read_params(path) -> dict[str, float]:
    """PARM messages in a dataflash log as {name: value}."""
    return dict(_read_params(str(path), os.path.getmtime(path)))


@lru_cache(maxsize=2)
def _read_params(path, modified) -> tuple[tuple[str, float], ...]:
    tables = _scan(Path(path).read_bytes(), ("PARM",))
    if "PARM" not in tables:
        return ()
    table, _ = tables["PARM"]
    names = table.dtype.names or ()
    if "Name" not in names or "Value" not in names:
        return ()
    params = {}
    for raw_name, val in zip(table["Name"], table["Value"]):
        key = bytes(raw_name).rstrip(b"\0").decode("ascii", "replace").strip()
        if key:
            params[key] = float(val)
    return tuple(params.items())


@dataclass
class AxisData:
    """One control axis at the loop rate. Rates in rad/s, commands in mixer units."""

    t: np.ndarray
    rate_target: np.ndarray  # rate demand before the target filter
    rate: np.ndarray  # gyro rate used by the controller
    pid: np.ndarray  # P + I + D + FF output
    out: np.ndarray  # mixer input: PID output + SYSID injection


def axis_data(path, axis: str, window=None) -> AxisData:
    """window: (start, end) in seconds since boot, default the whole log."""
    log = read(path, ("RATE", *_PID.values(), *_PID_PLANE.values()))  # all axes: one pass through the file
    pid_name = (_PID_PLANE if any(name in log for name in _PID_PLANE.values()) else _PID)[axis]
    if "RATE" not in log or pid_name not in log:
        raise ValueError(f"the log has no RATE or {pid_name} messages; set LOG_BITMASK bits 0 and 12 (Copter) or 0, 1 and 20 (Plane)")
    rate, pid = log["RATE"], log[pid_name]
    des, act, out = _RATE[axis]
    # RATE and PID rows of one loop have different time stamps on hardware: take the nearest PID row of the same loop
    right = np.searchsorted(pid["t"], rate["t"]).clip(max=len(pid["t"]) - 1)
    left = np.maximum(right - 1, 0)
    same_loop = np.where(np.abs(pid["t"][left] - rate["t"]) < np.abs(pid["t"][right] - rate["t"]), left, right)
    # the controller output is P + I + D + FF (+ DFF): the rest of the mixer input is the SYSID injection
    pid_sum = sum(pid[k] for k in ("P", "I", "D", "FF", "DFF") if k in pid)[same_loop]
    k = slice(None) if window is None else (rate["t"] >= window[0]) & (rate["t"] <= window[1])
    return AxisData(rate["t"][k], np.radians(rate[des])[k], np.radians(rate[act])[k], pid_sum[k], rate[out][k])


def surface_data(path, axis: str, window=None) -> AxisData:
    """The surface command of a Plane in forward flight, in degrees, for a chirp on SID_AXIS 22 (roll) or 23 (pitch).

    The firmware adds the chirp to the controller output after it logs the surface command: a row has the chirp of its loop
    and the surface command of the loop before."""
    log = read(path, ("SIDD", "SIDP"))
    if not all(name in log for name in ("SIDD", "SIDP")):
        raise ValueError("the log has no SIDD and SIDP messages: fly a chirp with SID_AXIS 22 (roll) or 23 (pitch)")
    d, p = log["SIDD"], log["SIDP"]
    if len(d["t"]) < 3 or len(p["t"]) < 3:
        raise ValueError("the log has too few SIDD or SIDP rows for a chirp")
    # Match by time, not by row: a dropped row (a full log buffer) must not shift the rows after it. The command of
    # the loop of SIDD row i is in the SIDP row of the next loop, at the time of SIDD row i + 1.
    dt = float(np.median(np.diff(d["t"])))
    j = np.clip(np.searchsorted(p["t"], d["t"][1:] - dt / 2), 0, len(p["t"]) - 1)
    keep = np.abs(p["t"][j] - d["t"][1:]) < dt / 2
    keep &= np.diff(d["t"]) < 1.5 * dt  # SIDD row i + 1 is the next loop
    if window is not None:
        keep &= (d["t"][:-1] >= window[0]) & (d["t"][:-1] <= window[1])
    t, chirp, out = d["t"][:-1][keep], d["Targ"][:-1][keep], p["Aile" if axis == "roll" else "Elev"][j[keep]]
    rate = np.radians(d["Gx" if axis == "roll" else "Gy"][:-1][keep])
    return AxisData(t, np.zeros(len(t)), rate, out - chirp, out)


def tracking(data: AxisData) -> dict:
    """Rate tracking error and command noise of a flight segment."""
    error = data.rate_target - data.rate
    return {
        "rate_error_rms_deg_s": float(np.degrees(np.sqrt(np.mean(error**2)))),
        "rate_target_rms_deg_s": float(np.degrees(np.sqrt(np.mean(data.rate_target**2)))),
        "command_step_rms": float(np.sqrt(np.mean(np.diff(data.pid) ** 2))),
    }


COHERENCE = 0.6  # smallest coherence of a frequency band: the usual limit of flight test identification
CYCLES = 20  # analysis window of a frequency. With 10 cycles, the gain margin of a SITL flight reads 1 dB too high.
MAX_DROPPED = 0.01  # largest fraction of lost log rows in a chirp. SITL flights: 1% lost moved a margin by about 2 deg and 1 dB


def open_loop(data: AxisData, chirp, points=100):
    """Open-loop response at the mixer input from a SYSID mixer chirp (SID_AXIS 10 to 12).

    chirp: (SID_F_START_HZ, SID_F_STOP_HZ). The analysis band is 1.5 times the start to 0.9 times the stop frequency.
    The chirp d adds to the PID output u: out = u + d. Then L = -S_du / S_d,out (cross spectra with d as reference).
    Each frequency uses short windows, and only those where the chirp is at that frequency. One spectrum of the full
    chirp would add the gyro noise of the full chirp to each frequency, and noise moves the estimate to L = -1: a
    margin of zero. Returns frequency (Hz) and complex L. L is NaN where the coherence of d and out is below COHERENCE:
    `margins` then has no crossing there, and draws no line across the gap.
    """
    band = (1.5 * chirp[0], 0.9 * chirp[1])
    d = data.out - data.pid
    active = np.flatnonzero(np.abs(d) > 1e-6)
    if len(active) < 1000:
        raise ValueError("the log has no SYSID mixer chirp on this axis")
    sl = slice(active[0], active[-1] + 1)
    t = data.t[sl]
    dt = float(np.median(np.diff(t)))
    grid = np.arange(t[0], t[-1] + 0.5 * dt, dt)  # a logger that is too slow drops rows: put the samples at their times
    if len(t) < (1 - MAX_DROPPED) * len(grid):
        raise ValueError(f"the log lost {100 * (1 - len(t) / len(grid)):.0f}% of the rows in the chirp: fly the chirp again")
    d, u, o = (np.interp(grid, t, x[sl]) for x in (d, data.pid, data.out))

    def spectra(f, parts):
        """d, u and out at f (Hz) in each window with the chirp. Window: CYCLES, and not more than 1/parts of the chirp."""
        n = min(int(CYCLES / f / dt), len(grid) // parts)
        kernel = np.hanning(n) * np.exp(-2j * np.pi * f * dt * np.arange(n))
        kernel -= kernel.mean()  # removes the mean of each window
        x = [np.lib.stride_tricks.sliding_window_view(v, n)[:: max(n // 8, 1)] @ kernel for v in (d, u, o)]
        chirp_here = np.abs(x[0]) > 0.2 * np.abs(x[0]).max()
        return [v[chirp_here] for v in x]

    edges = np.geomspace(band[0], band[1], points + 1)
    freq, loop = np.sqrt(edges[:-1] * edges[1:]), np.full(points, np.nan, dtype=complex)
    for i, f in enumerate(freq):
        fd, _, fo = spectra(f, 4)  # at least four windows: the coherence of one window is always 1
        if abs(np.vdot(fd, fo)) ** 2 >= COHERENCE * np.vdot(fd, fd).real * np.vdot(fo, fo).real:
            fd, fu, fo = spectra(f, 2)  # longer windows have less error: 0.7 dB of gain margin against 1.4 dB, at low frequency
            loop[i] = -np.vdot(fd, fu) / np.vdot(fd, fo)
    return freq, loop


class NoCrossover(ValueError):
    """The loop gain does not cross 1 in the measured band."""


def margins(loop) -> tuple[float, float]:
    """Phase margin (deg) and gain margin (dB) of a measured open-loop response.

    The gain margin is infinite when the response does not cross -180 deg in the measured band.
    """
    with np.errstate(invalid="ignore"):  # a frequency with low coherence is NaN
        pm, gm, _ = tune.margins(loop[None])
    if pm >= 180.0:
        raise NoCrossover("the measured band has no gain crossover: the chirp band does not cover the loop crossover")
    return float(pm[0]), float(gm[0]) if gm[0] < 60.0 else math.inf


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


def _transitions(path) -> list[dict]:
    """The transitions to forward flight that the firmware stopped (Q_TRANS_FAIL), each {"t", "seconds", "airspeed", "ground_speed", "why"}.
    airspeed and ground_speed: the highest in the transition (m/s), None when the log does not have them."""
    found = read(path, ("MSG", "CTUN", "GPS"))
    if "MSG" not in found:
        return []
    out, start = [], None
    for t, text in zip(found["MSG"]["t"], found["MSG"]["Message"]):
        if text.startswith("Transition started"):
            start = t
        elif text.startswith("Transition failed") and start is not None:
            def top(name, field):
                x = found.get(name, {})
                here = x[field][(x["t"] >= start) & (x["t"] <= t)] if field in x else ()
                return float(np.max(here)) if len(here) else None

            airspeed, ground, p, why = top("CTUN", "As"), top("GPS", "Spd"), read_params(path), []
            v_min, v_cruise = p.get("AIRSPEED_MIN"), p.get("AIRSPEED_CRUISE")
            if airspeed is not None and v_min is not None:
                why.append(f"The airspeed reached {airspeed:.1f} m/s. The transition ends only above AIRSPEED_MIN ({v_min:g} m/s).")
            if v_min is not None and v_cruise is not None and v_cruise <= v_min:
                why.append(f"AIRSPEED_CRUISE ({v_cruise:g} m/s) is not above AIRSPEED_MIN.")
            if p.get("ARSPD_TYPE") == 0:
                why.append("The vehicle has no airspeed sensor, so the airspeed is an estimate."
                           + (f" The GPS speed reached {ground:.1f} m/s." if ground is not None else ""))
            why.append("Before you lower AIRSPEED_MIN, compare it with the stall speed.")
            out.append({"t": float(start), "seconds": float(t - start), "airspeed": airspeed, "ground_speed": ground, "why": " ".join(why)})
            start = None
    return out


def summary(path) -> dict:
    """What a flight log shows about the tune, for `ardumorph analyze` and the Log tab of the app.

    guard: the cuts of the oscillation guard (Lua), each {"axis", "factor", "t", "why"}. dmod: {axis: lowest Dmod}: below 1, the
    slew rate went above ATC_RAT_x_SMAX. transitions: the failed ones (_transitions). surfaces: the chirps on the control surfaces of a Plane, {"axis", "pm", "gm"}.
    axes: {"axis", "tracking"} and "pm", "gm" with a chirp on the mixer. An axis with no rate controller has no "tracking".
    An axis with "problem" has data that cannot be used."""
    vtol = ("PIQR", "PIQP", "PIQY")  # a QuadPlane: PIDR is the fixed-wing controller
    found = read(path, ["SIDS", "SIDD", "AMRG", "PIDR", "PIDP", "PIDY", *vtol])
    settings, samples = found.get("SIDS"), found.get("SIDD")  # the chirp settings and the chirp samples that the firmware logs
    out = {"guard": [], "dmod": {}, "transitions": _transitions(path), "surfaces": [], "axes": []}
    if "AMRG" in found:
        g, names = found["AMRG"], dict(zip(("RLL", "PIT", "YAW"), AXES))
        out["guard"] = [{"axis": names.get(a, a), "factor": float(f), "t": float(t), "why": w}
                        for t, a, w, f in zip(g["t"], g["Axis"], g["Why"], g["Fac"])]
    pids = [found.get(name) for name in (vtol if any(name in found for name in vtol) else ("PIDR", "PIDP", "PIDY"))]
    out["dmod"] = {axis: float(p["Dmod"].min()) for axis, p in zip(AXES, pids) if p is not None and len(p.get("Dmod", ())) > 0}

    def window(i):
        """From the start of chirp i to its end: the next chirp, TR (the whole chirp with its fades, after the 1 s wait of
        Copter) and the last chirp sample in SIDD (a chirp that the pilot stopped early), whichever comes first."""
        start = settings["t"][i]
        later = settings["t"][settings["t"] > start]
        end = later.min() if len(later) else np.inf
        if "TR" in settings:
            end = min(end, start + settings["TR"][i] + 1.5)
        if samples is not None and "Targ" in samples:
            here = (samples["t"] >= start) & (samples["t"] <= end)
            sent = samples["t"][here & (np.abs(samples["Targ"]) > 1e-6)]
            if here.any():  # stopped before the first sample: no chirp
                end = min(end, sent[-1] + 0.1) if len(sent) else start
        return start, end

    def chirp(rows, axis, where, data) -> dict:
        """{"pm", "gm"} of the one chirp in rows; {} without a chirp. data: axis_data or surface_data."""
        if len(rows) > 1:
            raise ValueError(f"the log has {len(rows)} chirps on {where}: use one chirp for each axis in a log")
        if not len(rows):
            return {}
        pm, gm = margins(open_loop(data(path, axis, window(rows[0])), (settings["FSt"][rows[0]], settings["FSp"][rows[0]]))[1])
        return {"pm": pm, "gm": gm}

    number = np.array([]) if settings is None else settings["Ax"]
    for axis, k in (("roll", 22), ("pitch", 23)):  # chirps of a Plane in forward flight
        try:
            found_here = chirp(np.flatnonzero(number == k), axis, f"the {axis} surfaces", surface_data)
        except ValueError as error:
            found_here = {"problem": str(error)}
        if found_here:
            out["surfaces"].append({"axis": axis} | found_here)
    if len(number) and np.isin(number, (22, 23)).all():
        return out
    for index, axis in enumerate(AXES):
        row = {"axis": axis}
        out["axes"].append(row)
        if pids[index] is None and any(p is not None for p in pids):  # a flying wing has no yaw rate controller
            continue
        try:
            row["tracking"] = tracking(axis_data(path, axis))
            row |= chirp(np.flatnonzero(number == 10 + index), axis, axis, axis_data)  # mixer axes are 10, 11, 12
        except ValueError as error:
            row["problem"] = str(error)
    if not (out["guard"] or out["dmod"] or out["transitions"] or out["surfaces"]) and all("problem" in row for row in out["axes"]):
        raise ValueError(out["axes"][0]["problem"])  # nothing in the log is of use
    return out
