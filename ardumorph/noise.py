"""Gyro noise of a hover log: the motor lines, the bending mode of the frame, and what the gyro filters do with them.

A line that moves with the throttle is a motor. A wide peak that stays when the throttle changes is the bending mode: the
climb and the landing give the change. The module says "not found" when the log does not separate the two.
"""

import math
from dataclasses import dataclass, replace

import numpy as np

from . import logs

MIN_DB = 4.0  # height of a motor line over the noise near it
MODE_DB = 3.0  # height of a mode in the mean of the 3 axes over the noise near it; on one axis 2 dB more. In the reference
# logs with 100 windows or more, false peaks of the mean are below 2 dB and those of one axis below 4.4 dB
EDGE_DB = 1.5  # a mode is this high over the higher one of its two sides: an edge of a filter is not
STAYS = 3.0  # dB. When the motors change speed, a motor line loses more than this at its place, and a mode loses less. SITL
# reference set (tests/noise_flights.py): modes -1.5 to 2.3 dB, motor lines 3.7 dB and more
MODE_BAND = (10.0, 250.0)  # Hz: below is the motion of the vehicle, above no mode has an effect on the control loop
MIN_WIDTH = 0.015  # half-power width of a mode over its frequency: 0.75% damping. A thinner line is not a part of the frame
THIN = 0.9  # share of the power near a peak in 5 frequency steps of the 4 s windows: a line has 1.0, and the modes of the reference set 0.74 or less
MAX_WIDTH = 0.25  # half-power width of a mode over its frequency. A wider peak is the control loop
IDLE = 0.02  # throttle: below this the vehicle does not fly. A light racer hovers at 0.05
MIN_WINDOWS = 12  # of the hover: 6 s. Fewer can be the time between two hovers with two payloads
MAX_WINDOWS = 600  # 5 minutes of flight with half overlap: more windows do not change the spectra
STEADY = 0.02  # speed change of the motors in the hover windows
CHANGED = 0.035  # speed change of the motors in the windows that separate a motor from a mode
STICKS = 3.0  # command activity over the activity in the hover: the motors change their speeds against each other
SPREAD = 1.45  # speed of the fastest rotor over the speed of the slowest: below 2, the blade-pass line of the slowest
NOTCH_DB = -6.0  # the notch takes at least this off the power of the motor lines
STICK_COHERENCE = 0.8  # of the stick movement and the rate, for the crossover: with 0.6, one SITL log gave 29 Hz for a loop of 6 Hz
HELICOPTERS = (6, 11, 13)  # FRAME_CLASS: the functions of motor 1 to 4 are the swashplate and the tail
MOTOR_FUNCTIONS = (*range(33, 41), *range(82, 86))  # SERVOn_FUNCTION of motor 1 to 12
SERVOS = {7: (39,), 8: (33, 34, 35, 36), 9: (33, 34, 35, 36)}  # FRAME_CLASS: motor functions that are a servo (tail of a Tricopter, flaps)
SPEED_CURVE = 0.8  # motor speed over the throttle of its ESC, as a power: within 1.3% on the reference set, from 0.19 to 0.94
SPEED_CURVES = (0.8, 0.6, 0.7, 0.9, 1.0, 1.1)  # the comb tries each: a real ESC and propeller can have another one
SLOW_MODE = 25.0  # Hz: below this the steps of the 1 s windows are more than 5% of the frequency
SHORT = "the log has no steady hover of 15 s in the air"
MOTOR_LAG = 0.06  # s, thrust lag for the crossover: within about 30% of the calibrated model on the SITL reference set
RAW = "raw gyro"
BATCHES = "gyro batches"
RATE_ONLY = "filtered gyro (RATE)"
GYRO_FILTER = (0.3, 0.8)  # INS_GYRO_FILTER over the motor frequency. ArduMorph sets 0.5
RAW_LOG = {"INS_RAW_LOG_OPT": 9}  # the primary gyro before and after the filters
GYRO = ("GyrX", "GyrY", "GyrZ")
RATE = ("R", "P", "Y")
TYPES = ("GYR", "RATE", "ISBH", "ISBD", "CTUN", "QTUN", "FCNS", "FCN", "IMU", "PARM", "RCOU", "BARO", "ARM", "TILT", "ESC")
TILTED = 10.0  # deg: with the rotors tilted more than this, a tiltrotor is not in a hover
LINE_DB = 12.0  # height of a line in a RATE log that can have a copy above the noise: the copy is 14 dB or more lower
COPY_DB = 4.0  # margin over the theoretical height of a copy of a line in a RATE log (_copies)
TELEMETRY_BAD = 0.002  # share of invalid RPM samples. The firmware puts the notch at each sample, also at 630000 rpm
TELEMETRY_HZ = 20.0  # new RPM values each second for a notch that follows them
FROZEN = 1.0  # s. RPM that stays the same for longer is invalid: a real flight has up to 9 equal samples in 0.09 s
AGREES = 0.06  # the motor lines are the RPM of the ESC telemetry within this
TWICE_DB = -2.0  # blade-pass lines this high over the motor lines can be the motor lines: in the reference logs with a wrong notch, -3.4 dB or less
HIDDEN_DB = -25.0  # the filters take more than this off a line: in a RATE log, the division by their gain then makes lines from the noise
COARSE = 0.03  # largest step of the frequency over the lowest motor line
db = lambda x: 10 * np.log10(np.maximum(x, 1e-30))


def _fill(ticks, x, weights):
    """Samples x [3, N] with ticks [N - 1] steps between them on an even grid. A single lost sample gets its value from the 5 samples
    on each side; a longer gap is NaN. SITL is such a case: gyro steps of 1/1200 s, with 1000 samples each second."""
    at = np.r_[0, np.cumsum(ticks)]
    even = np.full((3, at[-1] + 1), np.nan)
    even[:, at] = x
    lost = np.flatnonzero(np.isnan(even[0]))
    lost = lost[(lost >= 5) & (lost < even.shape[1] - 5)]
    even[:, lost] = 0.5 * (even[:, lost - 1] + even[:, lost + 1])  # a first value: another lost sample can be 5 samples away
    even[:, lost] = sum(w * (even[:, lost - k] + even[:, lost + k]) for k, w in enumerate(weights, 1))
    return even


def _windows(t, x, middle, seconds):
    """Spectra of the samples x [3, N] in windows around `middle` (s): (hz, frequency, one-sided PSD [W, 3, F]). NaN: lost samples."""
    if len(t) < 100:
        return None
    step = np.diff(t)
    base = float(np.median(step))
    bursts = (np.abs(step / base - np.rint(step / base)) > 0.1).mean() > 0.01 or (step > 20 * base).mean() > 0.01
    if bursts:  # the sensor is read in bursts: these are not the times of its samples
        base = float(step[step < 20 * base + 2e-3].mean())
    hz = 1 / base
    n = 2 ** round(math.log2(seconds * hz))
    w = np.hanning(n)
    # least-squares weights of the samples at -5..5: a small error up to 0.7 of half the sample rate
    turn = 2 * np.cos(np.linspace(0, 0.7 * np.pi, 200)[:, None] * np.arange(1, 6))
    weights = np.linalg.solve(turn.T @ turn + 0.02 * np.eye(5), turn.sum(0))
    out = np.full((len(middle), 3, n // 2 + 1), np.nan, np.float32)
    ends = np.searchsorted(t, [middle - 0.5 * n * base, middle + 0.5 * n * base])
    for i, (a, b) in enumerate(ends.T):
        a, b = max(a - 8, 0), min(b + 8, len(t))
        if b - a < 0.5 * n:
            continue
        ticks = np.where(step[a:b - 1] > 20 * base + 2e-3, 100, 1) if bursts else np.clip(np.rint(step[a:b - 1] / base), 1, 100).astype(int)
        y = _fill(ticks, x[:, a:b], weights)
        a = (y.shape[1] - n) // 2
        if a >= 0:
            y = y[:, a:a + n]
            out[i] = 2 * np.abs(np.fft.rfft((y - y.mean(1, keepdims=True)) * w)) ** 2 / (hz * (w**2).sum())
    return hz, np.fft.rfftfreq(n, 1 / hz), out


def _batches(log, params, after: bool):
    """Spectra of the gyro batches of the first gyro (INS_LOG_BAT_MASK), as _windows, and the time of each batch (s)."""
    option = int(params.get("INS_LOG_BAT_OPT", 0))
    if "ISBH" not in log or "ISBD" not in log or (after and not option & 6) or (not after and option & 2 and not option & 4):
        return None
    head, data = log["ISBH"], log["ISBD"]
    gyro, instance = head["type"] == 1, head["instance"]
    if not gyro.any():
        return None
    each = np.unique(instance[gyro])
    pair = bool(option & 4) and len(each) > 1  # the batches after the filters have the numbers after those of the gyros
    if after and option & 4 and not pair:
        return None
    use = gyro & (instance == (each[len(each) // 2] if pair and after else each[0]))
    rows, order, xyz = {}, data["seqno"], np.stack([data[k] for k in "xyz"], 1)  # [rows, 3, 32]
    for i, number in enumerate(data["N"].tolist()):
        rows.setdefault(number, []).append(i)
    n, hz = int(np.median(head["smp_cnt"][use])), float(np.median(head["smp_rate"][use]))
    w, t, spectra = np.hanning(n), [], []
    for number, count, scale, at in zip(*(head[k][use].tolist() for k in ("N", "smp_cnt", "mul", "t"))):
        mine = rows.get(number, [])
        if count != n or len(mine) * 32 != n or (order[mine] != np.arange(len(mine))).any():
            continue  # a batch with lost rows
        y = np.concatenate(list(xyz[mine]), -1) / scale
        t.append(at + 0.5 * n / hz)
        spectra.append(2 * np.abs(np.fft.rfft((y - y.mean(1, keepdims=True)) * w)) ** 2 / (hz * (w**2).sum()))
    return (hz, np.fft.rfftfreq(n, 1 / hz), np.array(spectra), np.array(t)) if t else None


def _throttle(log):
    """(t, throttle) of the hover motors. CTUN of a QuadPlane has the forward throttle in percent."""
    for name, field in (("RATE", "AOut"), ("QTUN", "ThO"), ("CTUN", "ThO")):
        if name in log and field in log[name] and np.nanmax(log[name][field]) <= 1:
            return log[name]["t"], log[name][field].astype(float)
    return None


def _near(t, middle):
    """True for each time that is in one of the 1 s windows around `middle`."""
    return np.searchsorted(middle, t + 0.5) > np.searchsorted(middle, t - 0.5)


def _flown(log, end) -> dict:
    """The parameters of the flight: a value that the user changed after it (s) is not in them."""
    rows = log.get("PARM", {})
    if not {"Name", "Value"} <= rows.keys():
        return {}
    return {name.strip(): value for t, name, value in zip(rows["t"].tolist(), rows["Name"].tolist(), rows["Value"].tolist()) if t <= end}


# ---- the filters


def notch_response(f, hz, centre, bandwidth, attenuation, harmonics: int, options: int):
    """Complex response of one ArduPilot harmonic notch (HarmonicNotchFilter): the biquads of all harmonics in series."""
    count = 3 if options & 16 else 5 if options & 64 else 2 if options & 1 else 1
    spread = bandwidth / (32 * centre) if count > 1 else 0.0
    offsets = {1: (0,), 2: (-1, 1), 3: (-1, 0, 1), 5: (-2, -1, 0, 1, 2)}[count]
    z = np.exp(-2j * np.pi * np.asarray(f, float) / hz)
    out = np.ones_like(z)
    for harmonic in (k + 1 for k in range(16) if harmonics >> k & 1):
        for offset in offsets:
            c, bw = centre * harmonic * (1 + offset * spread), bandwidth / count
            if c >= 0.48 * hz or c <= 0.52 * bw:
                continue
            a2 = 10 ** (-attenuation / 20)
            octaves = 2 * math.log2(centre / (centre - bw / 2))  # one Q for all harmonics
            q = math.sqrt(2**octaves) / (2**octaves - 1)
            w = 2 * math.pi * c / hz
            alpha = math.sin(w) / (2 * q)
            out = out * ((1 + alpha * a2) - 2 * math.cos(w) * z + (1 - alpha * a2) * z**2) / ((1 + alpha) - 2 * math.cos(w) * z + (1 - alpha) * z**2)
    return out


def lowpass_response(f, hz, cutoff):
    """Complex response of LowPassFilter2p: the gyro filter."""
    z = np.exp(-2j * np.pi * np.asarray(f, float) / hz)
    if not 0 < cutoff < 0.5 * hz:
        return np.ones_like(z)
    k = math.tan(math.pi * cutoff / hz)
    c = 1 + math.sqrt(2) * k + k * k
    b0, a1, a2 = k * k / c, 2 * (k * k - 1) / c, (1 - math.sqrt(2) * k + k * k) / c
    return b0 * (1 + z) ** 2 / (1 + a1 * z + a2 * z * z)


def _notches(log, params, hover, middle) -> list[dict]:
    """The enabled harmonic notches with their centres (Hz) in the hover windows. No centres: the log does not show them."""
    out = []
    for number, name in enumerate(("INS_HNTCH", "INS_HNTC2")):
        if not params.get(name + "_ENABLE", 0):
            continue
        get = lambda key, default: float(params.get(f"{name}_{key}", default))
        notch = {"name": name, "mode": int(get("MODE", 1)), "freq": get("FREQ", 80), "bw": get("BW", 40), "att": get("ATT", 40), "ref": get("REF", 0),
                 "harmonics": int(get("HMNCS", 3)), "options": int(get("OPTS", 0))}
        centres = []
        for table, fields in (("FCNS", ("CF",)), ("FCN", tuple(f"CF{k}" for k in range(1, 7)))):  # the centres that the filter had
            if table in log and "I" in log[table]:
                rows = log[table]
                here = (rows["I"] == number) & _near(rows["t"], middle)
                centres += [float(np.median(rows[k][here])) for k in fields if here.any() and k in rows and np.median(rows[k][here]) > 0]
        if not centres and notch["mode"] in (0, 1):  # the other modes follow the motor speed: only the log knows it
            moves = notch["mode"] == 1 and notch["ref"] > 0
            centres = [notch["freq"] * max(math.sqrt(max(hover, 1e-3) / notch["ref"]), float(params.get(name + "_FM_RAT", 1.0))) if moves else notch["freq"]]
        out.append(notch | {"centres": centres})
    return out


def _notch_gain(notches, f, hz):
    """The quality factor of a notch comes from its parameters (HarmonicNotchFilter::init), so its width moves with its centre."""
    out = np.ones(np.shape(f), complex)
    for k in notches:
        many = k["options"] & 2 and len(k["centres"]) > 1
        for centre in k["centres"] if many else k["centres"][:1]:
            out = out * notch_response(f, hz, centre, k["bw"] * centre / k["freq"], k["att"], k["harmonics"], k["options"])
    return out


# ---- the lines


def _sides(f, level, lines=()):
    """Noise level (dB) below and above each frequency, each with its low third: a line does not change it. The places near `lines`
    (Hz) are not used: many rotors have a wide group of lines."""
    if len(lines):
        keep = (np.abs(f[:, None] - np.asarray(lines)) > np.maximum(0.03 * np.asarray(lines), 2.5 * f[1])).all(1)
        f_all, f, level = f, f[keep], level[keep]
    else:
        f_all = f
    side = lambda low, high: np.array([np.percentile(level[a:b], 33) if b - a > 2 else np.nan for a, b in zip(np.searchsorted(f, low * f_all), np.searchsorted(f, high * f_all))])
    return side(1 / 1.6, 1 / 1.13), side(1.13, 1.6)


def _floor(f, level):
    """Noise level (dB) near each frequency: the larger of the two sides."""
    return np.fmax(*_sides(f, level))


def _peaks(f, level, floor, need):
    """Local maxima at least `need` dB over the floor: [{"hz", "db", "width"}], highest first."""
    out = []
    reach = lambda k: max(2, int(0.03 * k))
    for k in range(3, len(f) - 3):
        if not level[k] - floor[k] >= need or level[k] < level[max(k - reach(k), 0):k + reach(k) + 1].max():
            continue
        a = b = k
        while a > 0 and level[a - 1] > level[k] - 3:
            a -= 1
        while b < len(f) - 1 and level[b + 1] > level[k] - 3:
            b += 1
        power = 10 ** (level[a:b + 1] / 10)
        out.append({"hz": float(power @ f[a:b + 1] / power.sum()), "db": float(level[k] - floor[k]), "width": float((b - a + 1) * f[1])})
    return sorted(out, key=lambda p: -p["db"])


def _loss(flight, axis, hz) -> float | None:
    """How much a peak at hz loses when the motors change speed (dB), or None: they did not change it. axis: None is the mean."""
    if flight.changed.sum() < 3:
        return None if flight.rate is None or hz > 0.42 * flight.rate.hz else _loss(flight.rate, axis, hz)
    spectra = flight.before.mean(1) if axis is None else flight.before[:, axis]
    power = spectra[:, np.abs(flight.f - hz) <= max(0.015 * hz, flight.f[1])].mean(1)
    return float(db(np.median(power[flight.steady])) - db(np.median(power[flight.changed])))


def _motors(peaks) -> list[dict]:
    """The lines at the rotation frequency of the rotors, lowest first, or []. peaks: highest first."""
    partner = lambda p: any(abs(q["hz"] / p["hz"] / k - 1) < 0.015 for q in peaks for k in (2, 3, 4, 5, 6))
    sure = [p for p in peaks if p["hz"] > 12 and p["width"] < MAX_WIDTH * p["hz"] and ((p["loss"] or 0) > STAYS or partner(p))]
    if not sure:  # one line and no throttle change
        sure = [p for p in peaks if p["loss"] is None and p["hz"] > 12 and p["db"] > 20][:1]
    if not sure:
        return []
    top, high = sure[0]["hz"], sure[0]["db"]
    for k in (6, 5, 4, 3, 2):  # the highest line can be the blade-pass line
        low = [p for p in sure if abs(p["hz"] * k / top - 1) < max(0.03, 0.6 * p["width"] / p["hz"]) and p["db"] > high - 25]
        if low:
            top, high = low[0]["hz"], low[0]["db"]
            break
    group = []
    for p in sure:  # highest first
        both = [q["hz"] for q in group + [p]] + [top]
        if max(both) < SPREAD * min(both) and p["db"] > high - 20:
            group.append(p)
    # rotors with almost the same speed are one line at the rotation frequency, and k lines at k times that frequency
    fine = []
    for p in group:
        split = [[q | {"hz": q["hz"] / k, "width": q["width"] / k, "db": p["db"]} for q in peaks
                  if abs(q["hz"] / k - p["hz"]) < 0.8 * p["width"] and q["db"] > p["db"] - 20 and q["width"] < MAX_WIDTH * q["hz"]] for k in (2, 3, 4)]
        for q in max([[p]] + split, key=len):
            if all(abs(q["hz"] - o["hz"]) > 0.01 * o["hz"] for o in fine):
                fine.append(q)
    return sorted(fine, key=lambda p: p["hz"])


@dataclass
class Flight:
    """The gyro spectra of a flight. before, after: PSD [W, 3, F] in (rad/s)^2/Hz before and after the gyro filters; NaN: no data."""

    source: str
    hz: float  # sample rate of the spectra
    f: np.ndarray
    middle: np.ndarray  # [W] s
    before: np.ndarray
    after: np.ndarray
    speed: np.ndarray  # [W] motor speed over the motor speed in the hover, from the throttle
    sticks: np.ndarray  # [W] activity of the roll, pitch and yaw commands over the median
    commands: np.ndarray  # [motors, W] speed that the output of each motor asks for, over the speed at full output. Empty: not in the log.
    # With `telemetry`: the RPM of the ESC telemetry / 60
    hover: float  # throttle
    params: dict
    notches: list
    gyro_hz: float  # rate of the gyro filters
    air: np.ndarray  # [W] the vehicle is in the air. The others: the takeoff and the landing, and ground contact
    telemetry: tuple | None = None  # ESC telemetry of all motors: (new values each second, share of invalid samples)
    rate: "Flight | None" = None  # the RATE spectra of a log with gyro batches: these have a window each 4 s, too few for _loss
    slow: tuple | None = None  # (f, PSD before the filters [F]) from windows of 4 s of the hover, for the frequency of a mode

    @property
    def good(self):
        return np.isfinite((self.after if self.before is None else self.before)[:, 0, 0])

    @property
    def steady(self):
        """The windows of the hover with the sticks at rest."""
        return self.good & self.air & (np.abs(self.speed - 1) < STEADY) & (self.sticks < STICKS)

    @property
    def changed(self):
        """The windows with other motor speeds than in the hover: climbs, descents, stick movements."""
        return self.good & ((np.abs(self.speed - 1) > CHANGED) | (self.sticks >= STICKS))


def _activity(log, middle):
    if "RATE" not in log:
        return np.ones(len(middle))
    rate, out = log["RATE"], 0.0
    a, b = np.searchsorted(rate["t"], middle - 0.5), np.searchsorted(rate["t"], middle + 0.5)
    for name in ("ROut", "POut", "YOut"):
        x = rate[name].astype(float)
        one, two = np.r_[0, np.cumsum(x)], np.r_[0, np.cumsum(x * x)]
        n = np.maximum(b - a, 1)
        out = out + np.sqrt(np.maximum((two[b] - two[a]) / n - ((one[b] - one[a]) / n) ** 2, 0))
    return out / max(float(np.median(out)), 1e-9)


def _rotor_functions(params) -> set:
    return set(MOTOR_FUNCTIONS) - set(SERVOS.get(int(params.get("Q_FRAME_CLASS", params.get("FRAME_CLASS", 1))), ()))


def _commands(log, params, middle):
    """Flight.commands from the output of each motor (RCOU)."""
    get = lambda name, default: float(params.get("Q_" + name, params.get(name, default)))
    low, high = get("M_PWM_MIN", params.get("MOT_PWM_MIN", 1000)), get("M_PWM_MAX", params.get("MOT_PWM_MAX", 2000))
    channels = [f"C{k}" for k in range(1, 15) if params.get(f"SERVO{k}_FUNCTION") in _rotor_functions(params)]
    if "RCOU" not in log or not channels or not high > low or not set(channels) <= log["RCOU"].keys():
        return np.empty((0, len(middle)))
    rows, out = log["RCOU"], []
    t = rows["t"]
    a, b = np.searchsorted(t, middle - 0.5), np.searchsorted(t, middle + 0.5)
    for channel in channels:
        speed = np.r_[0, np.cumsum(np.clip((rows[channel] - low) / (high - low), 0, 1) ** SPEED_CURVE)]
        out.append((speed[b] - speed[a]) / np.maximum(b - a, 1))
    return np.array(out)


def _telemetry(log, params, middle, air):
    """(speed of each motor [motors, W] in Hz, new values each second, share of invalid samples) from the ESC telemetry, or None.
    Invalid: NaN, zero, a jump, no change for some time. The share is a share of the time in the air."""
    channels = [k for k in range(1, 33) if params.get(f"SERVO{k}_FUNCTION") in _rotor_functions(params)]
    if "ESC" not in log or not channels or not {"Instance", "RPM"} <= log["ESC"].keys():
        return None
    rows, out, rates, bad = log["ESC"], [], [], []
    for channel in channels:
        mine = rows["Instance"] == channel - 1
        t, rpm = rows["t"][mine], np.nan_to_num(rows["RPM"][mine].astype(float))
        if len(t) < 100:
            return None
        middle_rpm = np.median(np.lib.stride_tricks.sliding_window_view(np.pad(rpm, 7, "edge"), 15), 1)
        new = np.r_[True, np.diff(rpm) != 0]
        held = np.diff(t[new], append=t[-1])[np.cumsum(new) - 1]  # s until the next new value
        good = (middle_rpm > 300) & (np.abs(rpm / np.maximum(middle_rpm, 1) - 1) < 0.15) & (held < FROZEN)
        total, count = np.r_[0, np.cumsum(np.where(good, rpm, 0.0))], np.r_[0, np.cumsum(good)]
        a, b = np.searchsorted(t, middle - 0.5), np.searchsorted(t, middle + 0.5)
        n = count[b] - count[a]
        if (n < 3).mean() > 0.1:
            return None
        speed = (total[b] - total[a]) / np.maximum(n, 1) / 60
        out.append(np.where(n < 3, np.median(speed[n >= 3]), speed))
        rates.append(1 / max(float(np.median(np.diff(t[new]))), 1e-3))
        step = np.diff(t, append=t[-1]) * _near(t, middle[air])
        bad.append(1 - float((step * good).sum() / max(step.sum(), 1e-9)))
    return np.array(out), min(rates), max(bad)


def load(path, batches=True) -> Flight | str:
    """The spectra of the hover of a log, or why there are none. "": the log has no gyro data that shows the noise.
    batches=False: from RATE, also when the log has gyro batches."""
    log = logs.read(path, TYPES)
    thrust = _throttle(log)
    if thrust is None or not (thrust[1] > IDLE).any():
        return ""
    t, throttle = thrust
    if (height := logs.height(log)) is None:
        return "the log has no barometer height (BARO), so it does not show if the vehicle was in the air"
    above = np.interp(t, *height)
    on = throttle > IDLE
    air = (above > logs.AIRBORNE) & on
    if not air.any():
        return f"{logs.ON_GROUND}: the barometer shows {above[on].max():.1f} m at most. Hover at 5 m or higher for 30 s"
    if "TILT" in log and "Tilt" in log["TILT"]:
        on &= np.interp(t, log["TILT"]["t"], log["TILT"]["Tilt"]) < TILTED
    t, throttle, air = t[on], throttle[on], air[on]
    if air.sum() < 10:
        return SHORT
    flying = throttle[air & (throttle < 0.95)]
    high = 0.6 * float(np.percentile(flying if len(flying) else throttle[air], 80))  # as calibrate._flight
    air &= throttle > high
    start, end = t[air][[0, -1]] if air.any() else (0.0, 0.0)
    hover = float(np.median(throttle[air & (t > start + 1) & (t < end - 1)])) if end - start > 15 else 0.0
    if not hover > 0:
        return SHORT
    params, first = _flown(log, end), _flown(log, start)
    if any(first[name] != params[name] for name in first if name.startswith(("INS_HNT", "INS_GYRO_FILTER"))):
        return "the parameters of the filters changed in the flight"
    if "INS_GYRO_FILTER" not in params:
        return "the log has no parameters (PARM), so it does not show the filters"
    if params.get("Q_FRAME_CLASS", params.get("FRAME_CLASS")) in HELICOPTERS:
        return "this check does not know the rotor lines of a helicopter"
    total = np.r_[0, np.cumsum(throttle)]

    def mean_throttle(middle, seconds):
        a, b = np.searchsorted(t, middle - seconds / 2), np.searchsorted(t, middle + seconds / 2)
        return np.where(b > a, (total[b] - total[a]) / np.maximum(b - a, 1), throttle[np.minimum(a, len(t) - 1)])

    # also the takeoff and the landing: other motor speeds. The hover windows are all in the air (Flight.steady)
    flies = lambda middle: (np.r_[np.inf, np.diff(t), np.inf][np.searchsorted(t, middle)] < 1.0) & (mean_throttle(middle, 1.0) > high)  # not in a gap
    middle = np.arange(t[0], t[-1], 0.5)
    middle = middle[flies(middle)]
    if len(middle) < MIN_WINDOWS:
        return SHORT
    middle = middle[np.unique(np.linspace(0, len(middle) - 1, MAX_WINDOWS).astype(int))]
    option, before, after, source, slow = int(params.get("INS_RAW_LOG_OPT", 0)), None, None, RAW, []  # slow: before the filters first
    if "GYR" in log:
        number, stamp = log["GYR"]["I"], log["GYR"]["SampleUS"] * 1e-6
        each = np.unique(number)
        pair = bool(option & 8) and len(each) > 1  # the rows after the filters have the numbers after those of the gyros

        def raw(instance):
            use = number == instance
            t, x = stamp[use], np.stack([log["GYR"][k][use] for k in GYRO])
            slow.append(_windows(t, x, middle[::4], 4.0))
            return _windows(t, x, middle, 1.0)

        if pair or not option & 4:
            before = raw(each[0])
        if pair or option & 4:
            after = raw(each[len(each) // 2] if pair else each[0])
    if before is None and after is None and batches:
        before, after, source = _batches(log, params, False), _batches(log, params, True), BATCHES
        if before is not None or after is not None:
            before, after = (x and (*x[:2], x[2][flies(x[3])], x[3][flies(x[3])]) for x in (before, after))
            middle = (before or after)[3]
            if len(middle) < MIN_WINDOWS:
                return SHORT
    if before is None and after is None and "RATE" in log and 1 / np.median(np.diff(log["RATE"]["t"])) > 150:
        rate, source = log["RATE"], RATE_ONLY
        samples = rate["t"], np.radians(np.stack([rate[k] for k in RATE]))
        after = _windows(*samples, middle, 1.0)
        slow.append(_windows(*samples, middle[::4], 4.0))
    if before is None and after is None:
        return ""
    hz, f = (before or after)[:2]
    gyro_hz = hz if source == BATCHES else 1000.0 * 2 ** int(params.get("INS_GYRO_RATE", 0))
    if "IMU" in log and "GHz" in log["IMU"] and "I" in log["IMU"]:
        gyro_hz = float(np.median(log["IMU"]["GHz"][log["IMU"]["I"] == 0])) or gyro_hz
    speed = np.sqrt(mean_throttle(middle, 1.0) / hover)
    aloft = np.interp(middle, *height) > logs.AIRBORNE
    esc = _telemetry(log, params, middle, aloft)
    flight = Flight(source, hz, f, middle, None, None, speed, _activity(log, middle), _commands(log, params, middle) if esc is None else esc[0], hover, params,
                    _notches(log, params, hover, middle[aloft & (np.abs(speed - 1) < STEADY)]), gyro_hz, aloft, None if esc is None else esc[1:])
    if before is not None:
        flight.before = before[2]
    if after is not None:
        flight.after = after[2] if before is None or after[2].shape == before[2].shape else None
    # remove the known filters: the notch moves with the throttle, and its exact depth in flight is not known: 25 dB at most
    filters = lambda f, speed: np.maximum(np.abs(gain(flight, f, speed, lowpass=0.0)) ** 2, 10**-2.5) * np.abs(gain(flight, f, notches=[])) ** 2
    rest = flight.steady[::4]
    if slow and slow[0] is not None and np.isfinite(slow[0][2][rest]).any():
        _, at, spectra = slow[0]
        flight.slow = at, np.nanmedian(spectra[rest], 0).mean(0) / (filters(at, None) if before is None else 1.0)
    if flight.before is None:
        flight.before = flight.after / filters(f, speed)[:, None]
    if flight.after is None:
        flight.after = flight.before * (np.abs(gain(flight, f, speed)) ** 2)[:, None]
    if source == BATCHES and not isinstance(rate := load(path, batches=False), str):
        flight.rate = rate
    return flight if flight.steady.sum() >= MIN_WINDOWS else SHORT


def gain(flight, f, speed=None, notches=None, lowpass=None):
    """Complex response [W, F] of the gyro filters at f (Hz); [F] in the hover without `speed`."""
    notches = flight.notches if notches is None else notches
    lowpass = flight.params.get("INS_GYRO_FILTER", 20.0) if lowpass is None else lowpass
    low = lowpass_response(f, flight.gyro_hz, lowpass)
    if speed is None:
        return low * _notch_gain(notches, f, flight.gyro_hz)
    out = {}
    for s in np.unique(np.round(speed, 2)):
        moved = [k | {"centres": [c * (max(s, 1.0) if k["mode"] == 1 and k["ref"] > 0 else 1.0) for c in k["centres"]]} for k in notches]
        out[s] = low * _notch_gain(moved, f, flight.gyro_hz)
    return np.array([out[s] for s in np.round(speed, 2)])


def _fold(x, hz):
    """The place of a line at x in samples at the rate hz."""
    return np.abs((x + hz / 2) % hz - hz / 2)


def _copies(flight, hz):
    """True for each frequency where the RATE log can have a copy of a line. The control loop reads the newest gyro sample, and its
    age changes from loop to loop: a line at x has copies at |c - x| and c + x, with c the gyro rate folded into the log rate."""
    c = float(_fold(flight.gyro_hz, flight.hz))
    if flight.source != RATE_ONLY or c < 2:
        return np.zeros(np.shape(hz), bool)
    f = flight.f
    level = db(np.median(flight.after[flight.steady], 0).mean(0))  # as logged: the copy comes after the filters
    line = np.where(level - _floor(f, level) > LINE_DB, level, -300.0)  # wide noise has only wide copies
    top_line = lambda x: np.max([np.interp(x + k * f[1], f, line) for k in range(-2, 3)], 0)
    # the age changes by one gyro sample at most, so the phase of the line changes by pi x / rate to each side
    copy = lambda x: top_line(x) + 20 * np.log10(np.maximum(np.pi * x / flight.gyro_hz, 1e-6))
    return np.maximum(copy(_fold(c - hz, flight.hz)), copy(_fold(c + hz, flight.hz))) + COPY_DB > np.max([np.interp(hz + k * f[1], f, level) for k in (-1, 0, 1)], 0)


def _comb(flight, spectra):
    """(speed of each motor in the hover, height over the noise [motors, F]). The spectrum of a motor is the median over the windows
    with the frequency scaled to the speed of this motor. None: the log has no motor outputs."""
    f, hover = flight.f, np.array([np.median(c[flight.steady]) for c in flight.commands])
    if len(hover) < 2 or not hover.min() > 0:
        return None
    height = []
    for c, middle in zip(flight.commands, hover):
        ratio = c / middle
        use = np.flatnonzero(flight.good & (np.abs(ratio - 1) < 0.3))
        level = db(np.median([np.interp(f * ratio[w], f, spectra[w]) for w in use], 0))
        height.append(np.where(_copies(flight, f), -20.0, np.nan_to_num(level - _floor(f, level), nan=-20.0)))
    return hover, np.array(height)


def _teeth(flight, comb, scales):
    """(Hz of each motor, height at it, score) [scales, motors] when the motors turn at exp(scales) times their commanded speed. The
    speed curve with the best score; the score is the mean height, or -1 when a motor has no line."""
    best, top = None, -math.inf
    for power in SPEED_CURVES if flight.telemetry is None else (SPEED_CURVE,):  # telemetry is the speed itself
        speed = comb[0] ** (power / SPEED_CURVE)
        at = np.exp(scales)[:, None] * speed * comb[0].mean() / speed.mean()
        teeth = np.minimum(np.stack([np.interp(at[:, i], flight.f, h) for i, h in enumerate(comb[1])], 1), 40.0)
        score = np.where(teeth.min(1) > MIN_DB, teeth.mean(1), -1.0)
        value = score.max() - 3 * (power != SPEED_CURVE)  # lines that are close together fit more than one curve
        if value > top:
            best, top = (at, teeth, score), value
    return best


def _doubt(flight, spectra, motors, comb) -> str:
    """Why the motor lines can be wrong, or "". The filters take the true lines out of a RATE log, and a line above half the
    sample rate shows at a lower place."""
    if not motors:
        return ""
    hz, centres = np.array([p["hz"] for p in motors]), [c for k in flight.notches for c in k["centres"][:1]]
    if flight.source == BATCHES and flight.f[1] > COARSE * hz.min():
        return f"a gyro batch is too short: its frequency step is {flight.f[1]:.1f} Hz"
    if flight.source == RATE_ONLY and "motor" in motors[0] and any(abs(c / hz.mean() - 1) < 0.1 for c in centres):
        return ""  # the lines are where the notch is
    speeds = np.repeat(flight.speed[:, None], len(hz), 1)  # [W, motors] over the hover
    if flight.telemetry is not None and "motor" in motors[0]:
        speeds = np.stack([flight.commands[p["motor"]] / comb[0][p["motor"]] for p in motors], 1)
    changed = np.flatnonzero(flight.good & (np.abs(speeds - 1).max(1) > CHANGED))

    def height(window, x):
        near, level = np.abs(flight.f - x), db(spectra[window])
        return level[near <= max(0.015 * x, flight.f[1])].max() - np.median(level[near < 0.15 * x]) if 5 < x < flight.f[-1] - 1 else -20.0

    if len(changed):  # a line at x is a line of x, of rate - x (a fast motor) or of rate + x (its blade-pass line)
        direct, *folded = (np.median([[height(w, _fold(true * k, flight.hz)) for true, k in zip(lines, speeds[w])] for w in changed])
                           for lines in (hz, flight.hz - hz, flight.hz + hz))
        if max(folded) > direct + 5:
            return "the motors can turn faster than half the log rate"
    if flight.source != RATE_ONLY:
        return ""
    # lines that the motor outputs do not confirm: one can be right, with the lines of the other motors hidden
    hidden = "motor" not in motors[0] or db(np.abs(gain(flight, hz)) ** 2).min() < HIDDEN_DB
    for centre in centres if comb is not None else ():
        hidden |= _teeth(flight, comb, np.log(centre / comb[0].mean()) + np.linspace(-0.08, 0.08, 65))[1].mean(1).max() > 6
    return "the filters hide a part of the noise" if hidden else "" if len(changed) else "the motor speed did not change"


def _rotors(flight, spectra, comb) -> list[dict]:
    """The line of each motor from its own output, or [] when the spectra [W, F] do not agree with the outputs.

    The speed of motor i is K times its commanded speed. One K must put all motors on a line, each in its own spectrum (_comb).
    Rotors with almost the same speed, and rotors that change their speed in the wind, then have their own line."""
    if comb is None:
        return []
    f, (hover, height) = flight.f, comb
    scales = np.arange(math.log(12 / hover.min()), math.log(0.42 * flight.hz / hover.max()), 0.0025)
    if not len(scales):
        return []
    at, teeth, score = _teeth(flight, comb, scales)
    best = int(np.argmax(score))
    if score[best] < 10:
        return []
    for k in (4, 3, 2):  # the best scale can be the one of the blade-pass lines
        near = np.flatnonzero(np.abs(scales - scales[best] + math.log(k)) < 0.03)
        if len(near) and score[near].max() > max(8.0, score[best] - 25):
            low = near[np.argmax(score[near])]
            loss = _loss(flight, None, float(np.median(at[low])))
            if loss is None or loss > STAYS or np.ptp(at[low]) > 0.06 * at[low].mean():  # not one wide peak: a mode at 1/k of the speed
                best = int(low)
                break
    out, width = [], max(0.01 * float(at[best].mean()), f[1])
    for i, (hz, h) in enumerate(zip(at[best], height)):  # motors are not equal: up to 4% from the common scale, 1% costs 1 dB and 3% cost 9 dB
        off = np.linspace(-0.04, 0.04, 81)
        level = np.interp(hz * (1 + off), f, h)
        k = int(np.argmax(level - (100 * off) ** 2))
        out.append({"hz": float(hz * (1 + off[k])), "db": float(level[k]), "width": width, "motor": i})
    return sorted(out, key=lambda p: p["hz"])


def lines(flight) -> dict:
    """What the spectra before the filters show: motors: the motor lines (peaks). mode: the bending mode (a peak) or None.
    why: why there is no mode. doubt: why there are no motors, when the log has lines that can be a false answer. comb: _comb."""
    f, steady = flight.f, flight.steady

    def peaks(axis, floor, need):  # the median over the windows: a line of one stick movement is not in it
        level = db(np.median((mean if axis is None else flight.before[:, axis])[steady], 0))
        return [p | {"axis": axis, "loss": _loss(flight, axis, p["hz"]), "over": p["db"] - need, "need": need} for p in _peaks(f, level, floor(level), need)]

    error = lambda axes, windows=None: 5.4 / math.sqrt(0.6 * (steady.sum() if windows is None else windows) * axes)  # of the median (dB), with half overlap

    def bumps(axis):
        """The peaks that can be a mode. The noise often has a slope: the mean of the two sides is the noise at the peak."""
        need = max(MODE_DB, 5 * error(3)) if axis is None else max(MODE_DB + 2, 5 * error(1))

        def floor(level):
            low, high = _sides(f, level, lines)
            return np.fmax(np.where(np.isnan(low + high), np.fmax(low, high), 0.5 * (low + high)), np.fmax(low, high) - need + EDGE_DB)

        return peaks(axis, floor, need)

    def repeats(p, windows):
        """The peak p is also in these windows (a mask), at half of its necessary height or more, and it is not noise."""
        need = max(0.5 * p["need"], 3 * error(3 if p["axis"] is None else 1, windows.sum()))
        level = db(np.median((mean if p["axis"] is None else flight.before[:, p["axis"]])[windows], 0))
        low, high = _sides(f, level, lines)
        over = level - np.fmax(0.5 * (low + high), np.fmax(low, high) - p["need"])
        return np.nanmax(over[np.abs(f / p["hz"] - 1) <= 0.05]) > need

    mean = flight.before.mean(1)
    is_copy = lambda p: bool(_copies(flight, np.array([p["hz"]]))[0])
    every = [p for p in peaks(None, lambda level: _floor(f, level), max(MIN_DB, 5 * error(3))) if not is_copy(p)]
    comb = _comb(flight, mean)
    motors = _rotors(flight, mean, comb) or _motors(every)
    if doubt := _doubt(flight, mean, motors, comb):
        return {"motors": [], "mode": None, "why": doubt, "doubt": doubt, "peaks": every}
    if not motors:
        return {"motors": [], "mode": None, "why": "without a line of each motor, a motor line and a mode look the same", "doubt": "", "peaks": every, "comb": comb}
    found, why, lines = [], "", [k * m["hz"] for m in motors for k in (1, 2, 3)]

    def of_motor(p):
        """p is a motor line, or a harmonic: one above half the sample rate shows at a lower place."""
        if flight.source == RATE_ONLY and db(np.abs(_notch_gain(flight.notches, np.array([p["hz"]]), flight.gyro_hz)) ** 2)[0] < -15:
            return True  # the notch took too much for a judgement
        speeds = [m["hz"] for m in motors]
        # rotors wander, so the harmonics of two rotors with almost the same speed fill the space between them
        speeds += [x for a, b in zip(speeds, speeds[1:]) if b < 1.1 * a for x in np.linspace(a, b, 4)[1:3]]
        harmonics = np.array([k * x for x in speeds for k in range(1, 7) if k < 5 or 2 * k * x < flight.hz])
        if flight.source == RATE_ONLY and len(harmonics):  # the filters are before the log: a line that they take away does not fold
            harmonics = harmonics[(harmonics < 0.5 * flight.hz) | (db(np.abs(gain(flight, harmonics)) ** 2) > -6 - max(m["db"] for m in motors))]
        folded = _fold(harmonics, flight.hz).tolist()
        if (uneven := abs(flight.params.get("SIM_RATE_HZ", flight.gyro_hz) - flight.gyro_hz)) > 1:
            # SITL samples its gyro steps of 1/1200 s at 1 kHz: a line has copies. Only the raw log has the sample times, and _fill removes
            # the copies of the lines below 0.35 of the rate
            real = [q["hz"] for q in every if q["hz"] > 0.35 * flight.hz] if flight.source == RAW else [k * m["hz"] for m in motors for k in (1, 2, 3)]
            real.append(0.0)  # the slow motion
            folded += [abs(n * uneven + sign * x) for x in real for n in (1, 2, 3) for sign in (1, -1)]
        return any(abs(x - p["hz"]) < max(0.03 * p["hz"], 2.5 * f[1]) for x in folded)

    lowest = MODE_BAND[0] if flight.slow else 2 * MODE_BAND[0]
    for axis in (None, 0, 1, 2):
        for p in bumps(axis):
            if not lowest <= p["hz"] <= min(MODE_BAND[1], 0.42 * flight.hz) or not MIN_WIDTH < p["width"] / p["hz"] < MAX_WIDTH or of_motor(p):
                continue
            if p["loss"] is None:
                why = "the motor speed did not change, so a motor line and a mode look the same: include the takeoff and move the sticks"
            elif p["loss"] < STAYS and not is_copy(p):
                found.append(p)
    if flight.source == RATE_ONLY and found:  # each peak has copies, not only a motor line
        level = db(np.median(flight.after[steady], 0).mean(0))  # as logged
        low, high = _sides(f, level, lines)
        logged = _peaks(f, level, np.where(np.isnan(low + high), np.fmax(low, high), 0.5 * (low + high)), MODE_DB)
        height = lambda p: float(np.interp(p["hz"], f, level))
        copy_of = lambda p, q: height(q) > height(p) + COPY_DB and any(
            abs(float(_fold(flight.gyro_hz + sign * q["hz"], flight.hz)) - p["hz"]) < max(p["width"], 2.5 * f[1]) for sign in (1, -1))
        motor = lambda q: any(abs(q["hz"] - x) < max(0.03 * x, 2.5 * f[1]) for x in lines)  # is_copy has judged these
        found = [p for p in found if not any(copy_of(p, q) for q in logged if not motor(q))]

    def thin(p):
        """p is a line that the motors do not change: a fan, a power supply. The windows of 1 s do not show this below 100 Hz."""
        at, power = flight.slow
        near = np.abs(at / p["hz"] - 1) < 0.06
        top = at[near][np.argmax(power[near])]
        return power[np.abs(at - top) < 2.5 * at[1]].sum() > THIN * power[near].sum()

    if flight.slow and (thick := [p for p in found if not thin(p)]) != found:
        found, why = thick, "a thin line that stays when the motors change speed is not a part of the frame"
    best = max(found, key=lambda p: p["over"], default=None)
    first = np.cumsum(steady) <= steady.sum() / 2
    if best and not (repeats(best, steady & first) and repeats(best, steady & ~first)):
        best, why = None, f"a peak at {best['hz']:.0f} Hz is not in both halves of the hover"
    if best and flight.slow and best["hz"] < SLOW_MODE:
        at, power = flight.slow
        near = np.abs(at / best["hz"] - 1) < 0.1
        near &= power > 0.5 * power[near].max()
        best |= {"hz": float(power[near] @ at[near] / power[near].sum())}
    return {"motors": motors, "mode": best, "why": "" if best else why or "no peak that stays when the motors change speed", "doubt": "", "peaks": every, "comb": comb}


# ---- the verdict


def crossover(path, params, window) -> tuple[float, str] | None:
    """The highest gain crossover of the roll and pitch rate loops (Hz, axis), or None when the sticks did not move in the window.

    The response of the rate to the mixer command comes from the log, and the controller from the logged gains."""
    from . import calibrate

    rows = logs.read(path, ("RATE",)).get("RATE")
    if rows is None:
        return None
    take = (rows["t"] >= window[0]) & (rows["t"] <= window[1])
    t = rows["t"][take]
    if len(t) < 1000:
        return None
    dt = float(np.median(np.diff(t)))
    grid, freq, found = np.arange(t[0], t[-1], dt), np.geomspace(1.0, 10.0, 25), []
    for axis, key in (("roll", "RLL"), ("pitch", "PIT")):
        gains = [params.get(f"{'Q_A' if f'Q_A_RAT_{key}_P' in params else 'ATC'}_RAT_{key}_{name}", 0.0) for name in ("P", "I", "D", "FLTD", "FLTE")]
        target, rate, out = (np.interp(grid, t, rows[name][take]) for name in logs._RATE[axis])
        if not np.ptp(target) or not np.ptp(out):
            continue
        response, coherence = calibrate._response(np.radians(target), out, np.radians(rate), dt, freq)
        good = (coherence > STICK_COHERENCE) & np.isfinite(response)
        if good.sum() < 8 or not gains[0] > 0:
            continue
        w = 2 * np.pi * freq[good]
        authority = np.median(np.abs(response[good]) * w * np.hypot(1, MOTOR_LAG * w))  # rad/s^2 for each unit of command
        p, i, d, fltd, flte = gains
        dense = np.geomspace(1.0, 60.0, 400)
        s = 2j * np.pi * dense
        low = lambda hz: 1 / (1 + s / (2 * np.pi * hz)) if hz > 0 else 1.0
        loop = np.abs((p + i / s + d * s * low(fltd)) * low(flte)) * authority / np.abs(s * (MOTOR_LAG * s + 1))
        above = np.flatnonzero(loop > 1)
        if len(above) and above[-1] < len(dense) - 1:
            found.append((float(dense[above[-1]]), axis))
    return max(found, default=None)


def _round(x):
    return float(f"{x:.4g}")


def _multiple(flight, found) -> int:
    """k when lines are also at k times the motor lines (or the log ends below them), and these can be the motors: a loose part can turn at 1/k of the motor speed, and
    its line looks like the motor line, with the true motor line as its blade-pass line. 1: no such lines, or the log shows what is true."""
    motors, comb = found["motors"], found["comb"]
    hz = np.array([p["hz"] for p in motors])
    if comb is None or "motor" not in motors[0]:
        return 1
    each = [p["motor"] for p in motors]
    height = lambda x: np.array([comb[1][i][np.abs(flight.f / at - 1) < 0.02].max(initial=-20.0) for i, at in zip(each, x)])
    seen = lambda k: k * hz.max() < 0.48 * flight.hz
    lines = [k for k in (2, 3, 4) if not seen(k) or height(k * hz).min() > MIN_DB]  # lines that can be there
    rpm = None if flight.telemetry is None else np.array([np.median(flight.commands[i][flight.steady]) for i in each])
    is_motor = lambda k: np.abs(rpm / (k * hz) - 1).max() < AGREES if rpm is not None else any(abs(c / (k * hz.mean()) - 1) < 0.1 for n in flight.notches for c in n["centres"][:1])
    if is_motor(1):
        return 1
    return next((k for k in lines if is_motor(k) or seen(k) and height(k * hz).mean() > height(hz).mean() + TWICE_DB), 1)


def _poles(flight, motors) -> tuple[str, dict]:
    """("", {}) when the ESC telemetry agrees with the motor lines or is not in the log. Else what is wrong, and the pole number that
    corrects it when the log proves it: the RPM is above the motor lines, and _multiple finds no line at the RPM."""
    if flight.telemetry is None or not all("motor" in p for p in motors):
        return "", {}
    rpm = np.array([60 * np.median(flight.commands[p["motor"]][flight.steady]) for p in motors])
    ratio = 60 * np.array([p["hz"] for p in motors]) / rpm
    if np.abs(ratio - 1).max() < AGREES:
        return "", {}
    params, scale = flight.params, float(np.median(ratio))
    says = f"the RPM of the ESC telemetry and the motor lines do not agree: the lines are at {scale:.2f} times the RPM"
    name = next((name for name, masks in (("SERVO_BLH_POLES", ("SERVO_BLH_MASK", "SERVO_BLH_BDMASK")), ("SERVO_FTW_POLES", ("SERVO_FTW_MASK",)))
                 if any(params.get(mask, 0) for mask in masks) and params.get(name, 0) > 0), "")
    poles = params.get(name, 0) / scale
    even = 2 * round(poles / 2)
    if not name or scale > 1 - AGREES or abs(poles - even) > 0.5 or np.ptp(ratio) > 0.04 * scale:
        return says + ". Check the number of motor poles", {}
    return f"{says}. {name} is {params[name]:.0f}, and {even} poles agree with the lines: count the magnets of a motor", {name: even}


def _corrected(flight, motors, follows) -> tuple[str, dict]:
    """What is wrong with the filters of a flight, and the parameters that correct it. All notches have centres. follows: the ESC
    telemetry gives the motor speed, if the log has it."""
    params, slow, fast = flight.params, motors[0]["hz"], motors[-1]["hz"]
    hz = 0.5 * (slow + fast)
    band = min(max(0.5 * slow + (fast - slow), 0.5 * hz, 5.0), 250.0)  # as export.notch
    power = np.array([10 ** (p["db"] / 10) * p["width"] for p in motors])
    notch = next((k for k in flight.notches if k["name"] == "INS_HNTCH"), None)
    wrong, new = "", {}
    if not flight.notches:
        wrong = "the harmonic notch is off"
        rate, bad = flight.telemetry or (0.0, 1.0)
        source = {"INS_HNTCH_MODE": 1, "INS_HNTCH_FREQ": hz, "INS_HNTCH_BW": band, "INS_HNTCH_REF": flight.hover}
        if follows and rate > TELEMETRY_HZ and bad < TELEMETRY_BAD:  # as export.notch: FREQ is the lowest frequency of the notch
            source = {"INS_HNTCH_MODE": 3, "INS_HNTCH_FREQ": 0.5 * hz, "INS_HNTCH_BW": 0.5 * band, "INS_HNTCH_REF": 1}
        new = {"INS_HNTCH_ENABLE": 1} | source | {"INS_HNTCH_ATT": 40, "INS_HNTCH_HMNCS": int(params.get("INS_HNTCH_HMNCS", 3))}
    else:
        left = np.abs(_notch_gain(flight.notches, np.array([p["hz"] for p in motors]), flight.gyro_hz)) ** 2
        taken = float(db(power @ left / power.sum()))
        if taken > NOTCH_DB and notch is None:
            wrong = f"INS_HNTCH is off, and INS_HNTC2 at {flight.notches[0]['centres'][0]:.0f} Hz takes only {-taken:.0f} dB off the motor noise at {hz:.0f} Hz"
        elif taken > NOTCH_DB:
            wrong = f"the notch is at {notch['centres'][0]:.0f} Hz and takes only {-taken:.0f} dB off the motor noise at {hz:.0f} Hz"
            weak = {"INS_HNTCH_ATT": 40} if notch["att"] < 20 else {}
            weak |= {} if notch["harmonics"] & 1 else {"INS_HNTCH_HMNCS": notch["harmonics"] | 1}  # no notch at the motor frequency
            if weak and abs(notch["centres"][0] / hz - 1) < 0.1:
                new = weak
            elif notch["mode"] in (0, 1):
                new = {"INS_HNTCH_FREQ": hz, "INS_HNTCH_BW": band} | ({"INS_HNTCH_REF": flight.hover} if notch["mode"] == 1 else {})
            elif notch["freq"] > hz:  # the lowest frequency of the notch
                new = {"INS_HNTCH_FREQ": 0.5 * hz, "INS_HNTCH_BW": 0.5 * band}
            else:
                weak = {}
                wrong += ". Its speed source is wrong: check the motor poles (SERVO_BLH_POLES) and the RPM sensor"
            new = new | weak
    cutoff = params.get("INS_GYRO_FILTER", 20.0)
    if not GYRO_FILTER[0] * hz <= cutoff <= GYRO_FILTER[1] * hz and not (cutoff <= 20 and hz <= 40):
        wrong += ("; " if wrong else "") + f"the gyro filter is too {'high' if cutoff > hz / 2 else 'low'} for motors at {hz:.0f} Hz"
        new["INS_GYRO_FILTER"] = int(min(max(round(0.5 * hz), 20), 256))
    return wrong, new


def _with(flight, new):
    """The flight with the parameters `new` of the first notch and of the gyro filter, for the gain of these filters in the hover."""
    params, notches = flight.params | new, [k for k in flight.notches if k["name"] != "INS_HNTCH"]
    get = lambda key: float(params.get("INS_HNTCH_" + key, 0))
    if get("ENABLE"):
        mode, ref = int(get("MODE")), get("REF")  # mode 3 and more: _corrected puts the lowest frequency at half of the motors
        centre = get("FREQ") * (1.0 if mode == 0 or ref <= 0 else math.sqrt(flight.hover / ref) if mode == 1 else 2.0)
        old = next((k["centres"] for k in flight.notches if k["name"] == "INS_HNTCH"), [])
        notches.insert(0, {"name": "INS_HNTCH", "mode": mode, "freq": get("FREQ"), "bw": get("BW"), "att": get("ATT"), "ref": ref, "harmonics": int(get("HMNCS")),
                           "options": int(get("OPTS")), "centres": [centre] if new.keys() & {"INS_HNTCH_FREQ", "INS_HNTCH_REF", "INS_HNTCH_MODE"} else old})
    return replace(flight, params=params, notches=notches)


def analyse(path) -> dict:
    """The noise verdict of a log, for `ardumorph analyze`, `ardumorph calibrate` and the app. All values are JSON values.

    source: the gyro data, "" without data. motors: Hz of each motor line. mode: Hz of the bending mode or None. changes and next:
    [[name, value in the log or None, new value]]: the correction, and the log settings for the next flight. multiple: the motors can also
    turn at this many times the motor lines. phase, phase_new: of the filters at the crossover (deg), as flown and with the correction."""
    params = logs.read_params(path)
    more = [[name, params.get(name), value] for name, value in RAW_LOG.items() if params.get(name) != value]
    flight = load(path)
    out = {"source": "", "motors": [], "motor_db": None, "mode": None, "mode_db": None, "why": "", "wrong": "", "unsure": "", "changes": [], "next": more,
           "telemetry": "", "before": None, "after": None, "delay_ms": None, "crossover": None, "axis": "", "phase": None, "phase_new": None, "multiple": 1}
    if isinstance(flight, str):
        return out | {"unsure": flight}
    found, steady = lines(flight), flight.steady
    motors, mode = found["motors"], found["mode"]
    out |= {"source": f"{flight.source}, {flight.hz:.0f} Hz", "windows": int(steady.sum()), "next": [] if flight.source != RATE_ONLY else more,
            "motors": [_round(p["hz"]) for p in motors], "motor_db": round(max(p["db"] for p in motors), 1) if motors else None, "why": found["why"]}
    if mode:
        out |= {"mode": _round(mode["hz"]), "mode_db": round(mode["db"], 1)}
    band = flight.f > 20.0
    rms = lambda x: _round(math.degrees(math.sqrt(float(np.median(x[steady], 0)[:, band].mean(0).sum()) * flight.f[1] / math.log(2))))
    out |= {"before": rms(flight.before), "after": rms(flight.after)}
    slow = 1.0
    out["delay_ms"] = _round(-float(np.angle(gain(flight, np.array([slow])))[0]) / (2 * math.pi * slow) * 1e3)
    busy = flight.middle[np.argmax(np.convolve(np.minimum(flight.sticks, 20.0), np.ones(21), "same"))]  # the part with the most stick movement
    if at := crossover(path, flight.params, (busy - 60, busy + 60)):
        phase = lambda flight: _round(-math.degrees(float(np.angle(gain(flight, np.array([at[0]])))[0])))
        out |= {"crossover": _round(at[0]), "axis": at[1], "phase": phase(flight)}
    if not all(k["centres"] for k in flight.notches):
        out["unsure"] = "the log has no FCNS message with the frequency of the notch"
    elif found["doubt"]:
        out["unsure"] = found["doubt"]
    elif motors and (k := _multiple(flight, found)) > 1:
        hz = 0.5 * (motors[0]["hz"] + motors[-1]["hz"])
        out |= {"multiple": k, "unsure": f"the motors turn at {hz:.0f} Hz with blade-pass lines at {k * hz:.0f} Hz, or they turn at {k * hz:.0f} Hz and a loose part gives "
                f"the lines at {hz:.0f} Hz", "telemetry": _poles(flight, motors)[0]}
    elif motors:
        telemetry, poles = _poles(flight, motors)
        wrong, new = _corrected(flight, motors, follows=not telemetry or bool(poles))
        later = {name: x for name, x in params.items() if name.startswith(("INS_HNTCH", "INS_GYRO_FILTER")) and x != flight.params.get(name)}
        if later and wrong and not _corrected(_with(flight, later), motors, follows=False)[0]:
            wrong, new = wrong + ". The parameters at the end of the log correct this", {}
        new, out["telemetry"] = poles | new, telemetry
        old = {name: _round(params[name]) if name in params else None for name in new}  # the log has 32-bit values: 0.3 reads 0.30000001
        out |= {"wrong": wrong, "changes": [[name, old[name], _round(value)] for name, value in new.items() if old[name] != _round(value)]}
        if at and any(name.startswith("INS_") for name, _, _ in out["changes"]):
            out["phase_new"] = phase(_with(flight, new))
    return out


def text(result) -> list[str]:
    """The verdict of analyse() in 8 lines or less."""
    show = lambda rows: ", ".join(f"{name} {'not set' if old is None else f'{old:g}'} -> {new:g}" for name, old, new in rows)
    if not result["source"] and result["unsure"]:
        return [f"gyro noise: cannot tell, {result['unsure']}"]
    if not result["source"]:
        return [f"gyro noise: the log has no gyro data for it. For the next flight, set {show(result['next']) or 'INS_RAW_LOG_OPT 9 and hover for 30 s'}"]
    out = [f"gyro noise: {result['source']}, {result['windows']} windows of hover"]
    if result["motors"]:
        hz = result["motors"]
        show_hz = ", ".join(f"{x:.1f}" for x in hz) if len(hz) < 5 else f"{hz[0]:.1f} to {hz[-1]:.1f}"
        out.append(f"motor lines: {show_hz} Hz{f' or {k} times that' if (k := result['multiple']) > 1 else ''}, {result['motor_db']:.0f} dB over the noise")
    else:
        out.append(f"motor lines: cannot tell, {result['unsure'] or 'no line in the hover follows the motors'}")
    out.append(f"bending mode: {result['mode']:.1f} Hz, {result['mode_db']:.0f} dB over the noise" if result["mode"] else f"bending mode: not found ({result['why']})")
    phase = f": {result['phase']:.0f} deg of phase at the {result['axis']} crossover of about {result['crossover']:.0f} Hz" if result["crossover"] else ""
    out.append(f"filters: gyro noise {result['before']:.3g} -> {result['after']:.3g} deg/s, delay {result['delay_ms']:.1f} ms{phase}")
    if result["unsure"]:
        out.append(f"filter verdict: cannot tell, {result['unsure']}")
    elif result["motors"]:
        out.append(f"filter verdict: {result['wrong'] or 'the notch and the gyro filter agree with the motor lines'}")
    if result["telemetry"]:
        out.append(f"ESC telemetry: {result['telemetry']}")
    if result["changes"]:
        out.append("change: " + show(result["changes"]))
        if any(name.startswith("INS_") for name, _, _ in result["changes"]):
            new = f"take {result['phase_new']:.0f} deg at the crossover, {result['phase']:.0f} deg before" if result["phase_new"] is not None else "have another phase"
            out.append(f"after the change, the filters {new}: tune again before the flight")
    if result["next"]:
        out.append(f"for a better answer in the next flight: {show(result['next'])}")
    return out
