"""Gyro noise of a hover log: the motor lines, the bending mode of the frame, and what the gyro filters do with them.

A motor line moves with the throttle, and the bending mode stays: the climb and the landing give the change. But a loose part can turn
with the motors, a blade-pass line looks like the line of a faster motor, and a fan can stay. So this module measures and explains. It gives a
correction only when the log has the RPM of the motors (_unsure). The user confirms its condition (text) and the bending mode (mode_text).
"""

import math
from dataclasses import dataclass, replace

import numpy as np

from . import logs

MIN_DB = 4.0  # height of a motor line over the noise near it
MODE_DB = 3.0  # height of a mode in the mean of the 3 axes over the noise near it; on one axis 2 dB more. False peaks: 2 dB, on one axis 4.4 dB
STAYS = 3.0  # dB. When the motors change speed, a motor line loses more than this at its place (SITL: 3.7 and more), and a mode less (2.3 or less)
MOVES = 2.0  # error of the shape of a peak at its place over the error at its place times the motor speed (_stays): lines 4.2 and more, modes 1.6 or less
MODE_BAND = (10.0, 250.0)  # Hz: below is the motion of the vehicle, above no mode has an effect on the control loop
MIN_WIDTH = 0.015  # half-power width of a mode over its frequency: 0.75% damping. A thinner line is not a part of the frame
THIN = 0.8  # share of the power near a peak within 1.5% of it, or in 5 frequency steps of the 4 s windows: a line has more, the modes of the reference set 0.61 or less
MAX_WIDTH = 0.25  # half-power width of a mode over its frequency. A wider peak is the control loop
IDLE = 0.02  # throttle: below this the vehicle does not fly. A light racer hovers at 0.04
MIN_WINDOWS = 12  # of the hover: 6 s. Fewer can be the time between two hovers with two payloads
MAX_WINDOWS = 600  # 5 minutes of flight with half overlap: more windows do not change the spectra
STEADY = 0.02  # speed change of the motors in the hover windows
CHANGED = 0.035  # speed change of the motors in the windows that separate a motor from a mode
STICKS = 3.0  # command activity over the activity in the hover: the motors change their speeds against each other
WEAK_DB = 0.7  # mean height over all motors of a line at 1/2, 1/3 or 1/4 of the motor speed. Without such a line: 0.6 or less
CLEAR_DB = 20.0  # mean height of the motor lines for a correction: a weaker line of the motors at 1/2, 1/3 or 1/4 is then not under the noise
NOTCH_DB = -6.0  # the notch takes at least this off the power of the motor lines
STICK_COHERENCE = 0.8  # of the stick movement and the rate, for the crossover: with 0.6, one SITL log gave 29 Hz for a loop of 6 Hz
HELICOPTERS = (6, 11, 13)  # FRAME_CLASS: the functions of motor 1 to 4 are the swashplate and the tail
MOTOR_FUNCTIONS = (*range(33, 41), *range(82, 86))  # SERVOn_FUNCTION of motor 1 to 12
SERVOS = {7: (39,), 8: (33, 34, 35, 36), 9: (33, 34, 35, 36)}  # FRAME_CLASS: motor functions that are a servo (tail of a Tricopter, flaps)
SPEED_CURVE = 0.8  # motor speed over the throttle of its ESC, as a power: within 1.3% on the reference set, from 0.19 to 0.94
SPEED_CURVES = (0.8, 0.6, 0.7, 0.9, 1.0, 1.1)  # the comb tries each: a real ESC and propeller can have another one
SLOW_MODE = 25.0  # Hz: below this the slope of the control loop is under the mode, and the 1.2 Hz steps of the 1 s windows give up to 5% of error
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
FILTERS = ("INS_HNT", "INS_GYRO_FILTER")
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
    begin = head["SampleUS"] * 1e-6 if "SampleUS" in head else head["t"]  # the row itself comes up to some seconds after the samples
    rows, order, xyz = {}, data["seqno"], np.stack([data[k] for k in "xyz"], 1)  # [rows, 3, 32]
    for i, number in enumerate(data["N"].tolist()):
        rows.setdefault(number, []).append(i)
    n, hz = int(np.median(head["smp_cnt"][use])), float(np.median(head["smp_rate"][use]))
    w, t, spectra = np.hanning(n), [], []
    for number, count, scale, at in zip(*(x[use].tolist() for x in (head["N"], head["smp_cnt"], head["mul"], begin))):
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


def _flown(log, start, end, watch=FILTERS) -> tuple[dict, bool]:
    """The parameters of the flight, and if one that starts with a name in `watch` changed between start and end (s). The user can change them after it."""
    rows, out, changed = log.get("PARM", {}), {}, False
    if {"Name", "Value"} <= rows.keys():
        for t, name, value in zip(rows["t"].tolist(), rows["Name"].tolist(), rows["Value"].tolist()):
            if t <= end:
                changed |= t > start and name.startswith(watch) and out.get(name.strip(), value) != value
                out[name.strip()] = value
    return out, changed


# ---- the filters


def notch_response(f, hz, centre, bandwidth, attenuation, harmonics: int, options: int):
    """Complex response of one ArduPilot harmonic notch (HarmonicNotchFilter): the biquads of all harmonics in series."""
    base = max(centre, 0.52 * bandwidth)  # HarmonicNotchFilter::init: for the quality factor and the spread
    count = 2 if options & 1 else 3 if options & 16 else 5 if options & 64 else 1  # as num_composite_notches
    spread = bandwidth / (32 * base) if count > 1 else 0.0
    offsets = {1: (0,), 2: (-1, 1), 3: (-1, 0, 1), 5: (-2, -1, 0, 1, 2)}[count]
    z = np.exp(-2j * np.pi * np.asarray(f, float) / hz)
    out = np.ones_like(z)
    for harmonic in (k + 1 for k in range(16) if harmonics >> k & 1 and centre * (k + 1) < 0.48 * hz and bandwidth > 0):
        for offset in offsets:
            c, bw = centre * harmonic * (1 + offset * spread), bandwidth / count
            a2 = 10 ** (-attenuation / 20)
            octaves = 2 * math.log2(base / (base - bw / 2))  # one Q for all harmonics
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
    """The enabled harmonic notches with their centres (Hz) in the hover windows. No centres: the log does not show them. With
    INS_HNTCH_REF 0, the notch stays at INS_HNTCH_FREQ in all modes (AP_Vehicle::update_dynamic_notch)."""
    out = []
    for number, name in enumerate(("INS_HNTCH", "INS_HNTC2")):
        if not params.get(name + "_ENABLE", 0):
            continue
        get = lambda key, default: float(params.get(f"{name}_{key}", default))
        notch = {"name": name, "mode": int(get("MODE", 1)) if get("REF", 0) > 0 else 0, "freq": get("FREQ", 80), "bw": get("BW", 40), "att": get("ATT", 40), "ref": get("REF", 0),
                 "harmonics": int(get("HMNCS", 3)), "options": int(get("OPTS", 0))}
        centres, lowest = [], notch["freq"] * (get("FM_RAT", 1.0) if notch["mode"] == 1 else 1.0)
        for table, fields in (("FCNS", ("CF",)), ("FCN", tuple(f"CF{k}" for k in range(1, 7)))):  # the centres that the filter had
            if table in log and "I" in log[table]:
                rows = log[table]
                here = (rows["I"] == number) & _near(rows["t"], middle)
                centres += [float(np.median(rows[k][here])) for k in fields if here.any() and k in rows and np.median(rows[k][here]) > 0]
        if not centres and notch["mode"] in (0, 1):  # the other modes follow the motor speed: only the log knows it
            centres = [max(notch["freq"] * math.sqrt(max(hover, 1e-3) / notch["ref"]), lowest) if notch["mode"] else notch["freq"]]
        out.append(notch | {"centres": centres, "lowest": lowest})
    return out


def _notch_gain(notches, f, hz):
    """The quality factor of a notch comes from its parameters (HarmonicNotchFilter::init), so its width moves with its centre."""
    out = np.ones(np.shape(f), complex)
    for k in notches:
        many = k["options"] & 2 and len(k["centres"]) > 1
        for centre in k["centres"] if many else k["centres"][:1]:
            out = out * notch_response(f, hz, centre, k["bw"] * centre / (k["freq"] or 1.0), k["att"], k["harmonics"], k["options"])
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


def _stays(flight, p) -> bool:
    """The peak p stays at its place when the motors change speed. In a gentle climb a line moves less than the width of a window, and the line of
    another motor can come to its place. So the shape of the spectrum near the peak must not move with the motor speed."""
    if p["loss"] is None or p["loss"] > STAYS:
        return False
    climb = flight.changed & (np.abs(flight.speed - 1) > CHANGED)
    if climb.sum() < 2:  # the stick movements alone do not show it: a line below 30 Hz stays in its window
        return flight.rate is not None and p["hz"] < 0.42 * flight.rate.hz and _stays(flight.rate, p)
    spectra = flight.before.mean(1) if p["axis"] is None else flight.before[:, p["axis"]]
    at = flight.f[np.abs(flight.f - p["hz"]) <= max(0.12 * p["hz"], 4 * flight.f[1])]
    shape = lambda windows, speed: db(np.median([np.interp(at * s, flight.f, row) for s, row in zip(speed[windows], spectra[windows])], 0))
    still = np.ones(len(flight.speed))
    fixed, moved = (np.std(shape(climb, speed) - shape(flight.steady, still)) for speed in (still, flight.speed))
    return bool(fixed < MOVES * moved)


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
    filtered: bool = False  # the log has only the gyro after the filters
    slow: tuple | None = None  # (f, PSD before the filters [F]) from windows of 4 s of the hover: the width of a mode, and the frequency of a low one

    @property
    def good(self):
        return np.logical_and.reduce([np.isfinite(x[:, :, 0]).all(1) for x in (self.before, self.after) if x is not None])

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
    params, changed = _flown(log, start, end)
    if changed:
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
        gyro_hz = float(np.median(log["IMU"]["GHz"][log["IMU"]["I"] == log["IMU"]["I"].min()])) or gyro_hz  # the first gyro can be off
    speed = np.sqrt(mean_throttle(middle, 1.0) / hover)
    aloft = np.interp(middle, *height) > logs.AIRBORNE
    esc = _telemetry(log, params, middle, aloft)
    flight = Flight(source, hz, f, middle, None, None, speed, _activity(log, middle), _commands(log, params, middle) if esc is None else esc[0], hover, params,
                    _notches(log, params, hover, middle[aloft & (np.abs(speed - 1) < STEADY)]), gyro_hz, aloft, None if esc is None else esc[1:])
    if before is not None:
        flight.before = before[2]
    if after is not None:
        flight.after = after[2] if before is None or after[2].shape == before[2].shape else None
    # remove the known filters: the notch moves with the throttle, and its exact depth in flight is not known: 25 dB at most. The gyro
    # filter takes everything at half the sample rate: 60 dB at most
    filters = lambda f, speed: np.maximum(np.abs(gain(flight, f, speed, lowpass=0.0)) ** 2, 10**-2.5) * np.maximum(np.abs(gain(flight, f, notches=[])) ** 2, 1e-6)
    rest = flight.steady[::4]
    if slow and slow[0] is not None and np.isfinite(slow[0][2][rest]).any():
        _, at, spectra = slow[0]
        flight.slow = at, np.nanmedian(spectra[rest], 0).mean(0) / (filters(at, None) if before is None else 1.0)
    if flight.before is None:
        flight.before, flight.filtered = flight.after / filters(f, speed)[:, None], True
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
        moved = [k | {"centres": [max(c * s, min(k["lowest"], c)) if k["mode"] else c for c in k["centres"]]} for k in notches]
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


def _doubt(flight, spectra, peaks) -> str:
    """Why the lines of these peaks can be at another place than the log shows, or ""."""
    hz = np.array([p["hz"] for p in peaks])
    if flight.source == BATCHES and flight.f[1] > COARSE * hz.min():
        return f"a gyro batch is too short: its frequency step is {flight.f[1]:.1f} Hz"
    changed = np.flatnonzero(flight.good & (np.abs(flight.speed - 1) > CHANGED))
    if len(changed) < 3:
        return ""

    def height(window, x):
        near, level = np.abs(flight.f - x), db(spectra[window])
        return level[near <= max(0.015 * x, flight.f[1])].max() - np.median(level[near < 0.15 * x]) if 5 < x < flight.f[-1] - 1 else -20.0

    # a line at x is a line of x, of rate - x (a fast motor) or of rate + x (its blade-pass line)
    direct, *folded = (np.median([[height(w, _fold(true * flight.speed[w], flight.hz)) for true in lines] for w in changed]) for lines in (hz, flight.hz - hz, flight.hz + hz))
    return "the motors can turn faster than half the log rate" if max(folded) > direct + 5 else ""


def _rotors(flight, comb) -> list[dict]:
    """The line of each motor from its own output, or [] when the spectra do not agree with the outputs. The speed of motor i is K times its
    commanded speed. One K must put all motors on a line, each in its own spectrum (_comb). Rotors with almost the same speed, and rotors that
    change their speed in the wind, then have their own line. K is 1 when lines are at the RPM of the ESC telemetry."""
    if comb is None:
        return []
    f, (hover, height) = flight.f, comb
    at, teeth, score = _teeth(flight, comb, np.linspace(-AGREES, AGREES, 49))
    best = int(np.argmax(score))
    if flight.telemetry is None or score[best] < 0 or at[best].max() > 0.48 * flight.hz:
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
                if _follow(flight, at[low]) is not False:  # a mode at 1/k of the speed stays
                    best = int(low)
                    break
    out, width = [], max(0.01 * float(at[best].mean()), f[1])
    for i, (hz, h) in enumerate(zip(at[best], height)):  # motors are not equal: up to 4% from the common scale, 1% costs 1 dB and 3% cost 9 dB
        off = np.linspace(-0.04, 0.04, 81)
        level = np.interp(hz * (1 + off), f, h)
        k = int(np.argmax(level - (100 * off) ** 2))
        out.append({"hz": float(hz * (1 + off[k])), "db": float(level[k]), "width": width, "motor": i})
    return sorted(out, key=lambda p: p["hz"])


def _follow(flight, hz) -> bool | None:
    """The lines at hz [motors] leave their place when the motors change speed. None: the motors did not change it."""
    loss = [x for x in (_loss(flight, None, x) for x in hz) if x is not None]
    return bool(np.median(loss) > STAYS) if loss else None


def _unsure(flight, found) -> str:
    """Why the log does not show which lines are the motors, or "". Only the RPM of the ESC telemetry shows it: a loose part, a belt and the
    blade-pass lines follow the motor outputs too. With a wrong pole number, the RPM is at such a line, and often another line does not fit."""
    motors, hz = found["motors"], np.array([p["hz"] for p in found["motors"]])
    if motors and flight.telemetry is not None:
        scale = float(np.median(hz / [np.median(flight.commands[p["motor"]][flight.steady]) for p in motors]))
        if abs(scale - 1) > AGREES:
            return f"the lines are at {scale:.2f} times the RPM of the ESC telemetry. Check the number of motor poles: count the magnets of a motor"
    if flight.filtered:
        return "the log has only the gyro after the filters, and these can hide the motor lines"
    if flight.telemetry is None:
        return "the log has no good ESC telemetry (RPM) of all motors, and only that shows which lines are the motors"
    if not motors:
        return "no lines agree with the RPM of the ESC telemetry"
    if not _follow(flight, hz):
        return "the motor speed did not change enough: include the takeoff and move the sticks"
    if np.mean([p["db"] for p in motors]) < CLEAR_DB:
        return f"the lines at the RPM of the ESC telemetry are less than {CLEAR_DB:.0f} dB over the noise: weaker lines of the motors can be under it"
    order = _fold(np.outer(range(1, 9), hz), flight.hz)
    odd = found["low"] + [p["hz"] for p in found["moving"] if p["hz"] > 1.03 * hz.max() and np.abs(order - p["hz"]).min() > max(0.03 * p["hz"], 2.5 * flight.f[1])]
    return f"the RPM of the ESC telemetry agrees with the lines at {hz.mean():.0f} Hz, but those at {', '.join(map(str, sorted({round(x) for x in odd})))} Hz can be the motors too. " \
           "Check the number of motor poles (count the magnets of a motor) and look for a loose part" if odd else ""


def lines(flight) -> dict:
    """What the spectra before the filters show: motors: the lines that agree with the motor outputs (peaks). moving: all lines that change with the
    motor speed. low: Hz of the peaks at a part of the motor speed. mode: the peak that can be the bending mode, or None. why: why there is no mode.
    doubt: why no line is at its true place."""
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
            return np.where(np.isnan(low + high), np.fmax(low, high), 0.5 * (low + high))

        return peaks(axis, floor, need)

    def repeats(p, windows):
        """The peak p is also in these windows (a mask), at half of its necessary height or more, and it is not noise."""
        need = max(0.5 * p["need"], 3 * error(3 if p["axis"] is None else 1, windows.sum()))
        level = db(np.median((mean if p["axis"] is None else flight.before[:, p["axis"]])[windows], 0))
        low, high = _sides(f, level, lines)
        over = level - np.fmax(0.5 * (low + high), np.fmax(low, high) - p["need"])
        return np.nanmax(over[np.abs(f - p["hz"]) <= max(0.05 * p["hz"], f[1])]) > need

    mean = flight.before.mean(1)
    every = [p for p in peaks(None, lambda level: _floor(f, level), max(MIN_DB, 5 * error(3))) if not _copies(flight, np.array([p["hz"]]))[0]]
    comb = _comb(flight, mean)
    motors, sharp = _rotors(flight, comb), [p for p in every if p["hz"] > 12 and p["width"] < MAX_WIDTH * p["hz"]]
    moving = [p for p in sharp if not _stays(flight, p)]
    out = {"motors": motors, "mode": None, "why": "without a line of each motor, a motor line and a mode look the same", "doubt": "", "moving": moving, "low": []}
    if (motors or moving) and (doubt := _doubt(flight, mean, motors or moving)):
        return out | {"motors": [], "moving": [], "why": doubt, "doubt": doubt}
    if not motors or flight.filtered:
        return out | ({"why": "the log has only the gyro after the filters: the edge of a notch can look like a mode"} if flight.filtered else {})
    climb = flight.rate or flight  # the batches are too few to show a climb
    why = "" if (np.abs(climb.speed - 1)[climb.good] > CHANGED).sum() > 1 else "the motor speed did not change: include the takeoff and move the sticks"
    found, lines = [], [k * m["hz"] for m in motors for k in (1, 2, 3)]
    speeds = [m["hz"] for m in motors]
    # rotors wander, so the harmonics of two rotors with almost the same speed fill the space between them
    speeds += [x for a, b in zip(speeds, speeds[1:]) if b < 1.1 * a for x in np.linspace(a, b, 4)[1:3]]
    rpm = [] if flight.telemetry is None else comb[0].tolist()
    # the lines of the motors can be blade-pass lines: then the motors are at 1/2, 1/3 or 1/4 of them
    part = lambda hz, more: any(abs(hz / x - 1) < 0.03 for x in [x / k for x in speeds for k in (2, 3, 4)] + more)

    def of_motor(p):
        """p is a motor line, or a harmonic: one above half the sample rate shows at a lower place."""
        folded = _fold(np.array([k * x for x in speeds for k in range(1, 7) if k < 5 or 2 * k * x < flight.hz]), flight.hz).tolist()
        if (uneven := abs(flight.params.get("SIM_RATE_HZ", flight.gyro_hz) - flight.gyro_hz)) > 1:
            # SITL samples its gyro steps of 1/1200 s at 1 kHz: a line has copies. Only the raw log has the sample times, and _fill removes
            # the copies of the lines below 0.35 of the rate
            real = [q["hz"] for q in every if q["hz"] > 0.35 * flight.hz] if flight.source == RAW else [k * m["hz"] for m in motors for k in (1, 2, 3)]
            folded += [abs(n * uneven + sign * x) for x in real + [0.0] for n in (1, 2, 3) for sign in (1, -1)]
        return any(abs(x - p["hz"]) < max(0.03 * p["hz"], 2.5 * f[1]) for x in folded)

    def weak(k):
        """A line at 1/k of the motor speed, also under the noise: the mean over the motors, each scaled with its own speed. The slope of a mode is no line."""
        below, here, above = np.mean([np.interp(m["hz"] / k * np.array([0.93, 1.0, 1.07]), f, comb[1][m["motor"]]) for m in motors], 0)
        return motors[0]["hz"] / k > 12 and here > max(WEAK_DB, 0.5 * (below + above))

    out["low"] = [p["hz"] for p in sharp if part(p["hz"], [])] + [float(np.mean([m["hz"] for m in motors])) / k for k in (2, 3, 4) if weak(k)]
    lowest = MODE_BAND[0] if flight.slow else 2 * MODE_BAND[0]
    for p in sum(map(bumps, (None, 0, 1, 2)), []):
        if not lowest <= p["hz"] <= min(MODE_BAND[1], 0.42 * flight.hz) or not MIN_WIDTH < p["width"] / p["hz"] < MAX_WIDTH or of_motor(p):
            continue
        if part(p["hz"], rpm):
            out["low"].append(p["hz"])
        elif _stays(flight, p):
            found.append(p)

    def thin(p):
        """p is a line that the motors do not change: a fan, a power supply. The windows of 1 s do not show this below 100 Hz."""
        at, power = slow
        near = np.abs(at - p["hz"]) < max(0.06 * p["hz"], 8 * at[1])
        if not near.any():  # RATE ends below this frequency
            return False
        top = at[near][np.argmax(power[near])]
        return power[np.abs(at - top) < max(0.015 * top, 2.5 * at[1])].sum() > THIN * power[near].sum()

    slow = flight.slow or flight.rate and flight.rate.slow
    if slow and (thick := [p for p in found if not thin(p)]) != found:
        found, why = thick, "a thin line that stays when the motors change speed is not a part of the frame"
    first = np.cumsum(steady) <= steady.sum() / 2
    if (twice := [p for p in found if repeats(p, steady & first) and repeats(p, steady & ~first)]) != found:
        why, found = f"a peak at {next(p['hz'] for p in found if p not in twice):.0f} Hz is not in both halves of the hover", twice
    lowest = min(found, key=lambda p: p["hz"], default=None)  # the first mode. The same peak can be in the mean and on each axis
    best = lowest and max((p for p in found if p["hz"] < 1.1 * lowest["hz"]), key=lambda p: p["over"])
    if best and flight.slow and best["hz"] < SLOW_MODE:
        at, power = flight.slow
        near = np.abs(at / best["hz"] - 1) < 0.1
        near &= power > 0.5 * power[near].max()
        best |= {"hz": float(power[near] @ at[near] / power[near].sum())}
    return out | {"mode": best, "why": "" if best else why or "no peak that stays when the motors change speed"}


# ---- the verdict


def crossover(path, params, window, filters=lambda f: 1.0) -> tuple[float, str] | None:
    """The highest gain crossover of the roll and pitch rate loops (Hz, axis), or None when the sticks did not move in the window.

    The response of the rate to the mixer command comes from the log, and the controller from the logged gains. filters: the response of the
    gyro filters at f (Hz). The logged rate is after them."""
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
        authority = np.median(np.abs(response[good] / filters(freq)[good]) * w * np.hypot(1, MOTOR_LAG * w))  # rad/s^2 for each unit of command
        p, i, d, fltd, flte = gains
        dense = np.geomspace(1.0, 60.0, 400)
        s = 2j * np.pi * dense
        low = lambda hz: 1 / (1 + s / (2 * np.pi * hz)) if hz > 0 else 1.0
        loop = np.abs((p + i / s + d * s * low(fltd)) * low(flte) * filters(dense)) * authority / np.abs(s * (MOTOR_LAG * s + 1))
        above = np.flatnonzero(loop > 1)
        if len(above) and above[-1] < len(dense) - 1:
            found.append((float(dense[above[-1]]), axis))
    return max(found, default=None)


def _round(x):
    return float(f"{x:.4g}")


def _corrected(flight, motors) -> tuple[str, dict]:
    """What is wrong with the filters of a flight, and the parameters that correct it. All notches have centres."""
    params, slow, fast = flight.params, motors[0]["hz"], motors[-1]["hz"]
    hz = 0.5 * (slow + fast)
    band = min(max(0.5 * slow + (fast - slow), 0.5 * hz, 5.0), 250.0)  # as export.notch
    power = np.array([10 ** (p["db"] / 10) * p["width"] for p in motors])
    notch = next((k for k in flight.notches if k["name"] == "INS_HNTCH"), None)
    wrong, new = "", {}
    configured = int(params.get("INS_HNTCH_MODE", 1))
    follows = flight.telemetry[0] > TELEMETRY_HZ and flight.telemetry[1] < TELEMETRY_BAD  # the telemetry is good for a notch
    if not flight.notches:
        wrong = "the harmonic notch is off"
        low = {"INS_HNTCH_MODE": 3, "INS_HNTCH_FREQ": 0.5 * hz, "INS_HNTCH_BW": 0.5 * band, "INS_HNTCH_REF": 1}  # as export.notch: the lowest frequency
        source = low if follows else {"INS_HNTCH_MODE": 1, "INS_HNTCH_FREQ": hz, "INS_HNTCH_BW": band, "INS_HNTCH_REF": flight.hover}
        new = {"INS_HNTCH_ENABLE": 1} | source | {"INS_HNTCH_ATT": 40, "INS_HNTCH_HMNCS": int(params.get("INS_HNTCH_HMNCS", 3)) | 1}
    else:
        left = np.abs(_notch_gain(flight.notches, np.array([p["hz"] for p in motors]), flight.gyro_hz)) ** 2
        taken = float(db(power @ left / power.sum()))
        if taken > NOTCH_DB and notch is None:
            wrong = f"INS_HNTCH is off, and INS_HNTC2 at {flight.notches[0]['centres'][0]:.0f} Hz takes only {-taken:.0f} dB off the motor noise at {hz:.0f} Hz"
        elif taken > NOTCH_DB:
            wrong = f"the notch is at {notch['centres'][0]:.0f} Hz and takes only {-taken:.0f} dB off the motor noise at {hz:.0f} Hz"
            weak = ({"INS_HNTCH_ATT": 40} if notch["att"] < 20 else {}) | ({} if notch["harmonics"] & 1 else {"INS_HNTCH_HMNCS": notch["harmonics"] | 1})
            if weak and abs(notch["centres"][0] / hz - 1) < 0.1:
                new = weak
            elif follows and params.get("INS_HNTCH_MODE") == 3 and notch["ref"] != 1:
                new = {"INS_HNTCH_FREQ": 0.5 * hz, "INS_HNTCH_BW": 0.5 * band, "INS_HNTCH_REF": 1}
            elif notch["mode"] in (0, 1):  # INS_HNTCH_REF 0: the notch does not move in any mode
                new = {"INS_HNTCH_FREQ": hz, "INS_HNTCH_BW": band} | ({"INS_HNTCH_MODE": 1, "INS_HNTCH_REF": flight.hover} if configured else {})
            elif notch["freq"] > hz:  # the lowest frequency of the notch
                new = {"INS_HNTCH_FREQ": 0.5 * hz, "INS_HNTCH_BW": 0.5 * band}
            elif abs(notch["centres"][0] / hz - 1) < 0.1:  # at the motors, but too narrow for all of them
                new = {"INS_HNTCH_BW": band * notch["freq"] / notch["centres"][0]}
            else:
                weak = {}
                wrong += ". Its speed source is wrong: check the motor poles (SERVO_BLH_POLES) and the RPM sensor"
            new = new | weak
            if "INS_HNTCH_BW" in new and notch["options"] & 2:
                new["INS_HNTCH_OPTS"] = notch["options"] & ~2  # the width is for one notch over all motors, not for one at each motor
        new |= {name: max(new[name], low) for name, low in (("INS_HNTCH_FREQ", 10.0), ("INS_HNTCH_BW", 5.0)) if name in new}  # the limits of ArduPilot
    cutoff = params.get("INS_GYRO_FILTER", 20.0)
    if not GYRO_FILTER[0] * hz <= cutoff <= GYRO_FILTER[1] * hz and not (15 <= cutoff <= 20 and hz <= 40):
        wrong += ("; " if wrong else "") + (f"the gyro filter is too {'high' if cutoff > hz / 2 else 'low'} for motors at {hz:.0f} Hz" if cutoff > 0 else "the gyro filter is off")
        new["INS_GYRO_FILTER"] = int(min(max(round(0.5 * hz), 20), 256))
    return wrong, new


def _with(flight, new):
    """The flight with the parameters `new` of the first notch and of the gyro filter, for the gain of these filters in the hover."""
    old, notches = {k["name"]: k["centres"] for k in flight.notches}, _notches({}, flight.params | new, flight.hover, None)
    for k in notches:  # mode 3 and more: _corrected puts the lowest frequency at half of the motors
        moved = k["name"] not in old or new.keys() & {k["name"] + x for x in ("_FREQ", "_REF", "_MODE")}
        k["centres"] = (k["centres"] or [2 * k["freq"]]) if moved else old[k["name"]]
    return replace(flight, params=flight.params | new, notches=notches)


def analyse(path) -> dict:
    """The noise verdict of a log, for `ardumorph analyze` and `ardumorph calibrate`. All values are JSON values.

    source: the gyro data, "" without data. motors: Hz of the lines that agree with the motor outputs: with `unsure`, these can be the lines of a
    loose part. lines: [[Hz, dB over the noise, dB that the filters take]] of the lines that change with the motor speed. mode: Hz of the peak that
    can be the bending mode, or None. changes and next: [[name, value in the log or None, new value]]: the correction, and the log settings
    for the next flight. condition: when the correction is right. phase, phase_new: of the filters at the crossover (deg), as flown and with the correction."""
    params = logs.read_params(path)
    more = [[name, params.get(name), value] for name, value in RAW_LOG.items() if params.get(name) != value]
    flight = load(path)
    out = {"source": "", "motors": [], "motor_db": None, "lines": [], "mode": None, "mode_db": None, "why": "", "wrong": "", "unsure": "", "changes": [], "condition": "", "next": more,
           "before": None, "after": None, "delay_ms": None, "crossover": None, "axis": "", "phase": None, "phase_new": None}
    if isinstance(flight, str):
        return out | {"unsure": flight}
    found, steady = lines(flight), flight.steady
    motors, mode = found["motors"], found["mode"]
    shown = found["moving"][:8] + [m for m in motors if all(abs(m["hz"] / p["hz"] - 1) > 0.02 for p in found["moving"][:8])]
    taken = lambda hz: round(-float(db(np.abs(gain(flight, np.array([hz]))[0]) ** 2)))
    out |= {"source": f"{flight.source}, {flight.hz:.0f} Hz", "windows": int(steady.sum()), "next": [] if flight.source != RATE_ONLY else more,
            "motors": [_round(p["hz"]) for p in motors], "motor_db": round(max(p["db"] for p in motors), 1) if motors else None, "why": found["why"],
            "lines": sorted([_round(p["hz"]), round(p["db"], 1), taken(p["hz"])] for p in shown)}
    out |= {"mode": _round(mode["hz"]), "mode_db": round(mode["db"], 1)} if mode else {}
    band = flight.f > 20.0
    rms = lambda x: _round(math.degrees(math.sqrt(float(np.median(x[steady], 0)[:, band].mean(0).sum()) * flight.f[1] / math.log(2))))
    out |= {"before": None if flight.filtered else rms(flight.before), "after": rms(flight.after)}  # after the filters, a log does not show the noise that they took
    slow = 1.0
    out["delay_ms"] = _round(-float(np.angle(gain(flight, np.array([slow])))[0]) / (2 * math.pi * slow) * 1e3)
    busy = flight.middle[np.argmax(np.convolve(np.minimum(flight.sticks, 20.0), np.ones(21), "same"))]  # the part with the most stick movement
    if at := crossover(path, flight.params, (busy - 60, busy + 60), lambda f: gain(flight, f)):
        phase = lambda flight: _round(-math.degrees(float(np.unwrap(np.angle(gain(flight, np.linspace(0.0, at[0], 512))))[-1])))  # can be over 180
        out |= {"crossover": _round(at[0]), "axis": at[1], "phase": phase(flight)}
    out["unsure"] = found["doubt"] or _unsure(flight, found)
    if not out["unsure"] and not all(k["centres"] for k in flight.notches):
        out["unsure"] = "the log has no FCNS message with the frequency of the notch"
    if later := [name for name, x in params.items() if name.startswith(FILTERS) and x != flight.params.get(name)]:
        out["unsure"] = f"the log was flown with other values of {', '.join(later)} than those at its end: fly again with the new values"
    if not out["unsure"]:
        wrong, new = _corrected(flight, motors)
        old = {name: _round(params[name]) if name in params else None for name in new}  # the log has 32-bit values: 0.3 reads 0.30000001
        out |= {"wrong": wrong, "changes": [[name, old[name], _round(value)] for name, value in new.items() if old[name] != _round(value)]}
        if out["changes"]:
            poles = next((name for name in ("SERVO_FTW", "SERVO_BLH") if any(flight.params.get(name + key) for key in ("_MASK", "_AUTO", "_BDMASK"))), "")
            out["condition"] = f"check first: the change is right only if the motors turn at {60 * np.mean(out['motors']):.0f} RPM in this hover and " + (
                f"a motor has {flight.params.get(poles + '_POLES', 14):.0f} magnets ({poles}_POLES)" if poles else "the pole number of the ESC is the number of magnets of the motor")
            out["phase_new"] = phase(_with(flight, new)) if at else None
    return out


def mode_text(hz, file="the specification") -> str:
    """What the user must do with the peak at hz before the tuner uses it."""
    return (f"confirm first: a fan or a loose part can give the same peak. Fly without the part, or tap the frame with the propellers off and the gyro log on. "
            f"If this is not possible, measure the sound of the tap. If it is the frame, add this line to [mass] in {file}: bending_hz = {hz:.4g}")


def text(result) -> list[str]:
    """The verdict of analyse() in 8 lines or less."""
    show = lambda rows: ", ".join(f"{name} {'not set' if old is None else f'{old:g}'} -> {new:g}" for name, old, new in rows)
    if not result["source"] and result["unsure"]:
        return [f"gyro noise: cannot tell, {result['unsure']}"]
    if not result["source"]:
        return [f"gyro noise: the log has no gyro data for it. For the next flight, set {show(result['next']) or 'INS_RAW_LOG_OPT 9 and hover for 30 s'}"]
    out = [f"gyro noise: {result['source']}, {result['windows']} windows of hover"]
    hz = result["motors"]
    if result["unsure"]:
        out.append(f"motor lines: cannot tell, {result['unsure']}")
        if result["lines"]:
            out.append("lines that follow the motors: " + ", ".join(f"{x:.1f} Hz (the filters take {taken} dB)" for x, _, taken in result["lines"]))
    else:
        out.append(f"motor lines: {', '.join(f'{x:.1f}' for x in hz) if len(hz) < 5 else f'{hz[0]:.1f} to {hz[-1]:.1f}'} Hz, {result['motor_db']:.0f} dB over the noise")
    if result["mode"]:
        out.append(f"bending mode: possibly {result['mode']:.1f} Hz, {result['mode_db']:.0f} dB over the noise. {mode_text(result['mode'])}")
    else:
        out.append(f"bending mode: not found ({result['why']})")
    phase = f": {result['phase']:.0f} deg of phase at the {result['axis']} crossover of about {result['crossover']:.0f} Hz" if result["crossover"] else ""
    before = "" if result["before"] is None else f"{result['before']:.3g} -> "
    out.append(f"filters: gyro noise {before}{result['after']:.3g} deg/s, delay {result['delay_ms']:.1f} ms{phase}")
    if not result["unsure"]:
        out.append(f"filter verdict: {result['wrong'] or 'the notch and the gyro filter agree with the motor lines'}")
    if result["changes"]:
        out += [result["condition"], "change: " + show(result["changes"])]
        new = f"take {result['phase_new']:.0f} deg at the crossover, {result['phase']:.0f} deg before" if result["phase_new"] is not None else "have another phase"
        out.append(f"after the change, the filters {new}: tune again before the flight")
    if result["next"]:
        out.append(f"for a better answer in the next flight: {show(result['next'])}")
    return out
