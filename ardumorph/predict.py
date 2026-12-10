"""The predict pipeline: spec -> Layer 1 -> surrogate -> refinement -> margin checks -> parameter set."""

import copy
import math
from dataclasses import dataclass

import numpy as np

from . import coupled, export, flight, lua, surrogate, tune
from .physics import Vehicle, analyze
from .spec import Spec, TuneError

# Bandwidth factor for a first flight, and for a vehicle outside the training cohort. It moves the whole loop down in frequency:
# rate P and angle P times the factor, rate I times the factor squared, rate D unchanged.
# A plain cut of P, I and D lowers the phase margin; this scaling does not.
MAIDEN_FACTOR = 0.70
FIRST_FLIGHT_FACTORS = (MAIDEN_FACTOR, 0.85, 1.0)  # a first flight uses the first factor that meets the margin limits
GENTLE = {"angle_p": 0.6, "accel": 0.5, "input_tc": 2.0}  # feel dial at the gentle end, as factors on the tuned values
SPEED_POINTS = 6  # gain schedule of a vehicle with a wing, hover to cruise: 4 airspeeds without a stall, up to 6 with one (one more on each side of the stall)
STALL_JUMP = math.radians(3.0)  # a larger change of the angle of attack in one airspeed step of the trim scan is the stall


@dataclass
class Prediction:
    vehicle: Vehicle
    tuned: dict  # "min" / "max" -> [3, 6] array: rate P, I, D, FLTD, FLTE, angle P for roll, pitch, yaw
    checks: dict  # case name -> (phase margin deg [3], gain margin dB [3])
    maiden: bool
    values: dict  # parameter file content (minimum-mass set), ArduCopter names
    low: dict  # scheduled parameters at minimum and at maximum mass, in hover
    high: dict
    script: str
    report: str
    speed: list | None = None  # vehicle with a wing: one SpeedPoint for each airspeed of the schedule
    above_stall: int | None = None  # index in `speed` of the point just above the wing stall; None if the schedule has no stall
    hover_limit: float | None = None  # m/s on the airspeed sensor: the hover gains meet the limits up to this airspeed. None: at all airspeeds.
    factor: float = 1.0  # bandwidth factor: 1 for a full tune
    takeoff: float = 1.0  # factor on the roll and pitch bandwidth in the first seconds of a flight (DATA.takeoff of the script)


@dataclass
class SpeedPoint:
    airspeed: float  # m/s, true, at minimum mass. At another mass the point is at airspeed * sqrt(mass / minimum mass).
    sensor: float  # m/s, the part along the wing chord: what an airspeed sensor on the wing shows
    trims: tuple  # flight.Trim at minimum and maximum mass
    params: np.ndarray  # [2, 3, 6] tuned parameters at minimum and maximum mass
    low: dict  # scheduled parameter values at minimum and maximum mass
    high: dict
    roll_rate: float  # rad/s, flight.roll_rate, the lower of the two masses


def _gentle(params):
    out = params.copy()
    out[:, 5] = np.maximum(out[:, 5] * GENTLE["angle_p"], tune.BOUNDS_RP[5][0])
    return out


def predict(spec: Spec, model: dict | None = None, iters: int = 300, first_flight: bool = False, progress=None) -> Prediction:
    """first_flight: a lower loop bandwidth. It keeps more margin when the specification has errors. progress: refer to tune.tune."""
    vehicle = analyze(spec)
    if spec.wing:
        if first_flight:
            raise ValueError("the first-flight tune is not available for a vehicle with a wing")
        return _predict_wing(vehicle, iters, progress)
    model = model or surrogate.load()
    plant = surrogate.plants_of([vehicle])  # min roll, pitch, yaw; max roll, pitch, yaw
    pair = surrogate.pairs(1)
    start, outside = surrogate.predict(model, surrogate.invariants_of([vehicle]), plant)
    result = tune.tune(plant, init=start, iters=iters, pair=pair, progress=progress)
    if not result.ok.all():
        fallback = tune.tune(plant, iters=iters, pair=pair)
        if fallback.ok.sum() > result.ok.sum() or (fallback.ok.all() and fallback.cost.sum() < result.cost.sum()):
            result, start = fallback, tune.initial_guess(plant)  # the start of the tune in the report
    maiden = bool(outside.any())
    lo, _ = tune.bounds(plant.yaw)
    for factor in FIRST_FLIGHT_FACTORS if (maiden or first_flight) else (1.0,):
        scale = np.array([factor, factor**2, 1.0, 1.0, 1.0, factor])
        params = np.maximum(result.params * scale, lo)
        checks, failed = _checks(vehicle, plant, params, pair)
        if not failed:
            break
    if failed:
        raise TuneError(f"{spec.name}: the margin limits are not met for {', '.join(failed)}. "
                        f"A smaller payload range (mass.max_kg) makes the two mass cases closer. Margins: {_margin_table(checks)}")

    takeoff = 1.0 if first_flight else _takeoff(vehicle, plant, params, pair, factor)
    low = export.scheduled(vehicle, vehicle.min, params[:3])
    high = export.scheduled(vehicle, vehicle.max, params[3:])
    values = export.fixed(vehicle) | low
    script = lua.render(vehicle, low, high, GENTLE, takeoff=takeoff)
    tuned = {"min": params[:3], "max": params[3:]}
    report = export.report(vehicle, tuned, checks, maiden, start, result, factor=factor, takeoff=takeoff)
    return Prediction(vehicle, tuned, checks, maiden, values, low, high, script, report, factor=factor, takeoff=takeoff)


def _takeoff(vehicle: Vehicle, plant, params, pair, factor: float) -> float:
    """Factor on the roll and pitch bandwidth in the first seconds of a flight (ardumorph.lua, TAKEOFF_TIME).

    At lift-off the rate integrators are zero: with the bandwidth factor, an off-centre payload tilted one SITL vehicle 34 deg.
    The full bandwidth (1 / factor) applies to a calibrated specification (thrust, motor time constant and inertia measured,
    as `ardumorph calibrate` writes them) if that parameter set meets every margin limit, else 1.
    """
    spec = vehicle.spec
    if factor >= 1 or spec.thrust_max is None or spec.tau_motor is None or spec.inertia is None:
        return 1.0
    s = 1.0 / factor
    full = params.copy()
    full[[0, 1, 3, 4]] *= np.array([s, s * s, 1.0, 1.0, 1.0, s])  # roll and pitch at both masses: rate P, rate I, angle P
    return 1.0 if _checks(vehicle, plant, full, pair)[1] else s


def _checks(vehicle: Vehicle, plant, params, pair):
    """Margins of every parameter set that can fly, and the names of the sets outside the limits."""
    # Every parameter set that can fly must meet the margin limits.
    # The two mass cases also meet the cross-case limits: each gain set on the plant of the other mass case.
    axes = ("roll", "pitch", "yaw")
    mid_plant = tune.axis_plants(vehicle, vehicle.at_payload(0.5))
    mid = 0.5 * (params[:3] + params[3:])
    both = tune.check(plant, params, pair)
    gentle = tune.check(plant, _gentle(params), pair)
    middle = tune.check(mid_plant, mid)
    checks, failed = {}, []
    for name, c, rows, cross_name in (
        ("minimum mass", both, slice(0, 3), "minimum-mass gains at maximum mass"),
        ("maximum mass", both, slice(3, 6), "maximum-mass gains at minimum mass"),
        ("middle mass", middle, slice(0, 3), None),
        ("minimum mass, gentle", gentle, slice(0, 3), "minimum-mass gains at maximum mass, gentle"),
        ("maximum mass, gentle", gentle, slice(3, 6), "maximum-mass gains at minimum mass, gentle"),
    ):
        checks[name] = (c.pm[rows], c.gm[rows])
        for axis, ok, pm, gm, pm_c, gm_c in zip(axes, c.ok[rows], c.pm[rows], c.gm[rows], c.pm_cross[rows], c.gm_cross[rows]):
            if not ok:
                own_bad = pm < tune.PM_LIMIT or gm < tune.GM_LIMIT
                cross_bad = cross_name is not None and (pm_c < tune.PM_CROSS_LIMIT or gm_c < tune.GM_CROSS_LIMIT)
                if own_bad or not cross_bad:
                    failed.append(f"{axis} at {name}")
                if cross_bad:
                    failed.append(f"{axis} at {cross_name}")
    for label, c in (("", both), (", gentle", gentle)):
        checks["maximum-mass gains at minimum mass" + label] = (c.pm_cross[3:], c.gm_cross[3:])
        checks["minimum-mass gains at maximum mass" + label] = (c.pm_cross[:3], c.gm_cross[:3])
    return checks, failed


def _margin_table(checks: dict) -> str:
    return "; ".join(f"{name}: phase {[round(x, 1) for x in pm.tolist()]} deg, gain {[round(x, 1) for x in gm.tolist()]} dB" for name, (pm, gm) in checks.items())


def _stall(pitches) -> tuple | None:
    """Scan indices on the two sides of the stall: the largest pitch jump of each scan that has one. None: no stall."""
    hits = [int(j.argmax()) for j in (np.abs(np.diff(p)) for p in pitches) if j.max() > STALL_JUMP]
    return (min(hits), max(hits) + 1) if hits else None


def _predict_wing(vehicle: Vehicle, iters: int, progress=None) -> Prediction:
    """A vehicle with a wing: tune at the schedule airspeeds (refer to SPEED_POINTS) and both masses, with the three loops of each condition coupled.

    The schedule points of a heavier vehicle are at airspeeds higher by sqrt(mass ratio): the wing then has the same
    angle of attack at a point for all masses, and the stall is at the same place in the schedule.

    # ponytail: no surrogate start and no maiden factor here. Train a surrogate on winged vehicles when predict time matters.
    # ponytail: the checks do not include the point at middle mass and middle airspeed together.
    """
    spec = vehicle.spec
    n = SPEED_POINTS
    span = spec.mass_max - spec.mass_min
    cases = {"minimum mass": (vehicle.min, 0.0), "maximum mass": (vehicle.max, span)}
    faster = lambda payload: math.sqrt((spec.mass_min + payload) / spec.mass_min)
    scans = flight.mass_scans(vehicle)
    steps = len(scans["minimum mass"]) - 1
    # Schedule points: equal airspeed steps, and one point on each side of the stall.
    # At the stall the trim jumps (tilt, throttle, damping), so gains from one side do not fit the other side.
    index = set(np.round(np.linspace(0, steps, n - 2)).astype(int).tolist())
    stall = _stall([[t.pitch for t in scan] for scan in scans.values()])
    if stall:
        index |= set(stall)
    index = sorted(index)
    n = len(index)
    trims = {name: [scan[i] for i in index] for name, scan in scans.items()}
    points = [(cases[name][0], t) for name in cases for t in trims[name]]
    pair = list(range(n, 2 * n)) + list(range(n))
    # ponytail: the tuner has the model with a fixed throttle, and all checks below have the altitude hold of the firmware.
    # With the altitude hold in the tuner, it stopped at a poor pitch loop at cruise (pilot vehicle wing70_quad6.2:
    # 26 deg of phase margin; the gains from the fixed-throttle model have 49 deg in the same check).
    coupling = coupled.Coupling(vehicle, points, pair=pair, hold=False)
    result = tune.tune(coupling.plant, iters=iters, q=coupling.problem(), progress=progress)
    hold = coupled.Coupling(vehicle, points, pair=pair, like=coupling)
    q = hold.problem()
    params = result.params  # [2 * n * 3, 6]: mass, airspeed, axis
    grid = params.reshape(2, n, 3, 6)

    checks, failed = {}, []
    axes = ("roll", "pitch", "yaw")
    speed_name = lambda v: "hover" if v == 0 else f"{v:.1f} m/s"

    def add(name, pm, gm, ok):
        checks[name] = (pm, gm)
        failed.extend(f"{axis} at {name}" for axis, good in zip(axes, ok) if not good)

    def rows(c: tune.Tuned, label=""):
        for m, mass in enumerate(cases):
            for k, t in enumerate(trims[mass]):
                r = slice((m * n + k) * 3, (m * n + k) * 3 + 3)
                add(f"{speed_name(t.airspeed)}, {mass}{label}", c.pm[r], c.gm[r], c.ok[r])
                other = [x for x in cases if x != mass][0]
                checks[f"{speed_name(t.airspeed)}, {mass} gains at {other}{label}"] = (c.pm_cross[r], c.gm_cross[r])

    # every parameter set that can fly: the tuned sets, the gentle end of the feel dial,
    # and the sets that the script makes between two airspeeds and between the two masses
    rows(tune.check(coupling.plant, params, q=q))
    rows(tune.check(coupling.plant, _gentle(params), q=q), ", gentle")
    between = []
    for m, (mass, (case, payload)) in enumerate(cases.items()):
        for k in range(n - 1):
            a, b = trims[mass][k], trims[mass][k + 1]
            through = "through the stall, " if stall == (index[k], index[k + 1]) else ""
            between.append((f"{through}between {speed_name(a.airspeed)} and {speed_name(b.airspeed)}, {mass}", case,
                            flight.trim(vehicle, 0.5 * (a.airspeed + b.airspeed), payload, a), 0.5 * (grid[m, k] + grid[m, k + 1])))
    middle_case = vehicle.at_payload(0.5)
    for k in range(n):
        v = trims["minimum mass"][k].airspeed * faster(0.5 * span)
        between.append((f"{speed_name(v)}, middle mass", middle_case, flight.trim(vehicle, v, 0.5 * span, trims["minimum mass"][k]), 0.5 * (grid[0, k] + grid[1, k])))
    extra = coupled.Coupling(vehicle, [(case, t) for _, case, t, _ in between])
    gains = np.concatenate([g for *_, g in between])
    c = tune.check(extra.plant, gains, q=extra.problem())
    stable = None
    for i, (name, *_) in enumerate(between):
        r = slice(3 * i, 3 * i + 3)
        ok = c.ok[r]
        if name.startswith("through"):  # the vehicle is in the stall interval for a short time: the cross-case limits apply
            stable = extra._stable(gains) if stable is None else stable
            ok = (c.pm[r] >= tune.PM_CROSS_LIMIT) & (c.gm[r] >= tune.GM_CROSS_LIMIT) & stable[r]
        add(name, c.pm[r], c.gm[r], ok)
    # The hover gains at each airspeed: the script uses them when there is no airspeed estimate, and they fly if the script is off.
    # A hover gain set that is not good at a high airspeed is not a reason to refuse the vehicle: the report gives the airspeed limit.
    hover_good = n  # schedule points, from hover up, where the hover gains meet the limits at the two masses
    alone = copy.copy(hold)  # the same conditions without the cross case
    alone.pair = None
    hover_gains = np.concatenate([np.tile(grid[m, 0], (n, 1)) for m in range(len(cases))])
    c, stable = tune.check(alone.plant, hover_gains, q=alone.problem()), alone._stable(hover_gains)
    for m, mass in enumerate(cases):
        for k, t in enumerate(trims[mass][1:], start=1):
            r = slice((m * n + k) * 3, (m * n + k) * 3 + 3)
            name = f"hover gains at {speed_name(t.airspeed)}, {mass}"
            checks[name] = (c.pm[r], c.gm[r])
            good = c.ok[r] | ((c.pm[r] >= tune.PM_CROSS_LIMIT) & (c.gm[r] >= tune.GM_CROSS_LIMIT) & stable[r])
            if not good.all():
                hover_good = min(hover_good, k)
    error = TuneError(f"{spec.name}: the margin limits are not met for {', '.join(failed)}. Margins: {_margin_table(checks)}") if failed else None

    def values_at(m, k):
        case = vehicle.min if m == 0 else vehicle.max
        out = export.scheduled(vehicle, case, grid[m, k])
        plant = coupling.plant[(m * n + k) * 3:(m * n + k) * 3 + 3]
        acc = np.degrees(plant.acc_max)  # acceleration limits from the authority and headroom at this airspeed
        return out | {f"ATC_ACC_{name}_MAX": float(f"{x:.4g}") for name, x in zip(export.ACC, acc)}

    incidence = spec.wing.incidence
    speed = []
    for k in range(n):
        t = trims["minimum mass"][k]
        heavy = trims["maximum mass"][k]
        speed.append(SpeedPoint(t.airspeed, t.airspeed * math.cos(t.pitch + incidence), (t, heavy), grid[:, k], values_at(0, k), values_at(1, k),
                                min(flight.roll_rate(vehicle, t), flight.roll_rate(vehicle, heavy))))
    sensors = [p.sensor for p in speed]
    if any(b <= a for a, b in zip(sensors, sensors[1:])):
        raise TuneError(f"{spec.name}: the airspeed along the wing chord does not increase from hover to cruise: {[round(x, 1) for x in sensors]} m/s")
    low, high = speed[0].low, speed[0].high
    # Q modes: the tilt limit is the cruise tilt, inside the firmware range, so the wing does not go to a negative angle of attack
    cruise_tilt = min(max(math.degrees(max(-t.pitch for t in speed[-1].trims)), 10.0), 80.0)
    values = export.fixed(vehicle) | low | {"ATC_ANGLE_MAX": float(f"{cruise_tilt:.3g}")}
    hover_limit = None if hover_good == n else speed[hover_good - 1].sensor
    script = lua.render(vehicle, low, high, GENTLE, speed=[(p.sensor, p.low, p.high) for p in speed[1:]], hover_limit=hover_limit)  # lua.py gives the mass ratio
    tuned = {"min": grid[0, 0], "max": grid[1, 0]}
    start = tune.initial_guess(coupling.plant)
    prediction = Prediction(vehicle, tuned, checks, False, values, low, high, script,
                            export.report(vehicle, tuned, checks, False, start, result, speed, hover_limit), speed, index.index(stall[1]) if stall else None, hover_limit)
    if error:
        error.prediction = prediction  # for a test of the refusal in SITL. Not for flight.
        raise error
    return prediction
