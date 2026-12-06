"""The predict pipeline: spec -> Layer 1 -> surrogate -> refinement -> margin checks -> parameter set."""

from dataclasses import dataclass

import math

import numpy as np
import torch

from . import coupled, export, flight, lua, surrogate, tune
from .physics import Vehicle, analyze
from .spec import Spec

# Bandwidth factor when the vehicle is outside the training cohort. It moves the whole loop down in frequency:
# rate P and angle P times the factor, rate I times the factor squared, rate D unchanged.
# A plain cut of P, I and D lowers the phase margin; this scaling does not.
MAIDEN_FACTOR = 0.70
GENTLE = {"angle_p": 0.6, "accel": 0.5, "input_tc": 2.0}  # feel dial at the gentle end, as factors on the tuned values
SPEED_POINTS = 6  # airspeeds of the gain schedule of a vehicle with a wing, hover to cruise
STALL_JUMP = math.radians(3.0)  # a larger change of the angle of attack in one airspeed step of the trim scan is the stall


class TuneError(RuntimeError):
    pass


@dataclass
class Prediction:
    vehicle: Vehicle
    tuned: dict  # "min" / "max" -> [3, 6] tensor: rate P, I, D, FLTD, FLTE, angle P for roll, pitch, yaw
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


@dataclass
class SpeedPoint:
    airspeed: float  # m/s, true, at minimum mass. At another mass the point is at airspeed * sqrt(mass / minimum mass).
    sensor: float  # m/s, the part along the wing chord: what an airspeed sensor on the wing shows
    trims: tuple  # flight.Trim at minimum and maximum mass
    params: torch.Tensor  # [2, 3, 6] tuned parameters at minimum and maximum mass
    low: dict  # scheduled parameter values at minimum and maximum mass
    high: dict
    roll_rate: float  # rad/s, flight.roll_rate, the lower of the two masses


def _gentle(params):
    out = params.clone()
    out[:, 5] = (out[:, 5] * GENTLE["angle_p"]).clamp(min=tune.BOUNDS_RP[5][0])
    return out


def predict(spec: Spec, model: dict | None = None, iters: int = 300) -> Prediction:
    vehicle = analyze(spec)
    if spec.wing:
        return _predict_wing(vehicle, iters)
    model = model or surrogate.load()
    plant = surrogate.plants_of([vehicle])  # min roll, pitch, yaw; max roll, pitch, yaw
    pair = surrogate.pairs(1)
    start, outside = surrogate.predict(model, surrogate.invariants_of([vehicle]), plant)
    result = tune.tune(plant, init=start, iters=iters, pair=pair)
    params = result.params
    maiden = bool(outside.any())
    if maiden:
        lo, _ = tune.bounds(plant.yaw)
        scale = torch.tensor([MAIDEN_FACTOR, MAIDEN_FACTOR**2, 1.0, 1.0, 1.0, MAIDEN_FACTOR])
        params = torch.maximum(params * scale, lo)

    # Every parameter set that can fly must meet the margin limits.
    # The two mass cases also meet the cross-case limits: each gain set on the plant of the other mass case.
    mid_plant = tune.axis_plants(vehicle, vehicle.at_payload(0.5))
    mid = 0.5 * (params[:3] + params[3:])
    both = tune.check(plant, params, pair)
    gentle = tune.check(plant, _gentle(params), pair)
    middle = tune.check(mid_plant, mid)
    checks, failed = {}, []
    for name, c, rows in (("minimum mass", both, slice(0, 3)), ("maximum mass", both, slice(3, 6)), ("middle mass", middle, slice(0, 3)),
                          ("minimum mass, gentle", gentle, slice(0, 3)), ("maximum mass, gentle", gentle, slice(3, 6))):
        checks[name] = (c.pm[rows], c.gm[rows])
        failed += [f"{axis} at {name}" for axis, ok in zip(("roll", "pitch", "yaw"), c.ok[rows]) if not ok]
    for label, c in (("", both), (", gentle", gentle)):
        checks["maximum-mass gains at minimum mass" + label] = (c.pm_cross[3:], c.gm_cross[3:])
        checks["minimum-mass gains at maximum mass" + label] = (c.pm_cross[:3], c.gm_cross[:3])
    if failed:
        table = "; ".join(f"{name}: phase {[round(x, 1) for x in pm.tolist()]} deg, gain {[round(x, 1) for x in gm.tolist()]} dB"
                          for name, (pm, gm) in checks.items())
        raise TuneError(f"{spec.name}: the margin limits are not met for {', '.join(failed)}. "
                        f"A smaller payload range (mass.max_kg) makes the two mass cases closer. Margins: {table}")

    low = export.scheduled(vehicle, vehicle.min, params[:3])
    high = export.scheduled(vehicle, vehicle.max, params[3:])
    values = export.fixed(vehicle) | low
    script = lua.render(vehicle, low, high, GENTLE)
    tuned = {"min": params[:3], "max": params[3:]}
    return Prediction(vehicle, tuned, checks, maiden, values, low, high, script, export.report(vehicle, tuned, checks, maiden, start, result))


def _margin_table(checks: dict) -> str:
    return "; ".join(f"{name}: phase {[round(x, 1) for x in pm.tolist()]} deg, gain {[round(x, 1) for x in gm.tolist()]} dB" for name, (pm, gm) in checks.items())


def _predict_wing(vehicle: Vehicle, iters: int) -> Prediction:
    """A vehicle with a wing: tune at SPEED_POINTS airspeeds and both masses, with the three loops of each condition coupled.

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
    stall = None
    jumps = [np.abs(np.diff([t.pitch for t in scan])) for scan in scans.values()]
    if max(j.max() for j in jumps) > STALL_JUMP:
        stall = (min(int(j.argmax()) for j in jumps), max(int(j.argmax()) for j in jumps) + 1)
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
    result = tune.tune(coupling.plant, iters=iters, q=coupling.problem())
    q = coupled.Coupling(vehicle, points, pair=pair).problem()
    params = result.params  # [2 * n * 3, 6]: mass, airspeed, axis
    grid = params.view(2, n, 3, 6)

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
    c = tune.check(extra.plant, torch.cat([g for *_, g in between]), q=extra.problem())
    for i, (name, *_) in enumerate(between):
        r = slice(3 * i, 3 * i + 3)
        ok = c.ok[r]
        if name.startswith("through"):  # the vehicle is in the stall interval for a short time: the cross-case limits apply
            ok = (c.pm[r] >= tune.PM_CROSS_LIMIT) & (c.gm[r] >= tune.GM_CROSS_LIMIT) & extra._stable(torch.cat([g for *_, g in between]))[r]
        add(name, c.pm[r], c.gm[r], ok)
    # The hover gains at each airspeed: the script uses them when there is no airspeed estimate, and they fly if the script is off.
    # A hover gain set that is not good at a high airspeed is not a reason to refuse the vehicle: the report gives the airspeed limit.
    hover_good = n  # schedule points, from hover up, where the hover gains meet the limits at the two masses
    for m, mass in enumerate(cases):
        hover_gains = grid[m, 0].repeat(n, 1)
        sub = coupled.Coupling(vehicle, points[m * n:(m + 1) * n])
        c = tune.check(sub.plant, hover_gains, q=sub.problem())
        for k, t in enumerate(trims[mass][1:], start=1):
            r = slice(3 * k, 3 * k + 3)
            name = f"hover gains at {speed_name(t.airspeed)}, {mass}"
            checks[name] = (c.pm[r], c.gm[r])
            good = c.ok[r] | ((c.pm[r] >= tune.PM_CROSS_LIMIT) & (c.gm[r] >= tune.GM_CROSS_LIMIT) & sub._stable(hover_gains)[r])
            if not good.all():
                hover_good = min(hover_good, k)
    error = TuneError(f"{spec.name}: the margin limits are not met for {', '.join(failed)}. Margins: {_margin_table(checks)}") if failed else None

    def values_at(m, k):
        case = vehicle.min if m == 0 else vehicle.max
        out = export.scheduled(vehicle, case, grid[m, k])
        plant = coupling.plant[(m * n + k) * 3:(m * n + k) * 3 + 3]
        acc = np.degrees(plant.acc_max.numpy())  # acceleration limits from the authority and headroom at this airspeed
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
    # Q modes: the tilt limit is the cruise tilt, so the wing does not go to a negative angle of attack
    cruise_tilt = max(-t.pitch for t in speed[-1].trims)
    values = export.fixed(vehicle) | low | {"ATC_ANGLE_MAX": float(f"{math.degrees(cruise_tilt):.3g}")}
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
