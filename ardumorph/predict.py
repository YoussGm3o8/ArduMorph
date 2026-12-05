"""The predict pipeline: spec -> Layer 1 -> surrogate -> refinement -> margin checks -> parameter set."""

from dataclasses import dataclass

import torch

from . import export, lua, surrogate, tune
from .physics import Vehicle, analyze
from .spec import Spec

# Bandwidth factor when the vehicle is outside the training cohort. It moves the whole loop down in frequency:
# rate P and angle P times the factor, rate I times the factor squared, rate D unchanged.
# A plain cut of P, I and D lowers the phase margin; this scaling does not.
MAIDEN_FACTOR = 0.70
GENTLE = {"angle_p": 0.6, "accel": 0.5, "input_tc": 2.0}  # feel dial at the gentle end, as factors on the tuned values


class TuneError(RuntimeError):
    pass


@dataclass
class Prediction:
    vehicle: Vehicle
    tuned: dict  # "min" / "max" -> [3, 6] tensor: rate P, I, D, FLTD, FLTE, angle P for roll, pitch, yaw
    checks: dict  # case name -> (phase margin deg [3], gain margin dB [3])
    maiden: bool
    values: dict  # parameter file content (minimum-mass set)
    script: str
    report: str


def _gentle(params):
    out = params.clone()
    out[:, 5] = (out[:, 5] * GENTLE["angle_p"]).clamp(min=tune.BOUNDS_RP[5][0])
    return out


def predict(spec: Spec, model: dict | None = None, iters: int = 300) -> Prediction:
    vehicle = analyze(spec)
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
    return Prediction(vehicle, tuned, checks, maiden, values, script, export.report(vehicle, tuned, checks, maiden, start, result))
