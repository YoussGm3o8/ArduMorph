"""The predict pipeline: spec -> Layer 1 -> surrogate -> refinement -> margin checks -> parameter set."""

import copy
import math
from dataclasses import dataclass, replace

import numpy as np

from . import coupled, export, flight, lua, outer, params as param_table, slew, surrogate, tune
from .physics import Vehicle, analyze
from .spec import Spec, TuneError

# Bandwidth factor for a first flight, and for a vehicle outside the training cohort. It moves the whole loop down in frequency:
# rate P and angle P times the factor, rate I times the factor squared, rate D unchanged.
# A plain cut of P, I and D lowers the phase margin; this scaling does not.
MAIDEN_FACTOR = 0.70
FIRST_FLIGHT_FACTORS = (MAIDEN_FACTOR, 0.85, 1.0)  # a first flight uses the first factor that meets the margin limits
SLOW = ("The control is too slow for this airframe. Check motor.tau_s, the weight and the inertia. If they are correct, "
        "use a lighter propeller, a stronger motor")  # the next step for a refused tune
CAMBER = ("The airfoil of a wing is a possible cause. This vehicle has no elevator: the motors hold the nose-down moment of a cambered airfoil, "
          "and the pitch then becomes unstable in cruise. Use an airfoil with less camber or with reflex, for example NACA 0012, NACA 1412 or NACA 23112. ")
FULL_FACTORS = (1.0, 0.95, 0.9, 0.85, MAIDEN_FACTOR)  # a full tune that misses a margin limit gets the highest of these factors that meets it
GENTLE = {"angle_p": 0.6, "accel": 0.5, "input_tc": 2.0}  # feel dial at the gentle end, as factors on the tuned values
SPEED_POINTS = 6  # gain schedule of a vehicle with a wing, hover to cruise: 4 airspeeds without a stall, up to 6 with one (one more on each side of the stall)
# WING_LADDER: the floors on the roll and pitch rate P at airspeed, as factors on the start rate P of tune.initial_guess, that
# the large-disturbance check (upset.check) tries in order. None: no floor. The first tune that meets the margin limits and the
# check is the result. A higher rate P lowers the integrator corner (rate I / rate P) below the crossover, and the tuner then
# lowers the angle P: that ends the slow pitch cycle of a weak updraft (docs/method.md, "Large disturbances").
WING_LADDER = (None, 1.6, 2.2)
UPSET_CHECK = True  # fly each tailsitter tune through upset.check (False: no floor and no check)
THR_MIX_MAX = 0.9  # Q_A_THR_MIX_MAX of a motor-only tailsitter: attitude before altitude when an updraft takes the throttle to zero
STALL_JUMP = math.radians(3.0)  # a larger change of the angle of attack in one airspeed step of the trim scan is the stall
# Check names. The name decides the limits of a check, so every name is built from these parts and read back with kind().
CROSS = " gains at "  # "<gains of one mass> gains at <the other mass>": cross limits (tune.PM_CROSS_LIMIT, tune.GM_CROSS_LIMIT)
STALL = "through the stall, "  # prefix of the transition check across the wing stall: cross limits
HOVER_GAINS = "hover gains at "  # prefix of hover gains flown at airspeed: for the hover airspeed limit only, can fail by design


def kind(name: str) -> str:
    """The group of a check name: own (own limits), cross (payload cross check), stall (across the wing stall) or hover."""
    if name.startswith(HOVER_GAINS):  # first: a hover name also holds CROSS
        return "hover"
    if name.startswith(STALL):
        return "stall"
    if CROSS in name:
        return "cross"
    return "own"


@dataclass
class Prediction:
    vehicle: Vehicle
    tuned: dict  # "min" / "max" -> [3, 6] array: rate P, I, D, FLTD, FLTE, angle P for roll, pitch, yaw; "fixed_wing" -> (roll and pitch rows, yaw damper, rate FF) of a vehicle with surfaces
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
    upset: object = None  # tailsitter: upset.Check of the tune (large disturbances in time); None if not run
    rate_p_floor: float | None = None  # tailsitter: the WING_LADDER entry of the tune


@dataclass
class SpeedPoint:
    airspeed: float  # m/s, true, at minimum mass. At another mass the point is at airspeed * sqrt(mass / minimum mass).
    sensor: float  # m/s, the part along the wing chord: what an airspeed sensor on the wing shows
    trims: tuple  # flight.Trim at minimum and maximum mass
    params: np.ndarray  # [2, 3, 6] tuned parameters at minimum and maximum mass
    low: dict  # scheduled parameter values at minimum and maximum mass
    high: dict
    roll_rate: float  # rad/s, flight.roll_rate, the lower of the two masses


ROLL_MAX = 45  # deg, roll limit of a tailsitter in the Q modes. Without it, a full roll stick asks for the forward tilt of the cruise (up to 80 deg), also in the hover


def _has_tau(spec: Spec) -> bool:
    """A measured motor time constant: motor.tau_s, or a tau_s on every motor (calibrate then writes the per-motor values only)."""
    return spec.tau_motor is not None or all(r.tau_motor is not None for r in spec.rotors)


def _gentle(params):
    out = params.copy()
    out[:, 5] = np.maximum(out[:, 5] * GENTLE["angle_p"], tune.BOUNDS_RP[5][0])
    return out


def predict(spec: Spec, model: dict | None = None, iters: int = 300, first_flight: bool = False, progress=None, profile: str = "standard") -> Prediction:
    """first_flight: a lower loop bandwidth. It keeps more margin when the specification has errors. progress: refer to tune.tune.
    profile: "standard" (45 deg, 6 dB) or "sport" (35 deg, 4.5 dB and less motor-noise weight: faster disturbance rejection,
    hotter motors). Sport needs a calibrated multirotor specification: less margin is safe only with smaller model errors."""
    if iters < 1:
        raise ValueError(f"iters must be 1 or more, got {iters}")
    if profile not in tune.PROFILES:
        raise ValueError(f"unknown profile {profile!r}: use {' or '.join(tune.PROFILES)}")
    if profile != "standard":
        if spec.wings or spec.heli is not None:
            raise ValueError(f"the {profile} profile is for multirotors only")
        if spec.frame_class in (8, 9, 10):  # calibrate.py does not measure motor.tau_s on these frames
            raise ValueError(f"the {profile} profile is for matrix multirotors and Tricopters: the calibration measures their motor lag")
        if spec.thrust_max is None or not _has_tau(spec) or spec.inertia is None or first_flight:
            raise ValueError(f"the {profile} profile needs a calibrated specification: fly the first-flight tune, "
                             "run `ardumorph calibrate`, then predict with the calibrated file")
    with tune.profile(profile):
        result = _predict(spec, model, iters, first_flight, progress)
    if profile != "standard":
        result.report = result.report.replace("\n", f"\n\n**Profile: {profile}.** Margin floor {tune.PROFILES[profile][0]:.0f} deg and "
                                              f"{tune.PROFILES[profile][1]:g} dB: faster disturbance rejection, more motor noise and heat.\n", 1)
    return result


def _predict(spec: Spec, model, iters, first_flight, progress) -> Prediction:
    vehicle = analyze(spec)
    if spec.heli is not None:
        return _predict_heli(spec, vehicle, iters, first_flight, progress)
    if spec.wings:
        if not spec.rotors or spec.surfaces or spec.vtol is not None:
            from . import fixedwing
            return fixedwing.predict(vehicle, model, iters, first_flight, progress)
        return _predict_wing(vehicle, model, iters, first_flight, progress)
    plant = surrogate.plants_of([vehicle])  # min roll, pitch, yaw; max roll, pitch, yaw
    pair = surrogate.pairs(1)
    q = tune.problem(plant, pair, dt=vehicle.dt)
    mid_plant = tune.axis_plants(vehicle, vehicle.at_payload(0.5))
    mid_q = tune.problem(mid_plant, dt=vehicle.dt)
    use_surrogate = spec.frame_class not in (7, 8, 9, 10)  # a helicopter returned above (_predict_heli)
    if use_surrogate:
        model = model or surrogate.load()
        start, outside = surrogate.predict(model, surrogate.invariants_of([vehicle]), plant)
        result = tune.tune(plant, init=start, iters=iters, pair=pair, q=q, progress=progress)
        if not result.ok.all():
            fallback = tune.tune(plant, iters=iters, pair=pair, q=q)
            if fallback.ok.sum() > result.ok.sum() or (fallback.ok.all() and fallback.cost.sum() < result.cost.sum()):
                result, start = fallback, tune.initial_guess(plant, vehicle.dt)
        maiden = bool(outside.any())
    else:
        start = tune.initial_guess(plant, vehicle.dt)
        result = tune.tune(plant, init=start, iters=iters, pair=pair, q=q, progress=progress)
        maiden = False
    lo, _ = tune.bounds(plant.yaw, tune._yaw_d(plant))
    # a sport tune needs a calibrated specification: the surrogate range does not make it a maiden tune
    sport = tune.PM_LIMIT < tune.PROFILES["standard"][0]
    for factor in FIRST_FLIGHT_FACTORS if ((maiden and not sport) or first_flight) else FULL_FACTORS:
        scale = np.array([factor, factor**2, 1.0, 1.0, 1.0, factor])
        params = np.maximum(result.params * scale, lo)
        checks, failed = _checks(vehicle, plant, params, pair, q=q, mid_plant=mid_plant, mid_q=mid_q)
        if not failed:
            break
    if failed:
        raise TuneError(f"{spec.name}: the margin limits are not met for {', '.join(failed)}. {SLOW}, or a smaller payload. Margins: {_margin_table(checks)}")

    # The script floors the angle P at its lower bound (DATA.floor) after the takeoff factor. It gets the reduced angle P below
    # that bound, so the factor gives back the tuned value; the parameter file keeps the value at the bound.
    script_params = params.copy()
    script_params[[0, 1, 3, 4], 5] = (result.params * scale)[[0, 1, 3, 4], 5]
    takeoff = 1.0 if (first_flight or not use_surrogate) else _takeoff(vehicle, plant, params, pair, factor, q=q, mid_plant=mid_plant, mid_q=mid_q,
                                                                         script_params=script_params, lo=lo)
    case_min, case_max = vehicle.min, vehicle.max
    low = export.scheduled(vehicle, case_min, params[:3])
    high = export.scheduled(vehicle, case_max, params[3:])
    values = export.fixed(vehicle) | low | slew.smax(vehicle, params[:3], params[3:])
    script_low, script_high = (low, high) if takeoff == 1 else (export.scheduled(vehicle, case_min, script_params[:3]), export.scheduled(vehicle, case_max, script_params[3:]))
    script = lua.render(vehicle, script_low, script_high, GENTLE, takeoff=takeoff)
    tuned = {"min": params[:3], "max": params[3:]}
    report = export.report(vehicle, tuned, checks, maiden, start, result, factor=factor, takeoff=takeoff, first_flight=first_flight, position=outer.lowest(vehicle, low, high))
    return Prediction(vehicle, tuned, checks, maiden, values, low, high, script, report, factor=factor, takeoff=takeoff)


def _takeoff(vehicle: Vehicle, plant, params, pair, factor: float, q=None, mid_plant=None, mid_q=None, script_params=None, lo=None) -> float:
    """Factor on the roll and pitch bandwidth in the first seconds of a flight (ardumorph.lua, TAKEOFF_TIME).

    At lift-off the rate integrators are zero: with the bandwidth factor, an off-centre payload tilted one SITL vehicle 34 deg.
    The full bandwidth (1 / factor) applies to a calibrated specification (thrust, motor time constant and inertia measured,
    as `ardumorph calibrate` writes them) if that parameter set meets every margin limit, else 1.
    """
    spec = vehicle.spec
    if factor >= 1 or spec.thrust_max is None or not _has_tau(spec) or spec.inertia is None:
        return 1.0
    s = 1.0 / factor
    # the gains that ardumorph.lua flies: the script gains times the factor on roll and pitch at both masses (rate P, rate I,
    # angle P), then the angle P floored at its lower bound. A reduced rate gain at its lower bound stays above the tuned value.
    full = (params if script_params is None else script_params).copy()
    full[[0, 1, 3, 4]] *= np.array([s, s * s, 1.0, 1.0, 1.0, s])
    if lo is not None:
        full[[0, 1, 3, 4], 5] = np.maximum(full[[0, 1, 3, 4], 5], lo[[0, 1, 0, 1], 5])
    try:
        param_table.check(export.scheduled(vehicle, vehicle.min, full[:3]))
        param_table.check(export.scheduled(vehicle, vehicle.max, full[3:]))
    except (KeyError, ValueError):
        return 1.0
    return 1.0 if _checks(vehicle, plant, full, pair, q=q, mid_plant=mid_plant, mid_q=mid_q)[1] else s


def _checks(vehicle: Vehicle, plant, params, pair, q=None, mid_plant=None, mid_q=None):
    """Margins of every parameter set that can fly, and the names of the sets outside the limits."""
    # Every parameter set that can fly must meet the margin limits.
    # The two mass cases also meet the cross-case limits: each gain set on the plant of the other mass case.
    axes = ("roll", "pitch", "yaw")
    mid_plant = tune.axis_plants(vehicle, vehicle.at_payload(0.5)) if mid_plant is None else mid_plant
    mid = 0.5 * (params[:3] + params[3:])
    both = tune.check(plant, params, pair, q=q)
    gentle = tune.check(plant, _gentle(params), pair, q=q)
    middle = tune.check(mid_plant, mid, q=mid_q)
    checks, failed = {}, []
    for name, c, rows, cross_name in (
        ("minimum mass", both, slice(0, 3), f"minimum-mass{CROSS}maximum mass"),
        ("maximum mass", both, slice(3, 6), f"maximum-mass{CROSS}minimum mass"),
        ("middle mass", middle, slice(0, 3), None),
        ("minimum mass, gentle", gentle, slice(0, 3), f"minimum-mass{CROSS}maximum mass, gentle"),
        ("maximum mass, gentle", gentle, slice(3, 6), f"maximum-mass{CROSS}minimum mass, gentle"),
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
        checks[f"maximum-mass{CROSS}minimum mass" + label] = (c.pm_cross[3:], c.gm_cross[3:])
        checks[f"minimum-mass{CROSS}maximum mass" + label] = (c.pm_cross[:3], c.gm_cross[:3])
    return checks, failed


def _margin_table(checks: dict) -> str:
    return "; ".join(f"{name}: phase {[round(x, 1) for x in pm.tolist()]} deg, gain {[round(x, 1) for x in gm.tolist()]} dB" for name, (pm, gm) in checks.items())


def _stall(pitches) -> tuple | None:
    """Scan indices on the two sides of the stall: the largest pitch jump of each scan that has one. None: no stall."""
    hits = [int(j.argmax()) for j in (np.abs(np.diff(p)) for p in pitches) if j.max() > STALL_JUMP]
    return (min(hits), max(hits) + 1) if hits else None


def _wing_schedule(vehicle: Vehicle, cases: dict) -> tuple[list, dict, tuple | None, list]:
    """Select schedule indices across airspeed scans including stall brackets."""
    scans = flight.mass_scans(vehicle)
    steps = len(scans["minimum mass"]) - 1
    index = set(np.round(np.linspace(0, steps, SPEED_POINTS - 2)).astype(int).tolist())
    stall = _stall([[t.pitch for t in scan] for scan in scans.values()])
    if stall:
        index |= set(stall)
    index = sorted(index)
    trims = {name: [scan[i] for i in index] for name, scan in scans.items()}
    points = [(cases[name][0], t) for name in cases for t in trims[name]]
    return index, trims, stall, points


def _wing_checks(vehicle: Vehicle, trims: dict, index: list, stall, cases: dict, result, coupling, q, between_meta, extra, extra_q, factors: tuple):
    """Apply first-flight scale fallback and check all wing schedule and transition margins."""
    axes, n = ("roll", "pitch", "yaw"), len(index)
    speed_name = lambda v: "hover" if v == 0 else f"{v:.1f} m/s"
    lo, _ = tune.bounds(coupling.plant.yaw)
    for factor in factors:
        # The first flights are hovers (then calibrate). At airspeed the full gains stay: a lower rate P there brings back the
        # updraft limit cycle of the large-disturbance check (SITL wing45, 4 m/s updraft in QHOVER: 3.0 deg RMS error at 0.43 Hz
        # with all points at 0.7, 1.5 deg with the hover point only).
        hover = (np.arange(len(result.params)) // 3) % n == 0
        scale = np.where(hover[:, None], np.array([factor, factor**2, 1.0, 1.0, 1.0, factor]), 1.0)
        params = np.maximum(result.params * scale, lo)
        grid = params.reshape(2, n, 3, 6)
        checks, failed = {}, []

        def add(name, pm, gm, ok):
            checks[name] = (pm, gm)
            failed.extend(f"{axis} at {name}" for axis, good in zip(axes, ok) if not good)

        def rows(c: tune.Tuned, label=""):
            for m, mass in enumerate(cases):
                for k, t in enumerate(trims[mass]):
                    r = slice((m * n + k) * 3, (m * n + k) * 3 + 3)
                    add(f"{speed_name(t.airspeed)}, {mass}{label}", c.pm[r], c.gm[r], c.ok[r])
                    other = [x for x in cases if x != mass][0]
                    checks[f"{speed_name(t.airspeed)}, {mass}{CROSS}{other}{label}"] = (c.pm_cross[r], c.gm_cross[r])

        rows(tune.check(coupling.plant, params, q=q))
        rows(tune.check(coupling.plant, _gentle(params), q=q), ", gentle")
        gains = np.concatenate([0.5 * (grid[m1, k1] + grid[m2, k2]) for *_, (m1, k1, m2, k2) in between_meta])
        c = tune.check(extra.plant, gains, q=extra_q)
        stable = None
        for i, (name, *_) in enumerate(between_meta):
            r = slice(3 * i, 3 * i + 3)
            ok = c.ok[r]
            if kind(name) == "stall":
                stable = extra._stable(gains) if stable is None else stable
                ok = (c.pm[r] >= tune.PM_CROSS_LIMIT) & (c.gm[r] >= tune.GM_CROSS_LIMIT) & stable[r]
            add(name, c.pm[r], c.gm[r], ok)
        if not failed:
            break
    return grid, checks, failed, factor


def _camber(spec: Spec, failed: list) -> bool:
    """The pitch fails at an airspeed, and an airfoil turns the nose down."""
    return any(w.cm0 < 0 for w in spec.wings) and any(f.startswith("pitch at ") and not f.startswith("pitch at hover") for f in failed)


def _hover_airspeed_limit(hold, grid, trims: dict, cases: dict, checks: dict) -> int:
    """Return number of schedule points where fixed hover gains remain inside cross-case limits."""
    n = len(next(iter(trims.values())))
    hover_good = n
    alone = copy.copy(hold)
    alone.pair = None
    hover_gains = np.concatenate([np.tile(grid[m, 0], (n, 1)) for m in range(len(cases))])
    c, stable = tune.check(alone.plant, hover_gains, q=alone.problem()), alone._stable(hover_gains)
    speed_name = lambda v: "hover" if v == 0 else f"{v:.1f} m/s"
    for m, mass in enumerate(cases):
        for k, t in enumerate(trims[mass][1:], start=1):
            r = slice((m * n + k) * 3, (m * n + k) * 3 + 3)
            checks[f"{HOVER_GAINS}{speed_name(t.airspeed)}, {mass}"] = (c.pm[r], c.gm[r])
            good = c.ok[r] | ((c.pm[r] >= tune.PM_CROSS_LIMIT) & (c.gm[r] >= tune.GM_CROSS_LIMIT) & stable[r])
            if not good.all():
                hover_good = min(hover_good, k)
    return hover_good


def _rate_p_floor(plant, trims: list, dt: float, floor: float | None):
    """Bounds (lo, hi) [3 N, 6] of the wing schedule with the roll and pitch rate P at airspeed at least floor times the start
    rate P of tune.initial_guess. floor None: the default bounds."""
    lo, hi = tune.bounds(plant.yaw, tune._yaw_d(plant))
    if floor is None:
        return lo, hi
    rows = np.repeat([t.airspeed > 0 for t in trims], 3) & np.tile([True, True, False], len(trims))
    lo = lo.copy()
    lo[rows, 0] = np.minimum(np.maximum(lo[rows, 0], floor * tune.initial_guess(plant, dt)[rows, 0]), hi[rows, 0])
    return lo, hi


def _predict_wing(vehicle: Vehicle, model: dict | None, iters: int, first_flight: bool = False, progress=None) -> Prediction:
    """Tune coupled 3-axis roll/pitch/yaw loops across hover-to-cruise schedule for motors-only tailsitters, then fly the tune
    through the large disturbances of upset.check. A tune that fails the check is tuned again with the next floor of WING_LADDER."""
    if not UPSET_CHECK:
        try:
            return _predict_wing_once(vehicle, model, iters, first_flight, progress, None)
        except TuneError as e:
            if first_flight or getattr(e, "prediction", None) is None:
                raise
            return _predict_wing_once(vehicle, model, iters, first_flight, progress, None, reduce=True)
    from . import upset
    tried = []  # (prediction, check); check None: the tune misses the margin limits
    margin_error = None
    for k, floor in enumerate(WING_LADDER):
        part = (lambda f, k=k: progress((k + 0.8 * f) / len(WING_LADDER))) if progress else None
        try:
            prediction = _predict_wing_once(vehicle, model, iters, first_flight, part, floor)
        except TuneError as e:
            if getattr(e, "prediction", None) is None:
                raise  # not a margin failure: no tune to fly
            margin_error = margin_error or e
            tried.append((e.prediction, None))
            continue
        result = upset.check(prediction)
        tried.append((prediction, result))
        if progress:
            progress((k + 1) / len(WING_LADDER))
        if result.ok:
            break
    good = [t for t in tried if t[1] is not None]
    if not good and not first_flight:
        for floor in WING_LADDER:
            try:
                prediction = _predict_wing_once(vehicle, model, iters, first_flight, None, floor, reduce=True)
            except TuneError:
                continue
            good.append((prediction, upset.check(prediction)))
            tried.append(good[-1])
            if good[-1][1].ok:
                break
    if not good:
        raise margin_error
    # the first that passes; else no ground contact first, then the smallest error as a fraction of its limit
    prediction, result = min(good, key=lambda t: (not t[1].ok, t[1].alt_min < upset.GROUND,
                                                  max(t[1].worst / upset.LIMIT, t[1].dash / upset.DASH_LIMIT)))
    if progress:
        progress(1.0)
    prediction.upset = result
    prediction.report += "\n" + upset.report(result, [(t[0].rate_p_floor, t[1]) for t in tried], prediction.rate_p_floor)
    if result.alt_min < upset.GROUND:
        error = TuneError(f"{vehicle.spec.name}: no tailsitter tune passes the large-disturbance check without hitting the "
                          f"ground (lowest altitude {result.alt_min:.1f} m). Do not fly this tune.")
        error.prediction = prediction
        raise error
    return prediction


def _predict_wing_once(vehicle: Vehicle, model: dict | None, iters: int, first_flight: bool, progress, floor, reduce: bool = False) -> Prediction:
    """_predict_wing with one rate P floor at airspeed (_rate_p_floor)."""
    spec = vehicle.spec
    span = spec.mass_max - spec.mass_min
    cases = {"minimum mass": (vehicle.min, 0.0), "maximum mass": (vehicle.max, span)}
    faster = lambda payload: math.sqrt((spec.mass_min + payload) / spec.mass_min)
    index, trims, stall, points = _wing_schedule(vehicle, cases)
    n = len(index)
    from . import aero, transition
    v_cruise = max(2, int(round(float(spec.cruise))))
    if spec.airspeed_min is not None:
        v_min_raw = float(spec.airspeed_min)
    else:
        v_stall = aero.stall_speed(spec, vehicle.max.mass)
        v_min_raw = min(max(1.2 * v_stall, 0.5 * spec.cruise), 0.85 * spec.cruise)
    v_min = max(1, min(math.ceil(v_min_raw - 1e-6), v_cruise - 1))  # rounded up (the cruise cap can hold it lower: physics.warnings)
    if spec.airspeed_max is not None:
        v_max_raw = float(spec.airspeed_max)
    else:
        v_max_raw = max(1.35 * spec.cruise, spec.cruise + 4.0)
        v_level = aero.max_level_speed(vehicle)
        if v_level is not None:
            v_max_raw = max(spec.cruise + 1.0, min(v_max_raw, 0.95 * v_level))
    v_max = max(v_cruise + 1, int(round(v_max_raw)))
    trans = transition.transition_params(vehicle, float(v_min), float(v_cruise))
    pos_p, vel_p = float(trans["Q_P_D_POS_P"]), float(trans["Q_P_D_VEL_P"])

    pair = list(range(n, 2 * n)) + list(range(n))
    coupling = coupled.Coupling(vehicle, points, pair=pair, hold=False)
    start = tune.initial_guess(coupling.plant, vehicle.dt)
    trim_list = [t for name in cases for t in trims[name]]
    bounds = _rate_p_floor(coupling.plant, trim_list, vehicle.dt, floor)
    result = tune.tune(coupling.plant, iters=iters, q=coupling.problem(), progress=progress, bounds_override=bounds)
    hold = coupled.Coupling(vehicle, points, pair=pair, like=coupling, pos_p=pos_p, vel_p=vel_p)
    q = hold.problem()

    between_meta = []
    for m, (mass, (case, payload)) in enumerate(cases.items()):
        for k in range(n - 1):
            a, b = trims[mass][k], trims[mass][k + 1]
            through = STALL if stall == (index[k], index[k + 1]) else ""
            between_meta.append((f"{through}between {('hover' if a.airspeed == 0 else f'{a.airspeed:.1f} m/s')} and {('hover' if b.airspeed == 0 else f'{b.airspeed:.1f} m/s')}, {mass}",
                                 case, flight.trim(vehicle, 0.5 * (a.airspeed + b.airspeed), payload, a), (m, k, m, k + 1)))
    middle_case = vehicle.at_payload(0.5)
    for k in range(n):
        v = trims["minimum mass"][k].airspeed * faster(0.5 * span)
        between_meta.append((f"{('hover' if v == 0 else f'{v:.1f} m/s')}, middle mass", middle_case,
                             flight.trim(vehicle, v, 0.5 * span, trims["minimum mass"][k]), (0, k, 1, k)))
    extra = coupled.Coupling(vehicle, [(case, t) for _, case, t, _ in between_meta], pos_p=pos_p, vel_p=vel_p)
    extra_q = extra.problem()
    factors = FIRST_FLIGHT_FACTORS if first_flight else (1.0,)
    grid, checks, failed, factor = _wing_checks(vehicle, trims, index, stall, cases, result, coupling, q, between_meta, extra, extra_q, factors)
    if failed:
        result_hold = tune.tune(hold.plant, init=result.params, iters=max(iters // 2, 80), q=q, bounds_override=bounds)
        grid_h, checks_h, failed_h, factor_h = _wing_checks(vehicle, trims, index, stall, cases, result_hold, hold, q, between_meta, extra, extra_q, factors)
        if len(failed_h) < len(failed):
            result, grid, checks, failed, factor = result_hold, grid_h, checks_h, failed_h, factor_h
    if failed and reduce:  # only when no full tune meets the limits: another start or floor is better than less bandwidth in hover
        grid, checks, failed, factor = _wing_checks(vehicle, trims, index, stall, cases, result, hold, q, between_meta, extra, extra_q, FULL_FACTORS[1:])
    hover_good = _hover_airspeed_limit(hold, grid, trims, cases, checks)
    error = TuneError(f"{spec.name}: the margin limits are not met for {', '.join(failed)}. {CAMBER if _camber(spec, failed) else ''}{SLOW}, or a lower aero.cruise_ms. Margins: {_margin_table(checks)}") if failed else None

    def values_at(m, k):
        case = vehicle.min if m == 0 else vehicle.max
        out = export.scheduled(vehicle, case, grid[m, k])
        plant = coupling.plant[(m * n + k) * 3:(m * n + k) * 3 + 3]
        acc = np.degrees(plant.acc_max)
        return out | {f"ATC_ACC_{name}_MAX": float(f"{x:.4g}") for name, x in zip(export.ACC, acc)}

    speed = [SpeedPoint(t.airspeed, t.airspeed * math.cos(t.pitch + spec.incidence), (t, heavy), grid[:, k], values_at(0, k), values_at(1, k),
                        min(flight.roll_rate(vehicle, t), flight.roll_rate(vehicle, heavy)))
             for k, (t, heavy) in enumerate(zip(trims["minimum mass"], trims["maximum mass"]))]
    sensors = [p.sensor for p in speed]
    if any(b <= a for a, b in zip(sensors, sensors[1:])):
        raise TuneError(f"{spec.name}: the airspeed along the wing chord does not increase from hover to cruise: {[round(x, 1) for x in sensors]} m/s. Check aero.cruise_ms and the angle of the wing (incidence_deg)")
    low, high = speed[0].low, speed[0].high
    cruise_tilt = min(max(math.degrees(max(-t.pitch for t in speed[-1].trims)), 10.0), 80.0)
    airspeed_params = {"AIRSPEED_MIN": v_min, "AIRSPEED_CRUISE": v_cruise, "AIRSPEED_MAX": v_max}
    # QHOVER and QLOITER use the maximum mix, QSTABILIZE and QACRO the manual mix (QuadPlane::update_throttle_mix)
    mix = {"ATC_THR_MIX_MAX": THR_MIX_MAX, "ATC_THR_MIX_MAN": THR_MIX_MAX}
    faster = np.max([grid[..., k].max(1) / np.maximum(grid[:, 0, :, k], 1e-9) for k in (0, 2)], axis=(0, 1))  # rate P and D
    values = export.fixed(vehicle) | low | slew.smax(vehicle, grid[0, 0], grid[1, 0], faster) | {"ATC_ANGLE_MAX": float(f"{cruise_tilt:.3g}")} | mix | airspeed_params | trans
    if cruise_tilt > ROLL_MAX:
        values["Q_TAILSIT_RLL_MX"] = ROLL_MAX
    hover_limit = None if hover_good == n else speed[hover_good - 1].sensor
    script = lua.render(vehicle, low, high, GENTLE, speed=[(p.sensor, p.low, p.high) for p in speed[1:]], hover_limit=hover_limit)
    tuned = {"min": grid[0, 0], "max": grid[1, 0]}
    prediction = Prediction(vehicle, tuned, checks, False, values, low, high, script,
                            export.report(vehicle, tuned, checks, False, start, result, speed, hover_limit, factor=factor, first_flight=first_flight),
                            speed, index.index(stall[1]) if stall else None, hover_limit, factor=factor)
    prediction.rate_p_floor = floor
    if error:
        error.prediction = prediction
        raise error
    return prediction


def _predict_heli(spec: Spec, vehicle: Vehicle, iters: int, first_flight: bool, progress=None) -> Prediction:
    """One shared gain set: the Lua script keeps helicopters at lambda = 0, so the gains flown must meet the
    full margin limits at minimum, middle and maximum mass."""
    dt = vehicle.dt
    base = tune.axis_plants(vehicle, vehicle.min)
    # The parameter file holds the minimum-mass feedforward (ATC_RAT_*_FF), and the script does not change it: every mass flies it.
    same_ff = lambda p: p if base.ff is None else p.replace(ff=base.ff)
    plist = [("minimum mass", base),
             ("middle mass", same_ff(tune.axis_plants(vehicle, vehicle.at_payload(0.5)))),
             ("maximum mass", same_ff(tune.axis_plants(vehicle, vehicle.max)))]
    lo, hi = tune.heli_bounds(plist[2][1].yaw, dual=bool(spec.heli.dual_separation))

    with_q = lambda plants: [(label, p, tune.problem(p, dt=dt)) for label, p in plants]

    def evaluate(params, plants):
        """Margins of every set that flies; the indices of the axes outside the limits. plants: (label, plant, problem)."""
        checks, bad = {}, set()
        gentle = [(plants[k][0] + ", gentle", plants[k][1], plants[k][2], True) for k in (0, 1, 2)]
        for label, p, q, soft in [(label, p, q, False) for label, p, q in plants] + gentle:
            c = tune.check(p, _gentle(params) if soft else params, q=q)
            checks[label] = (c.pm, c.gm)
            bad |= {k for k, ok in enumerate(c.ok) if not ok}
        return checks, bad

    def back_off(params, plants):
        """Lower the bandwidth of each axis outside the limits at any mass (rate P and angle P times f, rate I times f^2)
        until the one shared set meets them at every mass. None if an axis still fails at 0.5."""
        f = np.ones(3)
        while True:
            scaled = np.maximum(params * np.stack([f, f**2, f**0, f**0, f**0, f], axis=1), lo)
            checks, bad = evaluate(scaled, plants)
            if not bad:
                return scaled, checks
            if (f[list(bad)] <= 0.5 + 1e-9).any():
                return None, checks
            f[list(bad)] = np.maximum(f[list(bad)] * 0.93, 0.5)

    # Tune at the maximum mass (the most demanding plant), then lower the bandwidth of an axis that fails at another mass.
    plist = with_q(plist)
    start = tune.initial_guess(plist[2][1], dt)
    start[:, 4] = 20.0
    start = np.clip(start, lo, hi)
    result = tune.tune(plist[2][1], init=start, iters=iters, q=plist[2][2], bounds_override=(lo, hi), progress=progress)
    shared, checks_f = back_off(result.params, plist)
    if shared is None:
        raise TuneError(f"{spec.name}: no shared helicopter gain set meets the margin limits at every mass. Check heli.servo_tau_s, the head speed and the inertia, or use a smaller payload. Margins: {_margin_table(checks_f)}")
    for factor in FIRST_FLIGHT_FACTORS if first_flight else FULL_FACTORS:
        scale = np.array([factor, factor**2, 1.0, 1.0, 1.0, factor])
        params = np.maximum(shared * scale, lo)
        plants_f = plist if (factor >= 1.0 or base.ff is None) else with_q([(label, p.replace(ff=p.ff * factor)) for label, p, _ in plist])
        checks_f, bad = evaluate(params, plants_f)
        if not bad:
            break
    if bad:
        raise TuneError(f"{spec.name}: no shared helicopter gain set meets the margin limits at every mass. Check heli.servo_tau_s, the head speed and the inertia, or use a smaller payload. Margins: {_margin_table(checks_f)}")
    checks = checks_f
    case = replace(vehicle.min, ff=vehicle.min.ff * factor) if (factor < 1.0 and vehicle.min.ff is not None) else vehicle.min
    low = export.scheduled(vehicle, case, params)
    values = export.fixed(vehicle) | low
    script = lua.render(vehicle, low, low, GENTLE)
    tuned = {"min": params, "max": params}
    report = export.report(vehicle, tuned, checks, False, start, result, factor=factor, first_flight=first_flight)
    return Prediction(vehicle, tuned, checks, False, values, low, low, script, report, factor=factor)

