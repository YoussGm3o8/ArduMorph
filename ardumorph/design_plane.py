"""Requirements in, vehicle out: the conventional plane, in numbers, that meets a set of requirements best.

The search goes over the wing area, the aspect ratio, the motor, the propeller and the battery, with the motors and packs of design.py. A closed
form of cruise.py and aero.py ranks all the combinations. Then the full model checks the best ones. The weights are estimates.
"""

import functools
import math
from dataclasses import replace

import numpy as np

from . import aero, cruise, design as multi, physics
from .physics import RHO, USABLE, G
from .spec import SpecError, _parse_site, parse_spec, prop_mass

FLIGHT_MARGIN = 1.2  # the reserve of design.HOVER_MARGIN. docs/method.md has the model against 5 published planes: 0.45 to 1.5 times their flight time
AIRFRAME = (2.8, 0.07, 7.0)  # airframe_mass: a fit to the published weights of 6 foam planes of 0.65 to 2.4 kg and of the Penguin B (21.5 kg)
AIRFRAME_RANGE = (0.65, 7)  # kg, takeoff weight. Outside it, the estimate is weak
CD0 = 0.02  # zero-lift drag of the wing and the tail, on their area. An estimate for a clean foam plane, not a fit
BODY_DRAG = 0.0022  # m2 / kg^(2/3): the drag area of the fuselage. An estimate: 15 x 12 cm with Cd 0.25 for 3 kg
TAIL_ARM = 0.36  # tail arm / span. The next four are those of examples/plane.toml
TAIL_VOLUME, FIN_VOLUME = 0.53, 0.0354
TAIL_ASPECT, FIN_ASPECT = 3.9, 1.7
STATIC_MARGIN = 0.15  # of the chord, at the full payload
WING_SHARE = (0.5, 0.09, 0.05)  # of the airframe mass: wing, horizontal tail, fin. The rest is the fuselage
MIN_SPEED = 1.25  # AIRSPEED_MIN / stall speed: a turn with a bank of 45 deg stalls at 1.19
CRUISE_SPEED = 1.4  # AIRSPEED_CRUISE / stall speed, at least
TOP_SPEED = 0.95  # AIRSPEED_MAX / top speed of the model, at most
MOTOR_LOAD = 0.5  # share of the load of a short static test: a climb takes 20 to 30 s at full throttle
LAUNCH_THRUST = 0.5  # static thrust / weight, for a launch by hand
CHORD_MIN = 0.15  # m: a smaller wing has more drag and less lift than the model. The published planes have 0.18 m or more
SPEEDS = (1.0, 1.06, 1.13, 1.21, 1.3, 1.42, 1.6)  # speeds of the closed form / the lowest cruise speed
CLIMB_SPEEDS = (1.15, 1.35, 1.6, 1.9, 2.3, 2.8, 3.5)  # the same for the climb, / stall speed
AREAS = np.geomspace(0.12, 3.0, 17).round(3)  # m2
ASPECTS = (6.0, 8.0, 10.0, 12.0)
CELLS = (2, 3, 4, 6, 8, 12)
BLOCK = 40000  # rows in one step: small arrays stay in the cache of the processor
GOALS = {"light": "takeoff_kg", "time": "flight_min", "small": "span_m"}
# requirement: (smallest, largest) value. The names are those of the command line and of the MCP server
LIMITS = {"flight_min": (1, 1500), "range_km": (1, 1500), "payload_kg": (0, 12), "stall_ms": (4, 30), "cruise_ms": (6, 60), "speed_ms": (5, 80), "climb_ms": (0.5, 30),
          "takeoff_kg": (0.2, 25), "span_m": (0.4, 6), "avionics_w": (0, 1000), "cells": (2, 12), "altitude_m": (-400, 6000), "temperature_c": (-50, 60)}
AT_LEAST, AT_MOST = ("flight_min", "range_km", "speed_ms", "climb_ms"), ("stall_ms", "takeoff_kg", "span_m")
DEFAULTS = {"flight_min": (30.0, "Flight time: at least 30 min at the cruise speed, with the full payload."), "stall_ms": (12.0, "Stall speed: at most 12 m/s with the full payload."),
            "climb_ms": (3.0, "Climb rate: at least 3 m/s with the full payload."), "avionics_w": (5.0, "Avionics power: 5 W.")}


def airframe_mass(area, aspect, takeoff):
    """kg of the wing, tail, fuselage, servo mounts and landing gear. Above 7 kg, a plane has a stronger composite structure and a landing gear."""
    wing, share, heavy = AIRFRAME
    return wing * area**1.5 * np.sqrt(aspect / 8) + share * takeoff * np.maximum(takeoff / heavy, 1.0)


@functools.cache
def _grid() -> tuple[dict, dict, dict]:
    """Columns of the motor and propeller pairs, of the packs without their cell count, and of the wings."""
    from .app import motors

    catalog, pairs, last = motors(), [], 0.0
    for w, h in sorted(multi._stators(catalog), key=lambda size: multi.motor_mass(*size)):
        kg, kvs = multi._sold_kvs(catalog, w, h, 0.3)
        if kg < 1.25 * last or not kvs or kg > 3.0:
            continue  # near the size before it
        last = kg
        fit = [d for d in multi.DIAMETERS if d >= 4 and 6.5 <= 25.4 * d / w <= 12.5]
        for kv, rated in kvs:
            for d in fit[::2] if len(fit) > 5 else fit:
                for ratio in (0.5, 0.65, 0.8, 1.0):  # a plane needs more pitch than a multirotor
                    pairs.append((w, h, kv, kg, d, round(2 * d * ratio) / 2, 2, prop_mass(d, 2), rated))
    pack = {k: x[::2] for k, x in multi._packs().items()} | {"mah": 1000 * multi._packs()["ah"][::2], "kind": np.array([kind for *_, kind in multi._grid()[1]])[::2]}
    area, aspect = (x.ravel() for x in np.meshgrid(AREAS, ASPECTS, indexing="ij"))
    keep = np.sqrt(area / aspect) >= CHORD_MIN
    area, aspect = area[keep], aspect[keep]
    span = np.sqrt(area * aspect).round(3)
    aspect = span**2 / area
    arm = TAIL_ARM * span
    alpha = np.radians(np.linspace(0.0, 30.0, 301))
    lift = np.array([aero.coefficients(alpha, a, CD0)[0].max() for a in aspect])
    tables = multi._columns(pairs), pack, {"area": area, "aspect": aspect, "span": span, "arm": arm, "lift_max": lift, "tail": (TAIL_VOLUME * area**2 / span / arm).round(4),
                                         "fin": (FIN_VOLUME * area * span / arm).round(4)}
    return tuple({k: x.astype(np.float32) if x.dtype.kind == "f" else x for k, x in table.items()} for table in tables)  # half the memory: faster


def _parse(d: dict) -> tuple[dict, list]:
    """The requirements with their defaults, and the list of what the search assumed."""
    q = multi._checked(d, LIMITS, GOALS)
    if q["goal"] == "time" and not any(k in q for k in ("takeoff_kg", "span_m")):
        raise SpecError("the longest flight needs a limit: give the largest takeoff weight or wing span")
    assumed = [f"The flight time and the range of the model are at least {100 * (FLIGHT_MARGIN - 1):.0f} % above your numbers: a real flight has turns, climbs and wind."]
    for k, (value, text) in DEFAULTS.items():
        if k not in q and not (k == "flight_min" and (q["goal"] == "time" or "range_km" in q)):
            q[k] = value
            assumed.append(text)
    q.setdefault("payload_kg", 0.0)
    if "cruise_ms" not in q:
        assumed.append(f"Cruise speed: that of the best range, and at least {CRUISE_SPEED} times the stall speed. The flight time and the range are for this speed.")
    if "cells" not in q:
        assumed.append("Cells in series: at most 3, and one more for each kg of takeoff weight.")
    assumed.append(f"Static thrust: at least {LAUNCH_THRUST} times the takeoff weight, for a launch by hand.")
    if "altitude_m" in q or "temperature_c" in q:
        assumed.append("The flight time, the range and the climb are for the air at your site. The stall, cruise and top speeds are for sea level, as the airspeed sensor "
                       "shows them. The specification of a plane has no site: after you load it, all its figures are for sea level.")
    assumed.append("All the weights are estimates. Put the values of the parts that you buy in the vehicle, and weigh it before the final tune.")
    return q, assumed


def _drive(q: dict, air: float, cells, pair: dict, pack: dict) -> dict:
    """Static thrust (N) and current of the pairs with the packs at full throttle. The arrays broadcast."""
    pitch, volts = 0.0254 * pair["pitch_in"], cells * pack["v_max"]
    k_t, k_q = multi._coefficients(0.0254 * pair["diameter_in"], pitch, pair["blades"], air)
    kv, i0 = pair["kv"] * 2 * math.pi / 60, pair["no_load_current_a"]
    top = _full_throttle(volts, kv, physics.DRIVE_RESISTANCE * pair["resistance_ohm"], i0, k_q, pitch, 0.0)
    amps = i0 + kv * k_q * top**2
    ok = ((volts * amps <= MOTOR_LOAD * multi._load_limit(pair["mass_kg"]) * pair["mass_kg"])
          & (amps + q["avionics_w"] / volts <= np.minimum(pack["c_max"] * pack["ah"], multi.AMPS_PER_CELL * cells)))
    return {"ok": ok, "thrust": k_t * top**2, "amps": amps, "fixed": pair["mass_kg"] + pair["prop_kg"] + cells * pack["cell_kg"] + q["payload_kg"] + multi.electronics_mass(0.0)}


def _weigh(q: dict, cells, drive: dict, wing: dict) -> dict:
    """Takeoff weight and stall speed of the drives with the wings. The arrays broadcast."""
    fixed = drive["fixed"] + airframe_mass(wing["area"], wing["aspect"], 0.0)
    share, square = 1 - (multi.electronics_mass(1.0) - multi.electronics_mass(0.0)), AIRFRAME[1] / AIRFRAME[2]
    light = fixed / (share - AIRFRAME[1])
    root = share**2 - 4 * square * fixed  # negative: too heavy for any structure
    takeoff = np.where(light <= AIRFRAME[2], light, np.where(root > 0, (share - np.sqrt(np.maximum(root, 0.0))) / (2 * square), 1e9))
    stall = np.sqrt(takeoff * (2 * G / (RHO * wing["area"] * wing["lift_max"])))
    ok = (drive["ok"] & (("cells" in q) | (cells <= 3 + takeoff))
          & (drive["thrust"] >= LAUNCH_THRUST * takeoff * G))
    return {"ok": ok, "takeoff_kg": takeoff, "stall_ms": stall, "span_m": wing["span"]}


def _full_throttle(volts, kv, r, i0, k_q, pitch, v):
    """aero.full_throttle_omega for arrays."""
    a, c = r * kv * k_q, np.maximum(volts - r * i0, 0.0)
    b = 1 / kv - a * aero.TORQUE_DROP * 2 * math.pi * v / (aero.ZERO_THRUST_ADVANCE * pitch)
    low = (1 - aero.TORQUE_DROP) * a
    return np.minimum((-b + np.sqrt(b * b + 4 * a * c)) / (2 * a), (-1 / kv + np.sqrt(1 / kv**2 + 4 * low * c)) / (2 * low))


def _parts(rows: dict, air: float) -> dict:
    """The values of the parts of each row that the flight needs."""
    pair, pack, wing = ({k: x[rows[name]] for k, x in table.items() if x.dtype.kind == "f"} for name, table in zip(("pair", "pack", "wing"), _grid()))
    diameter, pitch = 0.0254 * pair["diameter_in"], 0.0254 * pair["pitch_in"]
    k_t, k_q = multi._coefficients(diameter, pitch, pair["blades"], air)
    return wing | {"weight": rows["takeoff_kg"] * G, "body": BODY_DRAG * rows["takeoff_kg"]**(2 / 3), "pitch": pitch, "k_t": k_t, "k_q": k_q, "kv": pair["kv"] * 2 * math.pi / 60,
                   "r": physics.DRIVE_RESISTANCE * pair["resistance_ohm"], "i0": pair["no_load_current_a"], "ah": pack["ah"],
                   "v_max": rows["cells"] * pack["v_max"], "v_min": rows["cells"] * pack["v_min"]}


def _drag(c: dict, air: float, v):
    """aero.level_drag for arrays."""
    q = 0.5 * RHO * air * v * v
    lift = c["weight"] / (q * (c["area"] + c["tail"]))
    return q * (c["body"] + CD0 * (c["area"] + c["tail"] + c["fin"]) + lift**2 / (math.pi * aero.OSWALD) * (c["area"] / c["aspect"] + c["tail"] / TAIL_ASPECT))


def _spare(c: dict, air: float, v):
    """N, the full-throttle thrust less the drag at v m/s, as aero.max_level_speed."""
    top = _full_throttle(c["v_max"], c["kv"], c["r"], c["i0"], c["k_q"], c["pitch"], v)
    return c["k_t"] * top**2 * np.maximum(1 - v * 2 * math.pi / (aero.ZERO_THRUST_ADVANCE * c["pitch"] * top), 0.0) - _drag(c, air, v)


def _has_speed(rows: dict, v) -> np.ndarray:
    """True for each row that flies level at v m/s, with the air of sea level as aero.max_level_speed."""
    return _spare(_parts(rows, 1.0), 1.0, v) >= 0


def _slowest(stall):
    """m/s, the lowest cruise airspeed. The firmware has AIRSPEED_MIN in whole numbers, below AIRSPEED_CRUISE."""
    return np.maximum(CRUISE_SPEED * stall, _lowest(stall))


def _lowest(stall):
    """m/s, the lowest cruise airspeed that the user can ask for."""
    return np.ceil(np.ceil(10 * MIN_SPEED * stall - 1e-4) / 10) + 0.6


def _fly(q: dict, rows: dict, air: float) -> dict:
    """Cruise airspeed, the flight time and the range at this speed, and the climb of each row: cruise.cruise and cruise.climb_rate at a few speeds."""
    c = _parts(rows, air)
    volts, slow = 0.5 * (c["v_max"] + c["v_min"]), _slowest(rows["stall_ms"])
    given = rows["miss"] != "cruise_ms" if "cruise_ms" in q else np.zeros(len(slow), dtype=bool)  # a row that cannot fly the speed of the user flies its own
    minutes, km, best = np.zeros(len(slow)), np.zeros(len(slow)), slow
    for x in SPEEDS if not given.all() else (1.0,):
        speed = np.where(given, q.get("cruise_ms", 0.0), x * slow)
        v = speed / math.sqrt(air)
        thrust = _drag(c, air, v)
        half = math.pi * v / (aero.ZERO_THRUST_ADVANCE * c["pitch"])
        omega = half + np.sqrt(half**2 + thrust / c["k_t"])
        torque = np.maximum(aero.inflow_torque(c["k_q"], omega, v, c["pitch"]), thrust * v / (cruise.PROP_EFFICIENCY_MAX * omega))
        amps = torque * c["kv"] + c["i0"]
        needed = omega / c["kv"] + amps * c["r"]
        time = np.where(needed <= c["v_max"], 60 * USABLE * c["ah"] * volts / (needed * amps + q["avionics_w"]), 0.0)
        far = 0.06 * time * v
        more = far > km
        minutes, km, best = np.where(more, time, minutes), np.where(more, far, km), np.where(more, speed, best)
    # the climb of cruise.climb_rate has the static rotor speed at the duty limit of 1
    static = _full_throttle(c["v_max"], c["kv"], c["r"], c["i0"], c["k_q"], c["pitch"], 0.0)
    zero, climb = aero.ZERO_THRUST_ADVANCE * c["pitch"] * static / (2 * math.pi), np.zeros(len(slow))
    for x in CLIMB_SPEEDS:
        v = x * rows["stall_ms"] / math.sqrt(air)
        climb = np.maximum(climb, v * np.minimum((c["k_t"] * static**2 * np.maximum(1 - v / zero, 0.0) - _drag(c, air, v)) / c["weight"], 1.0))
    return {"cruise_ms": best, "flight_min": minutes / FLIGHT_MARGIN, "range_km": km / FLIGHT_MARGIN, "climb_ms": climb}


def _misses(q: dict, rows: dict, flown: bool) -> dict:
    """The requirements that need the flight, or only the top speed: name -> True for each row that misses it."""
    if flown:
        return {k: rows[k] < q[k] for k in ("flight_min", "range_km", "climb_ms") if k in q}
    return {k: ~_has_speed(rows, _top(k, q[k])) for k in ("speed_ms", "cruise_ms") if k in q}


def _top(k: str, x: float) -> float:
    """m/s, the top speed that a cruise or top speed of x needs: AIRSPEED_MAX is a whole number, above the cruise and not below the speed that the user asks for."""
    return (math.ceil(x) if k == "speed_ms" else x + 1) / TOP_SPEED


def _candidates(q: dict, air: float, near: bool = False) -> dict[str, np.ndarray]:
    """Columns of all the combinations that can meet the requirements, without the flight. "near": also those that miss one requirement, "miss"."""
    pair, pack, wing = _grid()
    kind, out = pack["kind"], []
    for cells in CELLS if near or "cells" not in q else [q["cells"]]:
        for use in np.array_split(np.nonzero(pair["rated_cells"] >= cells)[0], 12):
            drive = _drive(q, air, cells, {k: x[use, None] for k, x in pair.items()}, pack)
            i, j = np.nonzero(drive["ok"] & (near | (kind == q.get("chemistry", kind))))
            drive = {k: np.broadcast_to(x, drive["ok"].shape)[i, j] for k, x in drive.items()}
            f = _weigh(q, cells, {k: x[:, None] for k, x in drive.items()}, wing)
            misses = {k: f[k] > q[k] for k in ("stall_ms", "span_m") if k in q} | {"takeoff_kg": f["takeoff_kg"] > q.get("takeoff_kg", LIMITS["takeoff_kg"][1])}
            if "cruise_ms" in q:
                misses["cruise_ms"] = _lowest(f["stall_ms"]) > q["cruise_ms"]
            misses |= {"cells": np.array(cells != q.get("cells", cells)), "chemistry": (kind[j] != q.get("chemistry", kind[j]))[:, None]}
            count = sum((x.astype(np.int8) for x in misses.values()), np.zeros(f["ok"].shape, np.int8))
            at = np.nonzero(f["ok"] & (count <= near))
            miss = np.full(len(at[0]), "", dtype="U10")
            for k, x in misses.items():
                miss[np.broadcast_to(x, count.shape)[at]] = k
            out.append({"pair": use[i[at[0]]], "pack": j[at[0]], "wing": at[1], "cells": np.full(len(at[0]), cells), "amps": drive["amps"][at[0]], "miss": miss}
                       | {k: np.broadcast_to(f[k], count.shape)[at] for k in ("takeoff_kg", "stall_ms", "span_m")})
    return {k: np.concatenate([rows[k] for rows in out]) for k in out[0]}


def _search(q: dict, air: float, rows: dict, near: bool = False) -> dict[str, np.ndarray]:
    """The candidates that meet the requirements in flight, with their figures. "near": also those that miss exactly one requirement."""
    out = []
    for n in range(0, max(len(rows["pair"]), 1), BLOCK):
        some = {k: x[n:n + BLOCK] for k, x in rows.items()}
        for flown in (False, True):  # the top speed first: it is the smaller calculation, and the rest has fewer rows
            if flown:
                some |= _fly(q, some, air)
            count, miss = (some["miss"] != "").astype(int), some["miss"].copy()
            for k, x in _misses(q, some, flown).items():
                miss[x], count = k, count + x
            some = {k: x[count <= near] for k, x in (some | {"miss": miss}).items()}
        out.append(some)
    return {k: np.concatenate([some[k] for some in out]) for k in out[0]}


def static_margin(spec, payload: float) -> float:
    """Distance of the neutral point behind the CG / chord of the main wing, with the downwash on the tail."""
    cg, v, eps = physics.mass_properties(spec, payload)[1], spec.cruise, math.radians(1.0)
    (f0, m0), (f1, m1) = (aero.wings_loads(spec, cg, v * np.array([math.cos(a), 0.0, math.sin(a)]), np.zeros(3)) for a in (eps, 3 * eps))
    return float((m1[1] - m0[1]) / (f1[2] - f0[2])) / (spec.wings[0].area / spec.wings[0].span)


def _option(q: dict, air: float, row: dict) -> dict | None:
    """The specification of a combination and its figures from the full model, or None when it does not meet the requirements there."""
    plain = lambda x: float(f"{x:.6g}") if isinstance(x, float) else x  # the digits of a float32
    pair, pack, wing = ({k: plain(x[row[name]].item()) for k, x in table.items()} for name, table in zip(("pair", "pack", "wing"), _grid()))
    takeoff, cells = row["takeoff_kg"], row["cells"]
    frame, empty = float(airframe_mass(wing["area"], wing["aspect"], takeoff)), round(takeoff - q["payload_kg"], 3)
    slow = math.ceil(10 * MIN_SPEED * row["stall_ms"]) / 10
    surface = lambda area, aspect, x, z, kg: {"span_m": round(math.sqrt(aspect * area), 3), "area_m2": area, "position_m": [round(x, 3), 0.0, round(z, 3)], "mass_kg": round(kg, 4)}
    fin_span = math.sqrt(FIN_ASPECT * wing["fin"])
    d = {"name": "design", "mass": {"min_kg": empty, "max_kg": round(empty + q["payload_kg"], 3)},
         "aero": {"cruise_ms": max(q.get("cruise_ms", 0.0), 2 * slow), "airspeed_min_ms": slow, "cd0": CD0, "body_drag_area_m2": round(BODY_DRAG * takeoff ** (2 / 3), 5)},
         "wings": [{"span_m": wing["span"], "area_m2": wing["area"], "incidence_deg": 2.0, "position_m": [0.0, 0.0, 0.0], "mass_kg": round(WING_SHARE[0] * frame, 4)},
                   {**surface(wing["tail"], TAIL_ASPECT, -wing["arm"], 0.0, WING_SHARE[1] * frame), "incidence_deg": 0.0},
                   {**surface(wing["fin"], FIN_ASPECT, -wing["arm"], -0.4 * fin_span, WING_SHARE[2] * frame), "incidence_deg": 0.0, "dihedral_deg": 90.0}],
         "surfaces": [{"type": "aileron", "wing": 0, "span_fraction": [0.45, 0.9], "chord_fraction": 0.25, "max_deg": 20.0},
                      {"type": "elevator", "wing": 1, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 22.0},
                      {"type": "rudder", "wing": 2, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 25.0}],
         "motor": {"kv": pair["kv"], "mass_kg": round(pair["mass_kg"], 4)} | {k: pair[k] for k in ("stator_diameter_mm", "stator_height_mm")},
         "prop": {"diameter_in": pair["diameter_in"], "pitch_in": pair["pitch_in"], "blades": int(pair["blades"]), "mass_kg": round(pair["prop_kg"], 4)},
         "battery": {"cells": cells, "chemistry": pack["kind"], "capacity_mah": round(pack["mah"]), "mass_kg": round(cells * pack["cell_kg"], 3), "avionics_w": q["avionics_w"],
                     "c_rating": math.ceil((row["amps"] + q["avionics_w"] / (cells * pack["v_max"])) / pack["ah"])},
         "esc": {"current_a": next((a for a in multi.ESC_SIZES if a >= 1.1 * row["amps"]), math.ceil(1.1 * row["amps"]))}}
    try:
        for _ in range(4):  # the wing and the tail move until the static margin is right. The payload is at the CG
            if q["payload_kg"]:
                d["mass"]["payload_position_m"] = [round(float(physics.mass_properties(parse_spec(d), 0.0)[1][0]), 4), 0.0, round(0.09 * wing["span"], 3)]
            miss = static_margin(parse_spec(d), q["payload_kg"]) - STATIC_MARGIN
            for w in d["wings"]:
                w["position_m"][0] = round(w["position_m"][0] + miss * wing["area"] / wing["span"], 4)
        vehicle = physics.analyze(replace(parse_spec(d), site_density=air))
        flight, top = cruise.cruise(vehicle, vehicle.max), aero.max_level_speed(vehicle)
        climb = cruise.climb_rate(vehicle, vehicle.max)
        if flight is None or not climb:
            return None
        # AIRSPEED_CRUISE is the speed of the figures. AIRSPEED_MAX is a whole number
        speed, fast = q.get("cruise_ms") or max(float(flight.speed[flight.range_index]) * math.sqrt(air), float(_slowest(row["stall_ms"]))), math.floor(TOP_SPEED * top)
        speed = round(speed, 1) if speed != q.get("cruise_ms") else speed
        if fast < max(speed + 1, q.get("speed_ms", 0.0)):
            return None
        d["aero"] |= {"cruise_ms": speed, "airspeed_max_ms": float(min(fast, max(math.ceil(1.5 * speed), math.ceil(q.get("speed_ms", 0.0)))))}
        vehicle = physics.analyze(parse_spec(d))
    except SpecError:
        return None
    minutes, km = (float(np.interp(speed / math.sqrt(air), flight.speed, x)) / FLIGHT_MARGIN for x in (flight.minutes, flight.km))
    o = {"takeoff_kg": round(takeoff, 3), "cruise_ms": speed, "flight_min": minutes, "range_km": km,
         "stall_ms": aero.stall_speed(vehicle.spec, vehicle.max.mass), "speed_ms": top, "climb_ms": float(climb), "span_m": wing["span"], "area_m2": wing["area"]}
    if any(o[k] < 0.98 * q[k] for k in AT_LEAST if k in q) or physics.warnings(vehicle):
        return None
    masses = [("Motor", pair["mass_kg"]), ("Propeller", pair["prop_kg"]), ("Battery", cells * pack["cell_kg"]), ("Payload", q["payload_kg"]),
              ("Electronics and wires", float(multi.electronics_mass(takeoff))), ("Airframe", frame)]
    return {"spec": d, **o, "masses": [{"part": name, "kg": round(kg, 4)} for name, kg in masses if kg]}


def _reload(q: dict, air: float, rows: dict) -> tuple[dict, np.ndarray]:
    """The rows with the weights of the payload of q, and which of them are possible."""
    pair, pack, wing = ({k: x[rows[name]] for k, x in table.items()} for name, table in zip(("pair", "pack", "wing"), _grid()))
    drive = _drive(q, air, rows["cells"], pair, pack)
    f = _weigh(q, rows["cells"], drive, wing)
    return rows | {k: f[k] for k in ("takeoff_kg", "stall_ms")}, f["ok"] & (f["takeoff_kg"] <= LIMITS["takeoff_kg"][1])


def _with_payload(q: dict, air: float, rows: dict, payload: float) -> np.ndarray:
    """True for the rows that also meet the requirements with this payload."""
    rows, good = _reload(q | {"payload_kg": payload}, air, rows)
    good &= _lowest(rows["stall_ms"]) <= q.get("cruise_ms", math.inf)
    rows |= _fly(q, rows, air)
    for miss in (*(rows[k] > q[k] for k in AT_MOST if k in q), *_misses(q, rows, False).values(), *_misses(q, rows, True).values()):
        good = good & ~miss
    return good


def _blocked(q: dict, air: float) -> list[dict]:
    empty = q | {"payload_kg": 0.0}
    largest = {"payload_kg": lambda _: multi._best(_search(empty, air, _candidates(empty, air)), lambda some, x: _with_payload(q, air, some, x), q["payload_kg"]),
               "speed_ms": lambda rows: multi._best(rows, lambda some, x: _has_speed(some, _top("speed_ms", x)), q["speed_ms"])}

    def option(changed, row):  # with the weights of the payload, which can be the change
        rows = _reload(changed, air, {name: np.asarray(x) for name, x in row.items()})[0]
        return _option(changed, air, {name: x.item() for name, x in rows.items()})

    return multi._changes(q, _search(q, air, _candidates(q, air, near=True), near=True), LIMITS, AT_MOST, largest, lambda row: _grid()[1]["kind"][row["pack"]].item(), option)


def design(requirements: dict) -> dict:
    """The best planes, with the result of design.design."""
    q, assumed = _parse(requirements)
    site = {k: q[k] for k in ("altitude_m", "temperature_c") if k in q}
    air = _parse_site({"site": site}, True)["site_density"] if site else 1.0
    goal, rows, options, tried = GOALS[q["goal"]], _candidates(q, air), [], 0
    if goal in rows:  # the best first: most of the rows do not have to fly
        order = np.lexsort((rows["takeoff_kg"], rows[goal]))
        rows = {k: x[order] for k, x in rows.items()}
    while len(rows["pair"]) and len(options) < multi.OPTIONS and tried < 40:
        step = 4 * BLOCK if goal in rows else len(rows["pair"])
        some, rows = _search(q, air, {k: x[:step] for k, x in rows.items()}), {k: x[step:] for k, x in rows.items()}
        order = np.lexsort((some["takeoff_kg"], some[goal] * (-1 if goal in AT_LEAST else 1)))
        while len(order) and len(options) < multi.OPTIONS and tried < 40:
            row, tried = {k: x[order[0]].item() for k, x in some.items()}, tried + 1
            if option := _option(q, air, row):
                options.append(option)  # each option has another wing
                order, rows = order[some["wing"][order] != row["wing"]], {k: x[rows["wing"] != row["wing"]] for k, x in rows.items()}
            else:
                order = order[1:]
    if any(o["takeoff_kg"] < AIRFRAME_RANGE[0] for o in options):
        assumed.append(f"A design below {AIRFRAME_RANGE[0]} kg is lighter than the planes of the weight estimate: its real weight can be very different.")
    if any(o["takeoff_kg"] > AIRFRAME_RANGE[1] for o in options):
        assumed.append(f"A design above {AIRFRAME_RANGE[1]} kg is heavier than most of the planes of the weight estimate: a composite plane can be much heavier.")
    return {"options": options, "blocked": [] if options else _blocked(q, air), "assumed": assumed}
