"""Requirements in, vehicle out: the multirotor, in numbers, that meets a set of requirements best.

The search goes over the rotor count, the stator size, the KV, the propeller and the battery. The part catalogs only limit the
numbers to what the shops sell: near each motor of the search, there is a real one for the same cell count. A closed form of the propulsion model of
physics.py ranks all the combinations. Then the full model checks the best ones. The weights are estimates.
"""

import functools
import math

import numpy as np

from . import aero, physics
from .frames import frame_motors
from .physics import G, LEAN_THROTTLE, RHO, SPIN_MAX, USABLE
from .spec import CHEMISTRIES, SpecError, _num, _parse_site, _positive, motor_estimates, parse_spec, prop_mass

HOVER_MARGIN = 1.2  # the model hovers longer than a real vehicle: 36 min for the Holybro X650 kit with 10 Ah, 30 min published
LEAN_MAX = 55.0  # deg, the largest lean that the top speed may need
TIP_CLEARANCE = 1.15  # distance of two adjacent motors / propeller diameter
FRAMES = {4: 1, 6: 2, 8: 3}  # rotors -> FRAME_CLASS, all with FRAME_TYPE 1 (X)
CELLS = (1, 2, 3, 4, 6, 8, 12, 14)
PACKS = {"lipo": 30.0, "liion": 5.0}  # chemistry -> the largest continuous C rating that the search uses
CAPACITIES = {  # mAh
    "lipo": (300, 450, 550, 650, 850, 1000, 1300, 1500, 1800, 2200, 2600, 3000, 3300, 4000, 4500, 5000, 6000, 7000, 8000, 10000, 12000, 14000, 16000, 18000,
             22000, 25000, 30000, 35000, 40000),
    "liion": (2600, 3000, 3500, 4000, 4500, 5000, 6000, 7000, 8000, 9000, 10000, 13500, 15000, 18000, 20000, 22500, 25000, 27000, 30000, 36000, 40000, 45000)}
AMPS_PER_CELL = 30.0  # full-throttle pack current / cells in series: above it, the usual vehicle has more cells and thinner wires
DIAMETERS = (2, 2.5, 3, 3.5, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 20, 22, 24, 26, 28, 30, 32, 34, 36, 40, 44, 48, 52, 56, 60)  # in
ESC_SIZES = (10, 15, 20, 25, 30, 35, 40, 45, 50, 60, 80, 100, 120, 150, 200, 300)
OPTIONS = 4
GOALS = {"light": "takeoff_kg", "time": "hover_min", "small": "size_m"}
# requirement: (smallest, largest) value. The names are those of the command line and of the MCP server
LIMITS = {"hover_min": (1, 600), "payload_kg": (0, 100), "speed_ms": (1, 60), "takeoff_kg": (0.05, 200), "size_m": (0.05, 5), "prop_in": (1, 60),
          "twr": (1.2, 10), "avionics_w": (0, 5000), "cells": (1, 14), "rotors": (4, 8), "altitude_m": (-400, 6000), "temperature_c": (-50, 60)}
AT_LEAST, AT_MOST = ("hover_min", "speed_ms", "twr"), ("takeoff_kg", "size_m", "prop_in")


def frame_mass(size: float, rotors: int, takeoff):
    """kg of a carbon frame with landing gear, from its diagonal (m): a fit to frames of 0.22 to 0.96 m. A heavy vehicle needs a stronger one."""
    return np.maximum(1.3 * size**1.5 * math.sqrt(rotors / 4), 0.12 * takeoff)


def electronics_mass(takeoff):
    """kg of the flight controller, GPS, radio, ESCs and wires."""
    return 0.06 + 0.05 * takeoff


def _load_limit(motor_mass):
    """W/kg, the largest full-throttle electrical power for the motor mass: the upper edge of the published static tests of 86 motors."""
    return 1000 * np.clip(26 * (0.035 / motor_mass) ** 0.6, 8.0, 26.0)


def motor_mass(stator_diameter, stator_height):
    """kg: motor_estimates, with the more massive bell of the catalog motors above 0.3 kg."""
    kg = motor_estimates(stator_diameter, stator_height, 1.0)[0]
    return kg * np.maximum(kg / 0.3, 1.0) ** 0.15


@functools.cache
def _grid():
    """Arrays of the motor and propeller pairs, and of the packs without their cell count."""
    from .app import motors

    sold = [m for m in motors() if "mass_kg" in m]
    pairs = []
    for w, h in sorted({(round(m["stator_diameter_mm"]), round(m["stator_height_mm"])) for m in motors()}):
        kg = motor_mass(w, h)
        near = [m for m in sold if abs(m["mass_kg"] / kg - 1) <= 0.3 and abs(m["stator_diameter_mm"] / w - 1) <= 0.2]
        kvs = [m["kv"] for m in near] or [1.0]
        steps = np.geomspace(min(kvs), max(kvs), max(round(math.log(max(kvs) / min(kvs)) / 0.16), 1) + 1)
        for kv in sorted({_round_kv(kv) for kv in steps}):
            rated = max((m.get("cells_max", 6) for m in near if abs(m["kv"] / kv - 1) <= 0.2), default=0)
            if not rated:
                continue  # no motor of this size and KV is sold
            for d in DIAMETERS:
                if 5.0 <= 25.4 * d / w <= 13.0:
                    kinds = ((0.5, 3), (0.65, 3), (0.8, 3), (0.6, 2)) if d < 8 else ((0.45, 2), (0.55, 2), (0.5, 3)) if d <= 10 else ((0.33, 2), (0.4, 2), (0.5, 2))
                    for ratio, blades in kinds:
                        pairs.append((w, h, kv, kg, d, round(d * ratio, 1) if d < 8 else round(2 * d * ratio) / 2, blades, prop_mass(d, blades), rated))
    names = ("stator_diameter_mm", "stator_height_mm", "kv", "mass_kg", "diameter_in", "pitch_in", "blades", "prop_kg", "rated_cells")
    pair = dict(zip(names, np.array(pairs, dtype=float).T))
    _, pair["resistance_ohm"], pair["no_load_current_a"] = motor_estimates(pair["stator_diameter_mm"], pair["stator_height_mm"], pair["kv"])
    packs = [(mah, mah / 1000 / CHEMISTRIES[kind][3], kind) for kind in PACKS for mah in CAPACITIES[kind]]
    return pair, packs


def _round_kv(kv: float) -> float:
    step = 50 if kv >= 1000 else 10 if kv >= 200 else 5
    return float(step * round(kv / step))


def _rotor_drag(diameter, air, pitch, blades, k_t, k_q, thrust, v, lean):
    """aero.rotor_drag for arrays."""
    radius = 0.5 * diameter
    q_area = RHO * air * math.pi * radius**2
    c_t0, c_q0 = k_t / (q_area * radius**2), k_q / (q_area * radius**3)
    lambda_0 = np.sqrt(0.5 * c_t0)
    profile = 2 * np.maximum(c_q0 - 1.15 * lambda_0 * c_t0, 0.0)
    axial = v * np.sin(lean)
    half = math.pi * axial / (aero.ZERO_THRUST_ADVANCE * pitch)
    tip = radius * (half + np.sqrt(half**2 + thrust / k_t))
    mu, c_t = v * np.cos(lean) / tip, thrust / (q_area * tip**2)
    lam = axial / tip + 0.5 * c_t / np.hypot(mu, lambda_0)
    lift = 5.7 * blades * aero.BLADE_WIDTH / math.pi
    return q_area * tip**2 * mu * (profile + lam * (1.5 * c_t + 0.375 * lift * lam))


def _avionics_pack(q: dict, minutes: float | None = None) -> tuple[float, float]:
    """(Wh, kg) of the separate LiPo pack for the avionics, with the usable share of a flight pack. (0, 0) when there is none."""
    if not (q["avionics_separate"] and q["avionics_w"]):
        return 0.0, 0.0
    energy = q["avionics_w"] * (minutes or q.get("hover_min", 60.0) * HOVER_MARGIN) / 60 / USABLE
    return energy, energy / (CHEMISTRIES["lipo"][3] * 3.7) + 0.02


def _parse(d: dict) -> tuple[dict, list]:
    """The requirements with their defaults, and the list of what the search assumed."""
    unknown = set(d) - {*LIMITS, "goal", "chemistry", "avionics_separate"}
    if unknown:
        raise SpecError(f"unknown requirement {', '.join(sorted(unknown))}; use {', '.join(LIMITS)}, chemistry, avionics_separate, goal")
    q = {k: _num(d, k, "requirements", integer=k in ("cells", "rotors")) for k in LIMITS if d.get(k) is not None}
    for k, x in q.items():
        if not LIMITS[k][0] <= x <= LIMITS[k][1]:
            raise SpecError(f"requirement {k} must be from {LIMITS[k][0]:g} to {LIMITS[k][1]:g}, got {x:g}")
    if q.get("rotors", 4) not in FRAMES:
        raise SpecError("requirement rotors must be 4, 6 or 8")
    q["goal"], q["avionics_separate"] = d.get("goal") or "light", d.get("avionics_separate") is True
    if q["goal"] not in GOALS:
        raise SpecError(f"requirement goal must be one of {', '.join(GOALS)}")
    if d.get("chemistry"):
        q["chemistry"] = d["chemistry"]
        if q["chemistry"] not in PACKS:
            raise SpecError(f"requirement chemistry must be one of {', '.join(PACKS)}")
    if q["goal"] == "time" and not any(k in q for k in AT_MOST):
        raise SpecError("the longest flight needs a limit: give the largest takeoff weight, frame size or propeller")
    assumed = [f"The hover time of the model is at least {100 * (HOVER_MARGIN - 1):.0f} % above your number, because real vehicles hover shorter than the model."]
    if "hover_min" not in q and q["goal"] != "time":
        q["hover_min"] = 10.0
        assumed.append("Hover time: at least 10 min.")
    if "twr" not in q:
        q["twr"] = 2.0
        assumed.append("Thrust to weight: at least 2 with the full payload.")
    if "avionics_w" not in q:
        q["avionics_w"] = 5.0
        assumed.append("Avionics power: 5 W.")
    q.setdefault("payload_kg", 0.0)
    assumed.append("All the weights are estimates. Put the values of the parts that you buy in the vehicle, and weigh it before the final tune.")
    return q, assumed


def _evaluate(q: dict, rotors: int, cells: int, air: float, pair: dict, pack: dict) -> dict:
    """The figures of motor and propeller pairs with packs. The arrays of pair and pack broadcast: a table, or one row for each combination."""
    diameter, pitch = 0.0254 * pair["diameter_in"], 0.0254 * pair["pitch_in"]
    battery_kg = cells * pack["cell_kg"]
    v_full, v_empty, ohm = cells * pack["v_max"], cells * pack["v_min"], cells * pack["ohm_kg"] / pack["cell_kg"]
    size = TIP_CLEARANCE * diameter / math.sin(math.pi / rotors)
    own = _avionics_pack(q)[1]
    fixed = rotors * (pair["mass_kg"] + pair["prop_kg"]) + battery_kg + q["payload_kg"] + own + electronics_mass(0.0)
    share = electronics_mass(1.0) - electronics_mass(0.0)
    takeoff = np.maximum((fixed + frame_mass(size, rotors, 0.0)) / (1 - share), fixed / (1 - share - 0.12))

    k_t, k_q = _coefficients(diameter, pitch, pair["blades"], air)
    kv, r, i0 = pair["kv"] * 2 * math.pi / 60, physics.DRIVE_RESISTANCE * pair["resistance_ohm"], pair["no_load_current_a"]
    weight = takeoff * G
    omega = np.sqrt(weight / rotors / k_t)
    amps = i0 + kv * k_q * omega**2
    power = rotors * (omega / kv + r * amps) * amps + (0.0 if own else q["avionics_w"])
    hover = 60 * USABLE * pack["ah"] / (0.5 * power * (1 / v_full + 1 / v_empty))

    r_all = r + SPIN_MAX**2 * rotors * ohm  # the sag of the pack at full throttle, seen by one motor
    a, c = r_all * kv * k_q, np.maximum(SPIN_MAX * v_full - r_all * i0, 0.0)
    top = (-1 / kv + np.sqrt(1 / kv**2 + 4 * a * c)) / (2 * a)
    top_amps = i0 + kv * k_q * top**2
    thrust = rotors * k_t * top**2
    ok = (SPIN_MAX * v_full * top_amps <= _load_limit(pair["mass_kg"]) * pair["mass_kg"]) & (rotors * SPIN_MAX * top_amps <= np.minimum(pack["c_max"] * pack["ah"], AMPS_PER_CELL * cells))
    return {"ok": ok, "takeoff_kg": takeoff, "hover_min": hover / HOVER_MARGIN, "twr": thrust / weight, "size_m": size, "prop_in": pair["diameter_in"],
            "thrust": thrust, "top": top, "k_t": k_t, "k_q": k_q, "battery_kg": battery_kg}


def _speed(rotors: int, air: float, pair: dict, f: dict) -> np.ndarray:
    """m/s, the top speed of each combination: export.level_speed for arrays."""
    diameter, pitch = 0.0254 * pair["diameter_in"], 0.0254 * pair["pitch_in"]
    arm, box, weight = 0.5 * f["size_m"], (f["battery_kg"] / 2000 / 3.6) ** (1 / 3), f["takeoff_kg"] * G
    arms = sum(abs(x["position_m"][1]) for x in frame_motors({"class": FRAMES[rotors], "type": 1, "size_m": 2.0}, 0.1, _num, _positive))
    front = 0.08 * arm**2 + 1.2 * box**2 + 0.5 * rotors * (pair["stator_diameter_mm"] / 1000) ** 2 + arms * arm * 0.05 * diameter  # as spec.complete
    v_zero = aero.ZERO_THRUST_ADVANCE * pitch * f["top"] / (2 * math.pi)
    lean_max = np.minimum(math.radians(LEAN_MAX), np.arccos(np.clip(weight / (LEAN_THROTTLE * f["thrust"]), 0.0, 1.0)))

    def holds(v):
        lo, hi = np.zeros_like(weight), lean_max
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            drag = 0.5 * RHO * air * (front + 0.26 * arm**2 * np.sin(mid)) * v**2
            pull = (weight * np.cos(mid) + drag * np.sin(mid)) / rotors
            rotor = _rotor_drag(diameter, air, pitch, pair["blades"], f["k_t"], f["k_q"], pull, v, mid)
            short = weight * np.sin(mid) - drag * np.cos(mid) - rotors * rotor < 0
            lo, hi = np.where(short, mid, lo), np.where(short, hi, mid)
        return (hi < lean_max) & (rotors * pull <= LEAN_THROTTLE * f["thrust"] * np.maximum(1 - v * np.sin(hi) / v_zero, 0.0))

    lo, hi = np.zeros_like(weight), np.full_like(weight, 80.0)
    for _ in range(9):
        mid = 0.5 * (lo + hi)
        good = holds(mid)
        lo, hi = np.where(good, mid, lo), np.where(good, hi, mid)
    return lo


def _coefficients(diameter, pitch, blades, air):
    """k_t and k_q as in physics.propulsion."""
    c_t = physics.CT_COEF * (pitch / diameter) * (blades / 2) ** 0.8
    c_p = c_t**1.5 / (physics.FIGURE_OF_MERIT * math.sqrt(math.pi / 2))
    return c_t * RHO * air * diameter**4 / (2 * math.pi) ** 2, c_p * RHO * air * diameter**5 / (2 * math.pi) ** 3


def _option(q: dict, rotors: int, cells: int, pair: dict, pack: tuple, takeoff: float, minutes: float | None = None) -> dict | None:
    """The specification of a combination and its figures from the full model, or None when it does not meet the requirements there."""
    from . import export

    size = round(TIP_CLEARANCE * 0.0254 * pair["diameter_in"] / math.sin(math.pi / rotors), 3)
    mah, cell_kg, kind = pack
    empty = round(takeoff - q["payload_kg"], 3)
    d = {"name": "design", "frame": {"class": FRAMES[rotors], "type": 1, "size_m": size}, "mass": {"min_kg": empty, "max_kg": round(empty + q["payload_kg"], 3)},
         "battery": {"cells": cells, "chemistry": kind, "capacity_mah": mah, "mass_kg": round(cells * cell_kg, 3), "avionics_w": q["avionics_w"]},
         "motor": {"kv": pair["kv"], "mass_kg": round(pair["mass_kg"], 4)} | {k: pair[k] for k in ("stator_diameter_mm", "stator_height_mm")},
         "prop": {"diameter_in": pair["diameter_in"], "pitch_in": pair["pitch_in"], "blades": int(pair["blades"]), "mass_kg": round(pair["prop_kg"], 4)}}
    energy, own_kg = _avionics_pack(q, minutes)
    if energy:
        d["battery"]["avionics_wh"] = round(energy, 1)
    if site := {k: q[k] for k in ("altitude_m", "temperature_c") if k in q}:
        d["site"] = site
    try:
        air = physics.at_site(physics.analyze(parse_spec(d)))
    except SpecError:
        return None
    if energy and minutes is None:  # the avionics battery must not be empty before the flight battery
        minutes = 1.05 * physics.hover_minutes(air, air.min)
        return _option(q, rotors, cells, pair, pack, takeoff + (_avionics_pack(q, minutes)[1] - own_kg) / 0.85, minutes)
    case = air.max
    ends = physics.pack_ends(air, case)
    hover = physics.hover_minutes(air, case, ends)
    speed = export.level_speed(air, case, min(LEAN_MAX, export.lean_limit(case)))
    if hover < 0.98 * HOVER_MARGIN * q.get("hover_min", 0.0) or ends.twr_full < 0.98 * q["twr"] or speed < 0.98 * q.get("speed_ms", 0.0):
        return None
    lean = math.degrees(export.level_trim(air, case, min(speed, q.get("speed_ms", speed)))[0])
    d["esc"] = {"current_a": next((a for a in ESC_SIZES if a >= 1.1 * ends.motor_current_max), math.ceil(1.1 * ends.motor_current_max))}
    d["battery"]["c_rating"] = math.ceil(1000 * ends.full_current / mah)
    masses = [("Motors", rotors * pair["mass_kg"]), ("Propellers", rotors * pair["prop_kg"]), ("Battery", cells * cell_kg), ("Avionics battery", own_kg),
              ("Payload", q["payload_kg"]), ("Electronics and wires", float(electronics_mass(takeoff)))]
    masses.append(("Frame", takeoff - sum(kg for _, kg in masses)))
    return {"spec": d, "rotors": rotors, "takeoff_kg": round(takeoff, 3), "hover_min": hover / HOVER_MARGIN, "twr": ends.twr_full, "speed_ms": speed, "lean_deg": lean,
            "size_m": size, "hover_throttle": case.learned_hover, "masses": [{"part": name, "kg": round(float(kg), 4)} for name, kg in masses if kg]}


def design(requirements: dict) -> dict:
    """Search for the best vehicles. "options": the best ones for the goal, each with its specification. "blocked": when there is none, the
    requirements that alone prevent it, with the best value that the others allow. "assumed": what the search assumed."""
    q, assumed = _parse(requirements)
    site = {k: q[k] for k in ("altitude_m", "temperature_c") if k in q}
    air = _parse_site({"site": site}, True)["site_density"] if site else 1.0
    grid, sizes = _grid()
    columns = {"ah": [mah / 1000 for mah, _, _ in sizes], "cell_kg": [kg for _, kg, _ in sizes], "c_max": [PACKS[kind] for *_, kind in sizes]}
    columns |= {name: [CHEMISTRIES[kind][n] for *_, kind in sizes] for n, name in enumerate(("v_max", "v_min", "ohm_kg"))}
    packs = {k: np.array(x) for k, x in columns.items()}
    if "chemistry" in q:
        packs["c_max"] = np.where([kind == q["chemistry"] for *_, kind in sizes], packs["c_max"], 0.0)
    goal, sign = GOALS[q["goal"]], dict.fromkeys(AT_LEAST, 1.0) | dict.fromkeys(AT_MOST, -1.0)
    asked = [k for k in sign if k in q and k != "speed_ms"]

    def search(skip=None):
        """The combinations that meet all the requirements but "skip" and the speed (slow to compute): rows of (order, takeoff, rotors, cells, pair,
        pack), the best first. The order is that of the goal, or of the skipped requirement."""
        key, rows = skip or goal, [np.empty((0, 6))]
        for rotors in [q["rotors"]] if "rotors" in q else FRAMES:
            for cells in [q["cells"]] if "cells" in q else CELLS:
                use = np.nonzero(grid["rated_cells"] >= cells)[0]
                for limit in {"size_m", "prop_in"} & {*asked} - {skip}:
                    edge = q[limit] if limit == "prop_in" else q[limit] * math.sin(math.pi / rotors) / TIP_CLEARANCE / 0.0254
                    use = use[grid["diameter_in"][use] <= edge]
                f = _evaluate(q, rotors, cells, air, {k: x[use, None] for k, x in grid.items()}, packs)
                meets = f["ok"]
                for k in asked:
                    if k != skip:
                        meets = meets & (sign[k] * f[k] >= sign[k] * q[k])
                i, j = np.nonzero(meets)
                order, takeoff = np.broadcast_to(-sign[key] * f[key], meets.shape)[i, j], f["takeoff_kg"][i, j]
                n = np.lexsort((takeoff, order))[:20000]
                rows.append(np.column_stack([order[n], takeoff[n], np.full(len(n), rotors), np.full(len(n), cells), use[i[n]], j[n]]))
        rows = np.concatenate(rows)
        return rows[np.lexsort((rows[:, 1], rows[:, 0]))]

    def fast(rows):
        """Those rows that have the speed, in their order."""
        for k in range(0, min(len(rows), 40000), 4000):
            part = rows[k:k + 4000]
            if "speed_ms" in q:
                part = part[_speeds(part) >= q["speed_ms"]]
            yield from part

    def _speeds(rows):
        out = np.zeros(len(rows))
        for rotors, cells in {(int(r), int(c)) for r, c in rows[:, 2:4]}:
            at = (rows[:, 2] == rotors) & (rows[:, 3] == cells)
            pair = {k: x[rows[at, 4].astype(int)] for k, x in grid.items()}
            out[at] = _speed(rotors, air, pair, _evaluate(q, rotors, cells, air, pair, {k: x[rows[at, 5].astype(int)] for k, x in packs.items()}))
        return out

    options, seen, tried, rows = [], set(), 0, search()
    for _, takeoff, rotors, cells, i, j in fast(rows):
        pair = {k: float(x[int(i)]) for k, x in grid.items()}
        key = (int(rotors), pair["diameter_in"])  # each option has another propeller or rotor count
        if key in seen:
            continue
        tried += 1
        if option := _option(q, int(rotors), int(cells), pair, sizes[int(j)], float(takeoff)):
            seen.add(key)
            options.append(option)
        if len(options) == OPTIONS or tried == 60:
            break
    blocked = []
    if not options:
        for k in asked:
            if (row := next(fast(search(k)), None)) is not None:
                blocked.append({"key": k, "asked": q[k], "best": round(float(-sign[k] * row[0]), 2)})
        if "speed_ms" in q and len(rows):
            some = rows[np.linspace(0, len(rows) - 1, 20000).astype(int)]
            blocked.append({"key": "speed_ms", "asked": q["speed_ms"], "best": round(float(_speeds(some).max()), 1)})
    return {"options": options, "blocked": blocked, "assumed": assumed}
