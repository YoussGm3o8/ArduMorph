"""Requirements in, vehicle out: the multirotor, in numbers, that meets a set of requirements best. design_plane.py is the same for a plane.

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
EMPTY_LEAN = 30.0  # deg, the default lean limit of the firmware: the vehicle holds altitude at this lean to the end of the pack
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
BLOCK = 400  # motor and propeller pairs in one step of the search: small arrays stay in the cache of the processor
VEHICLES = ("multirotor", "plane")
GOALS = {"light": "takeoff_kg", "time": "hover_min", "small": "size_m"}
# requirement: (smallest, largest) value. The names are those of the command line and of the MCP server
LIMITS = {"hover_min": (1, 600), "payload_kg": (0, 100), "speed_ms": (1, 60), "takeoff_kg": (0.05, 200), "size_m": (0.05, 5), "prop_in": (1, 60),
          "twr": (1.2, 10), "avionics_w": (0, 5000), "cells": (1, 14), "rotors": (4, 8), "altitude_m": (-400, 6000), "temperature_c": (-50, 60)}
AT_LEAST, AT_MOST = ("hover_min", "twr", "speed_ms"), ("takeoff_kg", "size_m", "prop_in")
NEAREST = ("cells", "rotors", "cruise_ms")  # the nearest value is the best change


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


def _stators(catalog: list) -> list[tuple]:
    """The stator sizes (mm) of the motor catalog."""
    return sorted({(round(m["stator_diameter_mm"]), round(m["stator_height_mm"])) for m in catalog})


def _sold_kvs(catalog: list, w: float, h: float, step: float) -> tuple[float, list]:
    """The mass (kg) of a motor with this stator, and the (KV, largest cell count) that are sold near it, with this step of ln(KV)."""
    kg = motor_mass(w, h)
    near = [m for m in catalog if "mass_kg" in m and abs(m["mass_kg"] / kg - 1) <= 0.3 and abs(m["stator_diameter_mm"] / w - 1) <= 0.2]
    kvs = [m["kv"] for m in near] or [1.0]
    steps = np.geomspace(min(kvs), max(kvs), max(round(math.log(max(kvs) / min(kvs)) / step), 1) + 1)
    rated = [(kv, max((m.get("cells_max", 6) for m in near if abs(m["kv"] / kv - 1) <= 0.2), default=0)) for kv in sorted({_round_kv(kv) for kv in steps})]
    return kg, [(kv, cells) for kv, cells in rated if cells]


def _columns(pairs: list) -> dict[str, np.ndarray]:
    """Arrays of the motor and propeller pairs, with the estimates of the motor."""
    names = ("stator_diameter_mm", "stator_height_mm", "kv", "mass_kg", "diameter_in", "pitch_in", "blades", "prop_kg", "rated_cells")
    pair = dict(zip(names, np.array(pairs, dtype=float).T))
    _, pair["resistance_ohm"], pair["no_load_current_a"] = motor_estimates(pair["stator_diameter_mm"], pair["stator_height_mm"], pair["kv"])
    return pair


@functools.cache
def _grid():
    """Arrays of the motor and propeller pairs, and of the packs without their cell count."""
    from .app import motors

    catalog, pairs = motors(), []
    for w, h in _stators(catalog):
        kg, kvs = _sold_kvs(catalog, w, h, 0.16)
        for kv, rated in kvs:
            for d in DIAMETERS:
                if 5.0 <= 25.4 * d / w <= 13.0:
                    kinds = ((0.5, 3), (0.65, 3), (0.8, 3), (0.6, 2)) if d < 8 else ((0.45, 2), (0.55, 2), (0.5, 3)) if d <= 10 else ((0.33, 2), (0.4, 2), (0.5, 2))
                    for ratio, blades in kinds:
                        pairs.append((w, h, kv, kg, d, round(d * ratio, 1) if d < 8 else round(2 * d * ratio) / 2, blades, prop_mass(d, blades), rated))
    packs = [(mah, mah / 1000 / CHEMISTRIES[kind][3], kind) for kind in PACKS for mah in CAPACITIES[kind]]
    return _columns(pairs), packs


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


def _avionics_pack(q: dict, minutes) -> tuple:
    """(Wh, kg) of the separate LiPo pack that gives the avionics power for a time, with the usable share of a flight pack."""
    energy = q["avionics_w"] * minutes / 60 / USABLE
    return energy, energy / (CHEMISTRIES["lipo"][3] * 3.7) + 0.02


def _checked(d: dict, limits: dict, goals: dict, flags: tuple = ()) -> dict:
    """The numbers in their limits, the goal and the battery type of the requirements."""
    unknown = set(d) - {*limits, "goal", "chemistry", *flags}
    if unknown:
        raise SpecError(f"unknown requirement {', '.join(sorted(unknown))}; use {', '.join((*limits, 'chemistry', *flags, 'goal'))}")
    q = {k: _num(d, k, "requirements", integer=k in ("cells", "rotors")) for k in limits if d.get(k) is not None}
    for k, x in q.items():
        if not limits[k][0] <= x <= limits[k][1]:
            raise SpecError(f"requirement {k} must be from {limits[k][0]:g} to {limits[k][1]:g}, got {x:g}")
    q["goal"] = d.get("goal") or "light"
    if q["goal"] not in goals:
        raise SpecError(f"requirement goal must be one of {', '.join(goals)}")
    if d.get("chemistry"):
        q["chemistry"] = d["chemistry"]
        if q["chemistry"] not in PACKS:
            raise SpecError(f"requirement chemistry must be one of {', '.join(PACKS)}")
    return q


def _parse(d: dict) -> tuple[dict, list]:
    """The requirements with their defaults, and the list of what the search assumed."""
    q = _checked(d, LIMITS, GOALS, ("avionics_separate",))
    if q.get("rotors", 4) not in FRAMES:
        raise SpecError("requirement rotors must be 4, 6 or 8")
    q["avionics_separate"] = d.get("avionics_separate") is True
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
    assumed.append(f"At the end of the pack, the vehicle still holds altitude with a lean of {EMPTY_LEAN:.0f} deg.")
    assumed.append("All the weights are estimates. Put the values of the parts that you buy in the vehicle, and weigh it before the final tune.")
    return q, assumed


def _evaluate(q: dict, rotors: int, cells: int, air: float, pair: dict, pack: dict) -> dict:
    """The figures of motor and propeller pairs with packs. The arrays of pair and pack broadcast: a table, or one row for each combination."""
    diameter, pitch = 0.0254 * pair["diameter_in"], 0.0254 * pair["pitch_in"]
    battery_kg = cells * pack["cell_kg"]
    v_full, v_empty, ohm = cells * pack["v_max"], cells * pack["v_min"], cells * pack["ohm_kg"] / pack["cell_kg"]
    size = TIP_CLEARANCE * diameter / math.sin(math.pi / rotors)
    kv, r, i0 = pair["kv"] * 2 * math.pi / 60, physics.DRIVE_RESISTANCE * pair["resistance_ohm"], pair["no_load_current_a"]
    k_t, k_q = _coefficients(diameter, pitch, pair["blades"], air)
    fixed = rotors * (pair["mass_kg"] + pair["prop_kg"]) + battery_kg + q["payload_kg"] + electronics_mass(0.0)
    share = electronics_mass(1.0) - electronics_mass(0.0)
    own = q["avionics_separate"] and q["avionics_w"] > 0
    shared = 0.0 if own else q["avionics_w"]

    def weigh(extra):
        return np.maximum((fixed + extra + frame_mass(size, rotors, 0.0)) / (1 - share), (fixed + extra) / (1 - share - 0.12))

    def hover(mass):
        """(power in W, minutes) in hover."""
        omega = np.sqrt(mass * G / rotors / k_t)
        amps = i0 + kv * k_q * omega**2
        power = rotors * (omega / kv + r * amps) * amps + shared
        return power, 60 * USABLE * pack["ah"] / (0.5 * power * (1 / v_full + 1 / v_empty))

    own_min, takeoff = 0.0, weigh(0.0)
    for _ in range(5 if own else 0):  # the separate pack lasts 5 % longer than the longest hover, which is without payload
        own_min = 1.05 * hover(takeoff - q["payload_kg"])[1]
        takeoff = weigh(_avionics_pack(q, own_min)[1])
    power, minutes = hover(takeoff)

    def full_throttle(volts, ohms):
        """(rad/s, A) of a motor at an open voltage."""
        a, c = (r + SPIN_MAX**2 * rotors * ohms) * kv * k_q, np.maximum(SPIN_MAX * volts - (r + SPIN_MAX**2 * rotors * ohms) * i0, 0.0)
        top = (-1 / kv + np.sqrt(1 / kv**2 + 4 * a * c)) / (2 * a)
        return top, i0 + kv * k_q * top**2

    top, amps = full_throttle(v_full - ohm * shared / v_full, ohm)
    end = full_throttle(v_empty + ohm * (power - shared) / v_empty, ohm)[0]  # v_empty is the voltage in hover
    free = full_throttle(v_full, 0.0)[0]  # export.level_speed does not include the sag
    lift = rotors * k_t / (takeoff * G)
    ok = ((SPIN_MAX * v_full * amps <= _load_limit(pair["mass_kg"]) * pair["mass_kg"]) & (lift * end**2 >= 1 / (LEAN_THROTTLE * math.cos(math.radians(EMPTY_LEAN))))
          & (rotors * SPIN_MAX * amps + shared / v_full <= np.minimum(pack["c_max"] * pack["ah"], AMPS_PER_CELL * cells)))
    return {"ok": ok, "takeoff_kg": takeoff, "hover_min": minutes / HOVER_MARGIN, "twr": lift * top**2, "twr_empty": lift * end**2, "size_m": size,
            "prop_in": pair["diameter_in"], "own_min": own_min, "free": free, "k_t": k_t, "k_q": k_q, "battery_kg": battery_kg}


def _has_speed(rotors: int, air: float, pair: dict, f: dict, v: float) -> np.ndarray:
    """True for each combination that flies level at v m/s: export.level_speed for arrays."""
    diameter, pitch = 0.0254 * pair["diameter_in"], 0.0254 * pair["pitch_in"]
    arm, box, weight = 0.5 * f["size_m"], (f["battery_kg"] / 2000 / 3.6) ** (1 / 3), f["takeoff_kg"] * G
    arms = sum(abs(x["position_m"][1]) for x in frame_motors({"class": FRAMES[rotors], "type": 1, "size_m": 2.0}, 0.1, _num, _positive))
    front = 0.08 * arm**2 + 1.2 * box**2 + 0.5 * rotors * (pair["stator_diameter_mm"] / 1000) ** 2 + arms * arm * 0.05 * diameter  # as spec.complete
    full = rotors * f["k_t"] * f["free"]**2
    v_zero = aero.ZERO_THRUST_ADVANCE * pitch * f["free"] / SPIN_MAX / (2 * math.pi)
    lean_max = np.minimum(math.radians(LEAN_MAX), np.arccos(np.clip(weight / (LEAN_THROTTLE * full), 0.0, 1.0)))
    lo, hi = np.zeros_like(weight), lean_max
    for _ in range(12):
        mid = 0.5 * (lo + hi)
        drag = 0.5 * RHO * air * (front + 0.26 * arm**2 * np.sin(mid)) * v**2
        pull = (weight * np.cos(mid) + drag * np.sin(mid)) / rotors
        rotor = _rotor_drag(diameter, air, pitch, pair["blades"], f["k_t"], f["k_q"], pull, v, mid)
        short = weight * np.sin(mid) - drag * np.cos(mid) - rotors * rotor < 0
        lo, hi = np.where(short, mid, lo), np.where(short, hi, mid)
    return (hi < lean_max) & (rotors * pull <= LEAN_THROTTLE * full * np.maximum(1 - v * np.sin(hi) / v_zero, 0.0))


def _coefficients(diameter, pitch, blades, air):
    """k_t and k_q as in physics.propulsion."""
    c_t = physics.CT_COEF * (pitch / diameter) * (blades / 2) ** 0.8
    c_p = c_t**1.5 / (physics.FIGURE_OF_MERIT * math.sqrt(math.pi / 2))
    return c_t * RHO * air * diameter**4 / (2 * math.pi) ** 2, c_p * RHO * air * diameter**5 / (2 * math.pi) ** 3


def _option(q: dict, air: float, rotors: int, cells: int, i: int, j: int) -> dict | None:
    """The specification of a combination and its figures from the full model, or None when it does not meet the requirements there."""
    from . import export

    grid, sizes = _grid()
    pair, (mah, cell_kg, kind) = {k: float(x[i]) for k, x in grid.items()}, sizes[j]
    f = _evaluate(q, rotors, cells, air, pair, {k: x[j] for k, x in _packs().items()})
    takeoff, own_wh, own_kg = float(f["takeoff_kg"]), 0.0, 0.0
    size, empty = round(f["size_m"], 3), round(takeoff - q["payload_kg"], 3)
    d = {"name": "design", "frame": {"class": FRAMES[rotors], "type": 1, "size_m": size}, "mass": {"min_kg": empty, "max_kg": round(empty + q["payload_kg"], 3)},
         "battery": {"cells": cells, "chemistry": kind, "capacity_mah": mah, "mass_kg": round(cells * cell_kg, 3), "avionics_w": q["avionics_w"]},
         "motor": {"kv": pair["kv"], "mass_kg": round(pair["mass_kg"], 4)} | {k: pair[k] for k in ("stator_diameter_mm", "stator_height_mm")},
         "prop": {"diameter_in": pair["diameter_in"], "pitch_in": pair["pitch_in"], "blades": int(pair["blades"]), "mass_kg": round(pair["prop_kg"], 4)}}
    if f["own_min"]:
        own_wh, own_kg = (float(x) for x in _avionics_pack(q, f["own_min"]))
        d["battery"]["avionics_wh"] = math.ceil(10 * own_wh) / 10
    if site := {k: q[k] for k in ("altitude_m", "temperature_c") if k in q}:
        d["site"] = site
    try:
        vehicle = physics.at_site(physics.analyze(parse_spec(d)))
    except SpecError:
        return None
    case = vehicle.max
    ends = physics.pack_ends(vehicle, case)
    hover = physics.hover_minutes(vehicle, case, ends)
    speed = export.level_speed(vehicle, case, min(LEAN_MAX, export.lean_limit(case)))
    if (hover < 0.98 * HOVER_MARGIN * q.get("hover_min", 0.0) or ends.twr_full < 0.98 * q["twr"] or speed < 0.98 * q.get("speed_ms", 0.0) or ends.lean_empty < EMPTY_LEAN
            or own_wh and f["own_min"] < physics.hover_minutes(vehicle, vehicle.min)):
        return None
    lean = math.degrees(export.level_trim(vehicle, case, min(speed, q.get("speed_ms", speed)))[0])
    d["esc"] = {"current_a": next((a for a in ESC_SIZES if a >= 1.1 * ends.motor_current_max), math.ceil(1.1 * ends.motor_current_max))}
    d["battery"]["c_rating"] = math.ceil(1000 * ends.full_current / mah)
    masses = [("Motors", rotors * pair["mass_kg"]), ("Propellers", rotors * pair["prop_kg"]), ("Battery", cells * cell_kg), ("Avionics battery", own_kg),
              ("Payload", q["payload_kg"]), ("Electronics and wires", float(electronics_mass(takeoff)))]
    masses.append(("Frame", takeoff - sum(kg for _, kg in masses)))
    return {"spec": d, "rotors": rotors, "takeoff_kg": round(takeoff, 3), "hover_min": hover / HOVER_MARGIN, "twr": ends.twr_full, "speed_ms": speed, "lean_deg": lean,
            "size_m": size, "hover_throttle": case.learned_hover, "masses": [{"part": name, "kg": round(float(kg), 4)} for name, kg in masses if kg]}


@functools.cache
def _packs() -> dict:
    """The columns of the packs of _grid."""
    kinds = [kind for *_, kind in _grid()[1]]
    columns = {"ah": [mah / 1000 for mah, *_ in _grid()[1]], "cell_kg": [kg for _, kg, _ in _grid()[1]], "c_max": [PACKS[k] for k in kinds]}
    return {k: np.array(x) for k, x in (columns | {name: [CHEMISTRIES[k][n] for k in kinds] for n, name in enumerate(("v_max", "v_min", "ohm_kg"))}).items()}


def _search(q: dict, air: float, near: bool = False) -> dict[str, np.ndarray]:
    """Columns of all the combinations that meet the requirements. "near": also those that miss exactly one; "miss" is the name of that one."""
    grid, sizes = _grid()
    kinds, out = np.array([kind for *_, kind in sizes]), []
    for rotors in FRAMES if near else [q.get("rotors")] if "rotors" in q else FRAMES:
        for cells in CELLS if near else [q.get("cells")] if "cells" in q else CELLS:
            use = np.nonzero(grid["rated_cells"] >= cells)[0]
            if not near:  # these two do not need the figures
                edge = min(q.get("prop_in", math.inf), q.get("size_m", math.inf) * math.sin(math.pi / rotors) / TIP_CLEARANCE / 0.0254)
                use = use[grid["diameter_in"][use] <= edge]
            for part in (use[n:n + BLOCK] for n in range(0, max(len(use), 1), BLOCK)):
                f = _evaluate(q, rotors, cells, air, {k: x[part, None] for k, x in grid.items()}, _packs())
                misses = {k: f[k] < q[k] for k in ("hover_min", "twr") if k in q} | {k: f[k] > q[k] for k in AT_MOST if k in q}
                misses |= {k: np.array(x != q[k]) for k, x in (("cells", cells), ("rotors", rotors), ("chemistry", kinds)) if k in q}
                count = sum((x.astype(np.int8) for x in misses.values()), np.zeros(f["ok"].shape, np.int8))
                i, j = np.nonzero(f["ok"] & (count <= near))
                miss = np.full(len(i), "", dtype="U10")
                for k, x in misses.items():
                    miss[np.broadcast_to(x, count.shape)[i, j]] = k
                rows = {k: np.broadcast_to(f[k], count.shape)[i, j] for k in ("takeoff_kg", "hover_min", "twr", "size_m", "prop_in")}
                rows |= {"rotors": np.full(len(i), rotors), "cells": np.full(len(i), cells), "i": part[i], "j": j, "miss": miss}
                if "speed_ms" in q and len(i):
                    slow = ~_fast(q, air, rows, q["speed_ms"])
                    keep = ~slow | (near & (miss == ""))
                    miss[slow & keep] = "speed_ms"
                    rows = {k: x[keep] for k, x in rows.items()}
                out.append(rows)
    return {k: np.concatenate([rows[k] for rows in out]) for k in out[0]}


def _figures(q: dict, air: float, rows: dict):
    """(row numbers, rotors, pairs, figures) of the rows, in parts with one rotor and cell count."""
    kind = 100 * rows["rotors"] + rows["cells"]
    for group in np.unique(kind):
        every = np.nonzero(kind == group)[0]
        for at in (every[n:n + 50 * BLOCK] for n in range(0, len(every), 50 * BLOCK)):
            rotors, cells = divmod(int(group), 100)
            pair = {k: x[rows["i"][at]] for k, x in _grid()[0].items()}
            yield at, rotors, pair, _evaluate(q, rotors, cells, air, pair, {k: x[rows["j"][at]] for k, x in _packs().items()})


def _fast(q: dict, air: float, rows: dict, v: float) -> np.ndarray:
    out = np.zeros(len(rows["i"]), dtype=bool)
    for at, rotors, pair, f in _figures(q, air, rows):
        out[at] = _has_speed(rotors, air, pair, f, v)
    return out


def _carries(q: dict, air: float, rows: dict, payload: float) -> np.ndarray:
    """True for the rows that also meet the requirements with this payload."""
    q, out = {**q, "payload_kg": payload}, np.zeros(len(rows["i"]), dtype=bool)
    for at, rotors, pair, f in _figures(q, air, rows):
        good = f["ok"] & (f["twr"] >= q["twr"]) & (f["hover_min"] >= q.get("hover_min", 0.0)) & (f["takeoff_kg"] <= q.get("takeoff_kg", math.inf))
        out[at] = good & _has_speed(rotors, air, pair, f, q["speed_ms"]) if "speed_ms" in q else good
    return out


def _best(rows: dict, test, high: float) -> tuple[dict, float]:
    """The largest value below "high" that some rows pass, and those rows."""
    low, keep = 0.0, rows
    for _ in range(9):
        mid = 0.5 * (low + high)
        good = test(keep, mid)
        if good.any():
            low, keep = mid, {k: x[good] for k, x in keep.items()}
        else:
            high = mid
    return keep, low


def _round(x: float, up: bool) -> float:
    """Three digits, to the side that is easier to meet."""
    step = 10.0 ** (math.floor(math.log10(x)) - 2)
    return float(f"{(math.ceil if up else math.floor)(round(x / step, 6)) * step:.6g}")


def _changes(q: dict, near: dict, limits: dict, at_most: tuple, largest: dict, kind, option) -> list[dict]:
    """The requirements that alone prevent a design, each with a value that gives one in the full model. near: the rows that miss one requirement.
    largest: for some requirements, a function of the rows that gives the rows and the value. kind: pack -> chemistry. option: (requirements, row) -> a design or None."""
    found = []
    for k in [k for k in (*limits, "chemistry") if q.get(k)]:
        rows, value = {name: x[near["miss"] == k] for name, x in near.items()}, 0.0
        if k in largest:
            rows, value = largest[k](rows)
        elif k not in rows and k != "chemistry":
            continue  # no row can miss it: the power of the avionics, the site
        order = abs(rows[k] - q[k]) if k in NEAREST else rows[k] * (1 if k in at_most else -1) if k in rows else rows["takeoff_kg"]
        for n in np.lexsort((rows["takeoff_kg"], order))[:25]:
            row = {name: x[n].item() for name, x in rows.items()}
            best = kind(row) if k == "chemistry" else row.get(k, value)
            if k not in ("cells", "rotors", "chemistry"):
                best = _round(max(best, 1e-3), k in at_most or k in NEAREST)
            if (k == "chemistry" or limits[k][0] <= best <= limits[k][1]) and option({**q, k: best}, row):
                found.append({"key": k, "asked": q[k], "best": best})
                break
    return found


def _blocked(q: dict, air: float) -> list[dict]:
    largest = {"payload_kg": lambda _: _best(_search({**q, "payload_kg": 0.0}, air), lambda some, x: _carries(q, air, some, x), q["payload_kg"]),
               "speed_ms": lambda rows: _best(rows, lambda some, x: _fast(q, air, some, x), q["speed_ms"])}
    return _changes(q, _search(q, air, near=True), LIMITS, AT_MOST, largest, lambda row: _grid()[1][row["j"]][2],
                    lambda changed, row: _option(changed, air, row["rotors"], row["cells"], row["i"], row["j"]))


def design(requirements: dict) -> dict:
    """Search for the best vehicles. "vehicle": multirotor (default) or plane (design_plane.py). "options": the best ones for the goal, each with its specification. "blocked": when there is none, the
    requirements that alone prevent it, each with a value that gives a design. "assumed": what the search assumed."""
    vehicle, requirements = requirements.get("vehicle") or "multirotor", {k: x for k, x in requirements.items() if k != "vehicle"}
    if vehicle not in VEHICLES:
        raise SpecError(f"requirement vehicle must be one of {', '.join(VEHICLES)}")
    if vehicle == "plane":
        from .design_plane import design

        return design(requirements)
    q, assumed = _parse(requirements)
    site = {k: q[k] for k in ("altitude_m", "temperature_c") if k in q}
    air = _parse_site({"site": site}, True)["site_density"] if site else 1.0
    goal, rows = GOALS[q["goal"]], _search(q, air)
    options, seen, tried = [], set(), 0
    for n in np.lexsort((rows["takeoff_kg"], rows[goal] * (-1 if goal in AT_LEAST else 1))):
        key = (int(rows["rotors"][n]), float(rows["prop_in"][n]))  # each option has another propeller or rotor count
        if key in seen:
            continue
        tried += 1
        if option := _option(q, air, *(int(rows[k][n]) for k in ("rotors", "cells", "i", "j"))):
            seen.add(key)
            options.append(option)
        if len(options) == OPTIONS or tried == 60:
            break
    return {"options": options, "blocked": [] if options else _blocked(q, air), "assumed": assumed}
