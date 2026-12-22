"""Read a STEP file of a whole multirotor: motor positions, propellers, drag area, and the shape for Gazebo.

cascadio (extra "cad") makes triangles from the STEP file. The propellers are the parts with a propeller name. A STEP file has no
reliable masses, motor data or propeller pitch: the user gives them.
"""

import copy
import functools
import hashlib
import json
import math
import re
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .spec import SpecError, _num, _positive, frame_motors

PROPELLER = re.compile(r"(prop(?!uls)|rotor|airscrew)(?!.*(guard|duct|mount|nut|adapt|hold|shaft|cover|spinner|protect|motor))", re.I)
FRAMES = ((1, 1), (1, 0), (2, 1), (2, 0), (3, 1), (3, 0), (4, 1), (4, 0), (5, 10), (12, 1), (12, 0), (7, 0))  # class and type, in the order of preference
FIT = 0.04  # largest distance of a motor from its place in a standard frame / arm length
DRAG_LEAN = math.radians(20)  # the drag area is the silhouette of the body with this lean: a multirotor flies fast with a lean
COLOURS = 6  # most colours of the body in Gazebo


@dataclass
class Part:
    name: str
    path: tuple  # the names of the assemblies around it, from the outside
    points: np.ndarray  # corners of the triangles (n, 3, 3), m
    colour: tuple

    @property
    def low(self):
        return self.points.min((0, 1))

    @property
    def high(self):
        return self.points.max((0, 1))


@dataclass
class Rotor:
    position: np.ndarray  # FLU, m
    axis: np.ndarray
    diameter: float
    blades: int
    points: np.ndarray


@dataclass
class Geometry:
    """The vehicle in the axes of Gazebo (x forward, y left, z up). The origin is the centre of the (upper) propellers."""

    rotors: list
    body: list  # parts without the propellers
    frame: dict | None  # the [frame] table, or None: no standard frame fits
    motors: list  # the [[motors]] tables
    prop_in: float
    blades: int
    drag_area: float
    front_deg: float  # the nose, from the CAD axis, counterclockwise from above
    lowest: float
    notes: list = field(default_factory=list)


def _triangles(path: Path) -> bytes:
    """The GLB of a STEP file. It takes seconds to minutes, so the temporary folder keeps it."""
    try:
        import cascadio
    except ImportError:
        raise SpecError("the STEP import needs the extra cad: run uv sync --extra cad") from None
    stat = path.stat()
    key = hashlib.sha256(f"{path.resolve()} {stat.st_size} {stat.st_mtime_ns} {cascadio.__file__}".encode()).hexdigest()[:16]
    out = Path(tempfile.gettempdir()) / f"ardumorph_{key}.glb"
    if not out.is_file():
        with open(path, "rb") as f:
            if b"ISO-10303-21" not in f.read(4096):
                raise SpecError(f"{path.name} is not a STEP file")
        made = out.with_suffix(".part.glb")
        made.unlink(missing_ok=True)
        try:
            cascadio.step_to_glb(str(path), str(made), tol_linear=0.5, tol_angular=0.6)
        except Exception as error:
            raise SpecError(f"{path.name} cannot be read: {error}") from error
        if not made.is_file():
            raise SpecError(f"{path.name} has no shapes that can be read")
        made.replace(out)
    return out.read_bytes()


@functools.lru_cache(maxsize=2)
def _parts(path: Path, stamp: int) -> tuple:
    data = _triangles(path)
    size = int.from_bytes(data[12:16], "little")
    doc, blob = json.loads(data[20:20 + size]), memoryview(data)[28 + size:]

    def array(i):
        a = doc["accessors"][i]
        v = doc["bufferViews"][a["bufferView"]]
        kind, width = {5126: "<f4", 5125: "<u4", 5123: "<u2", 5121: "u1"}[a["componentType"]], {"SCALAR": 1, "VEC3": 3}[a["type"]]
        start, step = v.get("byteOffset", 0) + a.get("byteOffset", 0), v.get("byteStride", 0)
        item = np.dtype((kind, (width,)))
        return np.ndarray((a["count"],), item, blob, start, (step or item.itemsize,)).reshape(-1, width)

    out = []

    def walk(i, above, names):
        node = doc["nodes"][i]
        here = np.eye(4)
        if "matrix" in node:
            here = np.array(node["matrix"], float).reshape(4, 4).T
        else:
            x, y, z, w = node.get("rotation", (0, 0, 0, 1))
            turn = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                             [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                             [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
            here[:3, :3], here[:3, 3] = turn * np.array(node.get("scale", (1, 1, 1))), node.get("translation", (0, 0, 0))
        at, name = above @ here, node.get("name", "")
        if "mesh" in node:
            mesh = doc["meshes"][node["mesh"]]
            for p in mesh["primitives"]:
                if p.get("mode", 4) != 4:
                    continue
                points = array(p["attributes"]["POSITION"]).astype(float) @ at[:3, :3].T + at[:3, 3]
                faces = array(p["indices"]).reshape(-1, 3).astype(int) if "indices" in p else np.arange(len(points)).reshape(-1, 3)
                look = doc["materials"][p["material"]].get("pbrMetallicRoughness", {}) if "material" in p else {}
                if len(faces):
                    out.append(Part(name or mesh.get("name", ""), names, points[faces], tuple(look.get("baseColorFactor", (0.6, 0.6, 0.6, 1))[:3])))
        for child in node.get("children", ()):
            walk(child, at, (*names, name))

    for root in doc["scenes"][doc.get("scene", 0)]["nodes"]:
        walk(root, np.eye(4), ())
    if not out:
        raise SpecError(f"{path.name} has no solid parts")
    return tuple(out)


def parts(path) -> tuple:
    """All the parts of the STEP file."""
    path = Path(path).expanduser()
    if not path.is_file():
        raise SpecError(f"no file {path}")
    return _parts(path, path.stat().st_mtime_ns)


def _find_propellers(found: tuple, wanted: str | None) -> list:
    """The indices of the parts of each propeller. A propeller can have more than one part (blades and hub)."""
    if wanted and re.fullmatch(r"[\d,\s]+", wanted):
        chosen = [int(x) - 1 for x in re.findall(r"\d+", wanted)]
        if any(not 0 <= i < len(found) for i in chosen):
            raise SpecError(f"the part numbers of the propellers must be from 1 to {len(found)}")
    else:
        match = (lambda name: wanted.lower() in name.lower()) if wanted else PROPELLER.search
        chosen = [i for i, p in enumerate(found) if match(p.name) or (p.path and match(p.path[-1]) and not re.search("motor|mount|screw|bolt", p.name, re.I))]
    if not chosen:
        big = sorted(range(len(found)), key=lambda i: -np.linalg.norm(found[i].high - found[i].low))[:25]
        raise SpecError(f"no part has {repr(wanted) if wanted else 'a propeller'} in its name. Name the propellers \"propeller\" in the CAD program, or give the "
                        "numbers of the propeller parts. The largest parts: " + ", ".join(f"{i + 1} {found[i].name}" for i in big))
    groups = [([i], found[i].low, found[i].high) for i in chosen]
    k = 0
    while k < len(groups):  # join the parts whose boxes overlap: the blades and the hub of one propeller
        own, low, high = groups[k]
        other = next((j for j in range(len(groups)) if j != k and (low <= groups[j][2]).all() and (groups[j][1] <= high).all()), None)
        if other is None:
            k += 1
            continue
        groups[k] = (own + groups[other][0], np.minimum(low, groups[other][1]), np.maximum(high, groups[other][2]))
        del groups[other]
        k = 0
    return [g[0] for g in groups]


def _rotor(points: np.ndarray) -> Rotor:
    """The centre, the axis, the diameter and the blade count of the triangles of one propeller."""
    area = np.linalg.norm(np.cross(points[:, 1] - points[:, 0], points[:, 2] - points[:, 0]), axis=1)
    middle = points.mean(1)
    centre = area @ middle / area.sum()
    away, sides = middle - centre, points - centre
    spread = 9 * np.einsum("t,ti,tj", area, away, away) + np.einsum("t,tci,tcj", area, sides, sides)  # the exact second moment of the surface
    axis = np.linalg.eigh(spread)[1][:, 0]  # a propeller is thin along its axis
    corners = points.reshape(-1, 3) - centre
    radius = np.linalg.norm(corners - np.outer(corners @ axis, axis), axis=1).max()
    side = np.linalg.svd(axis[None])[2][1:]  # two directions in the disc
    x, y = side @ away.T
    outer = np.hypot(x, y) > 0.4 * radius
    turns = [abs(np.sum(area[outer] * np.exp(1j * k * np.arctan2(y[outer], x[outer])))) for k in range(2, 7)]
    blades = 2 + int(np.argmax(turns)) if outer.any() and max(turns) > 0.3 * area[outer].sum() else 2  # a disc has no blades to count
    return Rotor(centre, axis, 2 * radius, blades, points)


def _silhouette(points: np.ndarray, across: np.ndarray, up: np.ndarray, cell: float) -> float:
    """m^2, the area of the shadow of the triangles on the plane of two directions."""
    flat = np.stack([points @ across, points @ up], -1) / cell
    seen = []
    longest = np.linalg.norm(flat - np.roll(flat, 1, axis=1), axis=2).max(1)
    steps = 2 ** np.ceil(np.log2(np.clip(1.5 * longest, 1, 2000))).astype(int)
    for n in np.unique(steps):  # points inside each triangle, closer than a cell
        a, b = np.meshgrid(np.arange(n + 1) / n, np.arange(n + 1) / n)
        inside = a + b <= 1 + 1e-9
        weight = np.stack([a[inside], b[inside], 1 - a[inside] - b[inside]], 1)
        some, many = flat[steps == n], max(500000 // len(weight), 1)
        for k in range(0, len(some), many):
            at = np.floor(np.einsum("wc,tcx->twx", weight, some[k:k + many])).astype(np.int64).reshape(-1, 2)
            seen.append(np.unique(at[:, 0] * (1 << 32) + at[:, 1]))
    return len(np.unique(np.concatenate(seen))) * cell**2


def _drag_area(points: np.ndarray, cell: float) -> float:
    """m^2: with the nose down, the air comes from the front and from above."""
    return _silhouette(points, np.array([0.0, 1.0, 0.0]), np.array([-math.sin(DRAG_LEAN), 0.0, math.cos(DRAG_LEAN)]), cell)


def _places(cls: int, typ: int) -> np.ndarray:
    """x forward and y left of the motors of a standard frame with an arm length of 1."""
    return np.array([[m["position_m"][0], -m["position_m"][1]] for m in frame_motors({"class": cls, "type": typ, "size_m": 2.0}, 0.1, _num, _positive)])


def _fits(at: np.ndarray, places: np.ndarray) -> bool:
    """Each motor (as a fraction of the arm length) is at a place, and each place has as many motors as the frame has there."""
    if len(at) != len(places):
        return False
    near = np.linalg.norm(at[:, None] - places[None], axis=2) <= FIT
    same = np.linalg.norm(places[:, None] - places[None], axis=2) < 1e-6
    return bool(near.any(1).all() and (near.sum(0) == same.sum(0)).all())


def read(path, front_deg: float | None = None, propellers: str | None = None) -> Geometry:
    """front_deg: the direction of the nose, counterclockwise from above, from the CAD X axis (Y when X is up). None: a direction that
    fits a standard frame, the one nearest to 90 deg. propellers: a part of their names, or the numbers of the parts."""
    found = parts(path)
    groups = _find_propellers(found, propellers)
    all_rotors = [_rotor(np.concatenate([found[i].points for i in g])) for g in groups]
    widest = max(r.diameter for r in all_rotors)
    keep = [k for k, r in enumerate(all_rotors) if r.diameter > 0.3 * widest]  # a screw of the propeller is not a propeller
    rotors, groups = [all_rotors[k] for k in keep], [groups[k] for k in keep]
    if len(rotors) < 3:
        raise SpecError(f"the STEP file has {len(rotors)} propeller{'s' * (len(rotors) != 1)}: the import needs a multirotor with 3 or more")
    vertical = int(sum(np.abs(r.axis) for r in rotors).argmax())
    up, first = np.eye(3)[vertical], np.eye(3)[(vertical + 1) % 3]
    level = np.stack([first, np.cross(up, first), up])  # CAD -> x, y, up; right-handed
    for r in rotors:
        r.axis = level @ r.axis * (1 if r.axis[vertical] > 0 else -1)
        if r.axis[2] < math.cos(math.radians(45)):
            raise SpecError("a propeller does not point up: put the tilt motors in the hover position in the CAD program")
    at = np.array([level @ r.position for r in rotors])
    places, heights = at[:, :2], at[:, 2]
    # coaxial pairs: the lower rotor of two at the same place
    lower = ((np.linalg.norm(places[:, None] - places[None], axis=2) < 0.25 * widest) & (heights[:, None] < heights[None])).any(1)
    centre = np.array([*(_circle(places) if len(rotors) == 3 else places[~lower].mean(0)), heights[~lower].mean()])
    arm = float(np.linalg.norm(places - centre[:2], axis=1).mean())
    around = (places - centre[:2]) / arm

    def turned(deg):
        t = math.radians(deg)
        return around @ np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])

    if front_deg is None:
        front_deg = 90.0
        for table in (_places(*f) for f in FRAMES):
            wanted = math.atan2(table[0, 1], table[0, 0])
            options = [a for a in (math.degrees(math.atan2(y, x) - wanted) % 360 for x, y in around) if _fits(turned(a), table)]
            if options:
                front_deg = min(options, key=lambda a: abs(a - 90))
                break
    frame = next(({"class": c, "type": t, "size_m": round(2 * arm, 4)} for c, t in FRAMES if _fits(turned(front_deg), _places(c, t))), None)
    t = math.radians(front_deg)
    nose = np.array([[math.cos(t), math.sin(t), 0], [-math.sin(t), math.cos(t), 0], [0, 0, 1.0]])

    def move(x):
        return (x @ level.T - centre) @ nose.T

    rotors = [Rotor(move(r.position), nose @ r.axis, r.diameter, r.blades, move(r.points)) for r in rotors]
    used = {i for g in groups for i in g}
    body = [Part(p.name, p.path, move(p.points), p.colour) for i, p in enumerate(found) if i not in used]
    if not body:
        raise SpecError("the STEP file has only propellers")
    shape = np.concatenate([p.points for p in body])
    area = _drag_area(shape, max(arm / 200, 0.001))

    motors = _motor_tables(rotors, lower)
    diameters = [r.diameter / 0.0254 for r in rotors]
    notes = []
    if max(diameters) > 1.05 * min(diameters):
        notes.append(f"The propellers have different diameters ({min(diameters):.1f} to {max(diameters):.1f} in): the specification has the mean.")
    if frame and any("axis" in m for m in motors):
        frame = None  # a standard frame has vertical motors
        notes.append("The motors are tilted, so the specification has the position and the direction of each motor.")
    counts = [r.blades for r in rotors]
    return Geometry(rotors, body, frame, motors, round(float(np.mean(diameters)), 1), max(set(counts), key=counts.count), area,
                    float(front_deg % 360), float(shape[..., 2].min()), notes)


def _motor_tables(rotors: list, lower: np.ndarray) -> list:
    """The [[motors]] tables: the directions of rotation alternate around the vehicle, and the two of a coaxial pair are opposite."""
    order = sorted(range(len(rotors)), key=lambda i: math.atan2(rotors[i].position[1], rotors[i].position[0]))
    upper = [i for i in order if not lower[i]]
    spin = {i: "ccw" if n % 2 else "cw" for n, i in enumerate(upper)}
    for i in set(order) - set(upper):
        above = min(upper, key=lambda j: np.linalg.norm(rotors[j].position[:2] - rotors[i].position[:2]))
        spin[i] = "cw" if spin[above] == "ccw" else "ccw"
    tables = []
    for i in order:
        flip = np.array([1.0, -1.0, -1.0])  # Gazebo axes -> x forward, y right, z down
        table = {"position_m": [round(float(v), 4) for v in rotors[i].position * flip], "spin": spin[i]}
        if rotors[i].axis[2] < math.cos(math.radians(2)):
            table["axis"] = [round(float(v), 4) for v in rotors[i].axis * flip]
        tables.append(table)
    return tables


def _circle(p: np.ndarray) -> np.ndarray:
    """The centre of the circle through three points."""
    a = 2 * (p[1:] - p[0])
    if abs(np.linalg.det(a)) < 1e-9:
        return p.mean(0)
    return np.linalg.solve(a, (p[1:] ** 2).sum(1) - (p[0] ** 2).sum())


def apply(d: dict, g: Geometry) -> dict:
    """A copy of the specification with the geometry of the STEP file. The measured values of another propeller or frame go."""
    if any(k in d for k in ("wing", "wings", "heli", "vtol")):
        raise SpecError("the STEP import is for a multirotor without wings")
    d = copy.deepcopy(d)
    for key in ("frame", "motors", "tilt", "vanes", "yaw_servo"):
        d.pop(key, None)
    if g.frame:
        d["frame"] = dict(g.frame)
    else:
        d["motors"] = copy.deepcopy(g.motors)
    prop = d.setdefault("prop", {})
    if abs(prop.get("diameter_in", 0) - g.prop_in) > 0.15 or prop.get("blades", 2) != g.blades:
        for key in ("mass_kg", "thrust_max_n", "torque_scale"):
            prop.pop(key, None)
        ratio = prop["pitch_in"] / prop["diameter_in"] if {"pitch_in", "diameter_in"} <= prop.keys() else 0.4
        prop |= {"diameter_in": g.prop_in, "pitch_in": round(ratio * g.prop_in, 1), "blades": g.blades}
    for table, key in (("motor", "tau_s"), ("mass", "inertia_kgm2")):
        d.get(table, {}).pop(key, None)
    d["aero"] = {"body_drag_area_m2": round(g.drag_area, 5)}
    return d


def text(g: Geometry) -> str:
    """What the import found, for the user to compare with the vehicle."""
    size = 2 * np.mean([np.hypot(*r.position[:2]) for r in g.rotors])
    layout = "a standard ArduPilot frame" if g.frame else "no standard frame, so each motor has its position"
    return " ".join([f"The STEP file has {len(g.rotors)} propellers of {g.prop_in:g} in with {g.blades} blades, motor to motor {1000 * size:.0f} mm, {layout}, "
                     f"and a drag area of {1e4 * g.drag_area:.0f} cm².", *g.notes,
                     "It does not give the weight, the motor, the propeller pitch and the spin directions: check them."])


def body_by_colour(g: Geometry) -> list:
    """[(colour, triangles)]: the body without the parts that are too small to see, in at most COLOURS colours."""
    span = np.ptp(np.concatenate([p.points.reshape(-1, 3) for p in g.body]), axis=0).max()
    seen = [p for p in g.body if (p.high - p.low).max() > 0.01 * span]
    area = {}
    for p in seen:
        area[p.colour] = area.get(p.colour, 0) + float(np.prod(np.sort(p.high - p.low)[1:]))
    kept = sorted(area, key=area.get, reverse=True)[:COLOURS]
    nearest = {c: min(kept, key=lambda k: sum((a - b) ** 2 for a, b in zip(k, c))) for c in area}
    return [(k, np.concatenate([p.points for p in seen if nearest[p.colour] == k])) for k in kept]
