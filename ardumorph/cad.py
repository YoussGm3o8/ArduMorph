"""Read a STEP file of a whole multirotor or tiltrotor: motor positions, propellers, wings, drag area, and the shape for Gazebo.

cascadio (extra "cad") makes triangles from the STEP file. The propellers are the parts with a propeller name, or with twisted blades
when no part has such a name. A STEP file has no reliable masses, motor data or propeller pitch: the user gives them.
"""

import copy
import functools
import hashlib
import itertools
import json
import math
import os
import re
import tempfile
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from .spec import SpecError, _num, _positive, frame_motors, motor_channels, parse_spec

PROPELLER = re.compile(r"(?!.*(guard|(?<!pro)duct|mount|nut|adapt|hold|shaft|cover|spinner|protect)).*(prop(?!uls|an|ert|ort)|rotor|airscrew)(?!.*(motor|arms?(?![a-z])))", re.I)
VEHICLE = re.compile(r"((quad|hexa?|oct[ao]|multi|tri|bi)[\W_]?|tilt)rotor", re.I)
FRAMES = ((1, 1), (1, 0), (2, 1), (2, 0), (3, 1), (3, 0), (4, 1), (4, 0), (5, 10), (12, 1), (12, 0), (7, 0))  # class and type, in the order of preference
Y6 = np.array([[math.cos(a), -math.sin(a)] for a in np.radians([60, 60, 180, 180, -60, -60])])  # x forward and y left of the motors of (5, 10) with equal angles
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
    frame: dict | None  # the [frame] table, or None: no standard frame fits. Without size_m it needs the motors
    motors: list  # the [[motors]] tables: those of the frame, if there is one
    prop_in: float
    blades: int
    drag_area: float
    front_deg: float  # the nose, from the CAD axis, counterclockwise from above
    lowest: float
    tilted: list  # for each rotor: the CAD file has it tilted forward. Its place here is the one in hover
    nacelles: list  # for each rotor: the parts that tilt with it (motor and mount)
    wings: list  # the [[wings]] tables without a mass: the wing, the tail and the fin that were found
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
        step = path.read_bytes()
        if b"ISO-10303-21" not in step[:4096]:
            raise SpecError(f"{path.name} is not a STEP file")
        try:
            glb = cascadio.to_glb_bytes(step, tol_linear=0.5, tol_angular=0.6)  # bytes: cascadio cannot open a path that is not ASCII
        except Exception as error:
            raise SpecError(f"{path.name} cannot be read: {error}") from error
        if not glb:
            raise SpecError(f"{path.name} has no shapes that can be read")
        made = out.with_suffix(".part")
        made.write_bytes(glb)
        made.replace(out)  # a stop during the write leaves no half file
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
        here = np.array(node.get("matrix", np.eye(4).ravel()), float).reshape(4, 4).T  # cascadio writes each transform as a matrix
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


def _is_propeller(name: str) -> bool:
    return bool(PROPELLER.match(VEHICLE.sub("", name)))


def _touch(a: Part, b: Part) -> bool:
    """The surfaces touch or almost touch. Separate propellers can have boxes that overlap, but not this."""
    cell = max(0.001, 0.005 * max(np.ptp([p.low, p.high], axis=0).max() for p in (a, b)))
    low, high = np.maximum(a.low, b.low) - cell, np.minimum(a.high, b.high) + cell
    if (low > high).any():
        return False
    seen = []
    for t in (a.points, b.points):  # the cells of the surface in the box that the two have in common
        cells = []
        while len(t := t[((t.max(1) >= low) & (t.min(1) <= high)).all(1)]):
            large = np.linalg.norm(t - np.roll(t, 1, axis=1), axis=2).max(1) > cell / 2
            cells.append(np.floor(t[~large].reshape(-1, 3) / cell).astype(np.int64))
            t, m = t[large], (t[large] + np.roll(t[large], -1, axis=1)) / 2  # 4 triangles from the corners and the middles of the sides
            t = np.concatenate([m, *(np.stack([t[:, k], m[:, k], m[:, k - 1]], 1) for k in range(3))])
        if not cells:
            return False
        seen.append(np.unique(np.concatenate(cells), axis=0))
    steps = np.array(list(itertools.product((-1, 0, 1), repeat=3)))
    one, other = ((c - np.floor(low / cell).astype(np.int64) + 4) @ (1 << 40, 1 << 20, 1) for c in seen)
    return bool(np.isin(one[:, None] + steps @ (1 << 40, 1 << 20, 1), other).any())


def _find_propellers(found: tuple, wanted: str | None) -> list:
    """The indices of the parts of each propeller. A propeller can have more than one part (blades and hub)."""
    if wanted and re.fullmatch(r"[\d,\s]*\d[,\s]+\d[\d,\s]*", wanted):  # one number alone is a name: 5045
        chosen = [int(x) - 1 for x in re.findall(r"\d+", wanted)]
        if any(not 0 <= i < len(found) for i in chosen):
            raise SpecError(f"the part numbers of the propellers must be from 1 to {len(found)}")
    else:
        match = (lambda name: wanted.lower() in name.lower()) if wanted else _is_propeller
        whole = len(os.path.commonprefix([p.path for p in found]))  # the assemblies around all the parts are the vehicle
        chosen = [i for i, p in enumerate(found) if match(p.name) or (p.path[whole:] and match(p.path[-1])
                                                                       and not re.search("motor|mount|screw|bolt|guard|duct|protect", p.name, re.I))]
        if not wanted and not any(_twisted(found[i].points) for i in chosen):  # "Rotor" can be the bell of a motor
            twisted = [i for i, p in enumerate(found) if _twisted(p.points)]
            chosen = twisted if len(twisted) > 2 or not chosen else chosen  # one or two can be fans
    if not chosen:
        big = sorted(range(len(found)), key=lambda i: -np.linalg.norm(found[i].high - found[i].low))[:25]
        raise SpecError(f"no part has {repr(wanted) if wanted else 'a propeller'} in its name{'' if wanted else ', and no part has the twisted blades of one'}. Name the propellers \"propeller\" in the CAD program, or give the "
                        "numbers of the propeller parts. The largest parts: " + ", ".join(f"{i + 1} {found[i].name}" for i in big))
    groups = []
    for i in chosen:  # join the parts that touch: the blades and the hub of one propeller
        near = [g for g in groups if any(_touch(found[i], found[j]) for j in g)]
        groups = [g for g in groups if g not in near] + [sum(near, []) + [i]]
    return groups


def _normals(points: np.ndarray) -> tuple:
    """The unit normal and the area of each triangle."""
    normal = np.cross(points[:, 1] - points[:, 0], points[:, 2] - points[:, 0])
    size = np.linalg.norm(normal, axis=1)
    return normal / np.maximum(size, 1e-15)[:, None], size / 2


def _twisted(points: np.ndarray) -> bool:
    """A propeller: the angle of its blades gets smaller from the root to the tip. Plates, ribs and tubes have no twist."""
    if len(points) < 50:
        return False
    r = _rotor(points)
    away = points.mean(1) - r.position
    high = away @ r.axis
    out = np.linalg.norm(away - np.outer(high, r.axis), axis=1) / (r.diameter / 2)
    if np.ptp(high) > 0.3 * r.diameter:
        return False
    unit, area = _normals(points)
    angle, bands = np.degrees(np.arccos(np.clip(np.abs(unit @ r.axis), 0, 1))), []
    for low, top in ((0.3, 0.5), (0.55, 0.7), (0.75, 0.95)):
        here = (out > low) & (out < top)
        if not here.any():
            return False
        order = np.argsort(angle[here])
        total = np.cumsum(area[here][order])
        bands.append(angle[here][order][np.searchsorted(total, total[-1] / 2)])  # half of the area has a smaller angle
    return bool(75 > bands[0] > bands[1] + 2 and bands[1] > bands[2] + 1 and bands[2] > 2)


def _hub_axis(points: np.ndarray, centre: np.ndarray, radius: float, guess: np.ndarray) -> np.ndarray | None:
    """The axis of the hub: most of its faces are parallel to the axis or square to it. None: the part has no such hub."""
    away = np.linalg.norm(points.mean(1) - centre, axis=1) / radius
    all_unit, all_area = _normals(points)
    found = []
    for size in (0.05, 0.08, 0.12):
        unit, area = all_unit[away < size], all_area[away < size]
        if not area.sum():
            continue
        same, which = np.unique(np.round(unit, 2), axis=0, return_inverse=True)  # a flat face can be many small triangles
        largest = np.argsort(-np.bincount(which.ravel(), area))[:100]
        options = np.stack([area[which.ravel() == k] @ unit[which.ravel() == k] for k in largest])
        options /= np.linalg.norm(options, axis=1, keepdims=True)
        along = np.abs(options @ unit.T)
        share = ((along > 0.9995) | (along < 0.03)) @ area / area.sum()
        best = np.argmax(share + 0.05 * np.abs(options @ guess))  # a square hub: the direction that is nearest to the axis of the blades
        found.append((share[best], tuple(options[best])))
    share, axis = max(found, default=(0, None))
    return np.array(axis) if share > 0.5 else None


def _rotor(points: np.ndarray) -> Rotor:
    """The centre, the axis, the diameter and the blade count of the triangles of one propeller."""
    area = np.linalg.norm(np.cross(points[:, 1] - points[:, 0], points[:, 2] - points[:, 0]), axis=1)
    middle = points.mean(1)
    centre = area @ middle / area.sum()
    away, sides = middle - centre, points - centre
    spread = 9 * np.einsum("t,ti,tj", area, away, away) + np.einsum("t,tci,tcj", area, sides, sides)  # the exact second moment of the surface
    axis = np.linalg.eigh(spread)[1][:, 0]  # a propeller is thin along its axis
    corners = points.reshape(-1, 3) - centre
    # two blades that are mirror images (a CAD file that only has to look right) lean the thin direction: the hub is better
    hub = _hub_axis(points, centre, np.linalg.norm(corners, axis=1).max(), axis)
    axis = axis if hub is None else hub
    radius = np.linalg.norm(corners - np.outer(corners @ axis, axis), axis=1).max()
    side = np.linalg.svd(axis[None])[2][1:]  # two directions in the disc
    x, y = side @ away.T
    outer = np.hypot(x, y) > 0.4 * radius
    turns = [abs(np.sum(area[outer] * np.exp(1j * k * np.arctan2(y[outer], x[outer])))) for k in range(2, 7)]
    blades = 2 + int(np.argmax(turns)) if outer.any() and max(turns) > 0.3 * area[outer].sum() else 2  # a disc has no blades to count
    return Rotor(centre, axis, 2 * radius, blades, points)


def _shadow(points: np.ndarray, across: np.ndarray, up: np.ndarray, cell: float) -> np.ndarray:
    """The cells (n, 2) of the shadow of the triangles on the plane of two directions."""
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
            seen.append(np.unique(at[:, 0] * (1 << 32) + at[:, 1] + (1 << 31)))
    seen = np.unique(np.concatenate(seen))
    return np.stack([seen >> 32, (seen & 0xFFFFFFFF) - (1 << 31)], 1)


def _silhouette(points: np.ndarray, across: np.ndarray, up: np.ndarray, cell: float) -> float:
    """m^2, the area of the shadow of the triangles on the plane of two directions."""
    return len(_shadow(points, across, up, cell)) * cell**2


def _drag_area(points: np.ndarray, cell: float) -> float:
    """m^2: with the nose down, the air comes from the front and from above."""
    return _silhouette(points, np.array([0.0, 1.0, 0.0]), np.array([-math.sin(DRAG_LEAN), 0.0, math.cos(DRAG_LEAN)]), cell)


def _panels(points: np.ndarray, across: np.ndarray, cell: float, thin: int, fin: bool = False) -> list:
    """The plates in the shadow on the plane of x and across. Each one: (span, area, x of the quarter chord at the
    middle, middle of the span, sweep (deg), triangles). Booms, legs and skids that are narrower than thin cells go away first.
    A wing has two halves that are the same; a fin has one straight panel."""
    forward = np.array([1.0, 0.0, 0.0])
    at = _shadow(points, forward, across, cell)
    low = at.min(0) - thin
    grid = np.zeros(at.max(0) - low + thin + 1, bool)
    grid[tuple((at - low).T)] = True
    for shrink in (True, False):
        for axis in (0, 1):
            pad = [(0, 0), (0, 0)]
            pad[axis] = (0, thin - 1) if shrink else (thin - 1, 0)
            view = np.lib.stride_tricks.sliding_window_view(np.pad(grid, pad), thin, axis)
            grid = view.all(-1) if shrink else view.any(-1)
    label = np.where(grid, np.arange(1, grid.size + 1).reshape(grid.shape), 0)
    while True:  # the smallest number of the neighbours goes through each plate
        new = label.copy()
        for axis in (0, 1):
            for step in (1, -1):
                near = np.roll(new, step, axis)
                new = np.where(grid & (near > 0) & (near < new), near, new)
        if (new == label).all():
            break
        label = new
    own = np.floor(np.stack([points.mean(1) @ forward, points.mean(1) @ across], 1) / cell).astype(int) - low
    own = label[tuple(own.T)]
    out = []
    for k in np.unique(label[grid]):
        inside = label == k
        rows = np.flatnonzero(inside.any(0))
        front = inside.shape[0] - np.argmax(inside[::-1, rows], 0) + low[0]
        back = np.argmax(inside[:, rows], 0) + low[0]
        middle = (rows[0] + rows[-1] + 1) / 2
        side = rows + 0.5 - middle if fin else np.abs(rows + 0.5 - middle)
        clear = np.full(len(rows), True) if fin else side > 0.3 * side.max()  # the fuselage is in the middle of a wing
        use = clear
        if use.sum() < 6:
            continue
        for _ in range(3):  # straight edges, without what is before or behind the wing
            edges = [np.polyfit(side[use], e[use], 1) for e in (front, back)]
            miss = np.maximum(*(np.abs(e - np.polyval(p, side)) for e, p in zip((front, back), edges)))
            use = clear & (miss <= max(2.0, 1.5 * np.median(miss[use])))
            if use.sum() < 6:
                break
        if fin and use.any():  # without the clamp below it
            side = side[np.argmax(use):len(use) - np.argmax(use[::-1])]
        chord = np.polyval(edges[0] - edges[1], side)
        slope, root = 0.75 * edges[0] + 0.25 * edges[1]
        if chord.min() > 0:
            out.append((len(side) * cell, chord.sum() * cell**2, float(root + slope * side.mean() * fin) * cell, (middle + side.mean() * fin + low[1]) * cell,
                        -math.degrees(math.atan(slope)), points[own == k]))
    return out


def _wings(points: np.ndarray) -> list:
    """The [[wings]] tables, without masses, of the wing, the tail and the fin in the body (Gazebo axes, y = 0 between the propellers)."""
    width = np.ptp(points[..., 1])
    cell = max(width / 300, 0.001)
    left, up = np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    level = [p for p in _panels(points, left, cell, math.ceil(0.03 * width / cell)) if p[0] ** 2 > p[1]]
    main = max(level, key=lambda p: p[0], default=None)
    if main is None or main[0] < 0.5 * width or main[0] ** 2 < 2.5 * main[1]:
        return []
    centre, found = 0.0 if abs(main[3]) < 2 * cell else main[3], [main]  # the shadow is not more accurate than its cells
    tail = [p for p in level if p is not main and abs(p[3] - centre) < 0.05 * main[0] and 0.15 * main[0] < p[0] and p[1] > 0.04 * main[1]]
    found += sorted(tail, key=lambda p: -p[1])[:1]
    tables = []
    for span, area, x, y, sweep, own in found:
        middle = own.mean(1)
        unit, weight = _normals(own)
        side = np.abs(middle[:, 1] - y)
        some = (side > 0.15 * span) & (np.abs(unit[:, 2]) > 0.5)  # without the fins and the winglets on it
        rise, z = np.polyfit(side[some], middle[some, 2], 1, w=np.sqrt(weight[some])) if some.sum() > 2 else (0.0, float(middle[:, 2].mean()))
        lean = math.degrees(math.atan(rise))
        tables.append((span, area, x, centre if abs(y - centre) < 2 * cell else y, float(z), lean if abs(lean) > 1 else 0.0, sweep))
    thin = 0.12 * width  # the fin is a plate near the centre line
    near = points[(np.abs(points[..., 1] - centre) < thin / 2).all(1)]
    fins = []
    for span, area, x, z, sweep, _ in _panels(near, up, cell, math.ceil(0.03 * width / cell), fin=True) if len(near) else []:
        if span**2 > 0.8 * area and span > 0.06 * width and abs(x - main[2]) > main[1] / main[0]:  # not the fuselage
            fins.append((span, area, x, centre, z, 90.0, sweep))
    tables += sorted(fins, key=lambda f: -f[1])[:1]
    return [{"span_m": round(float(s), 4), "area_m2": round(float(a), 5), "dihedral_deg": round(d, 1), "sweep_deg": round(float(np.clip(w, -60, 60)), 1),
             "position_m": [round(float(v), 4) for v in (x, -y, -z)]} for s, a, x, y, z, d, w in tables]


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


def _about_up(deg: float) -> np.ndarray:
    """The matrix from the axes of the CAD file (z up) to those of a vehicle with its nose at deg."""
    t = math.radians(deg)
    return np.array([[math.cos(t), math.sin(t), 0], [-math.sin(t), math.cos(t), 0], [0, 0, 1.0]])


def _cruise_nose(points: np.ndarray, propeller: Rotor, size: float) -> float | None:
    """The direction of the nose (deg) of a QuadPlane. The cruise propeller gives the line, and the tail and the fin are behind the wing.
    None: there is no wing that is wider than size (m, motor to motor)."""
    deg = math.degrees(math.atan2(propeller.axis[1], propeller.axis[0]))
    square = 90 * round(deg / 90)
    deg = square if abs(deg - square) < 5 else deg  # a cruise motor can have some side thrust
    turn = _about_up(deg)
    wings = _wings(points @ turn.T)
    if not wings or wings[0]["span_m"] < 1.1 * size:  # a plate of a multirotor
        return None
    wing, *others = (w["position_m"][0] for w in wings)
    behind = {x < wing for x in others}
    pusher = (turn @ propeller.position)[0] < wing
    # a canard with its propeller at the back looks like a tail with its propeller at the front, but it has no fin there
    if len(behind) != 1 or (pusher not in behind and all(abs(w["dihedral_deg"]) < 20 for w in wings[1:])):
        raise SpecError(f"the nose is at {deg % 360:.0f} or at {(deg + 180) % 360:.0f} deg: the wing, the tail and the fin do not tell which one. "
                        "Give the direction of the nose")
    return deg if behind == {True} else deg + 180


def read(path, front_deg: float | None = None, propellers: str | None = None) -> Geometry:
    """front_deg: the direction of the nose, counterclockwise from above, from the CAD X axis (Y when X is up). None: a direction that
    fits a standard frame, the one nearest to 90 deg. With a cruise propeller and a wing: _cruise_nose. propellers: a part of their names, or the numbers of the parts."""
    found = parts(path)
    groups = _find_propellers(found, propellers)
    all_rotors = [_rotor(np.concatenate([found[i].points for i in g])) for g in groups]
    widest = max(r.diameter for r in all_rotors)
    keep = [k for k, r in enumerate(all_rotors) if r.diameter > 0.3 * widest]  # a screw of the propeller is not a propeller
    rotors, groups = [all_rotors[k] for k in keep], [groups[k] for k in keep]
    used = {i for g in groups for i in g}
    rest = [p for i, p in enumerate(found) if i not in used]
    if not rest:
        raise SpecError("the STEP file has only propellers")
    steep = math.cos(math.radians(45))
    vertical = int(sum(np.abs(r.axis) for r in rotors).argmax())
    if any(abs(r.axis[vertical]) < steep for r in rotors):  # some are tilted for cruise: a vehicle with a wing is flat
        vertical = int((np.max([p.high for p in rest], 0) - np.min([p.low for p in rest], 0)).argmin())
    up, first = np.eye(3)[vertical], np.eye(3)[int(vertical == 0)]
    level = np.stack([first, np.cross(up, first), up])  # CAD -> x, y, up; right-handed
    rotors = [Rotor(level @ r.position, level @ r.axis * (1 if r.axis[vertical] > 0 else -1), r.diameter, r.blades, r.points @ level.T) for r in rotors]
    rest = [replace(p, points=p.points @ level.T) for p in rest]
    tilted = [bool(r.axis[2] < steep) for r in rotors]
    nacelles, notes = [[] for _ in rotors], []
    cruise = None
    if sum(tilted) == 1:  # the cruise motor of a QuadPlane is a part of the body
        k = tilted.index(True)
        cruise = rotors[k]
        rest.append(Part("cruise propeller", (), rotors[k].points, found[groups[k][0]].colour))
        for things in (rotors, tilted, nacelles):
            del things[k]
        notes.append("One propeller points forward: it is the cruise motor, not a hover motor.")
    elif any(tilted):
        nose = _swing_up(rotors, tilted, rest, nacelles)
        front_deg = nose if front_deg is None else front_deg
        notes.append(f"{sum(tilted)} motors are tilted forward in the file. The specification has them in the hover position.")
    if len(rotors) < 3 and not any(tilted):
        raise SpecError(f"the STEP file has {len(rotors)} propeller{'s' * (len(rotors) != 1)}: the import needs a multirotor with 3 or more")
    at = np.array([r.position for r in rotors])
    places, heights = at[:, :2], at[:, 2]
    if np.ptp(heights) > widest:  # a coaxial pair is nearer than this
        raise SpecError("the propellers are not at one height. Do the motors point forward in the STEP file? Save it with the motors in the hover position")
    # coaxial pairs: the lower rotor of two at the same place
    lower = ((np.linalg.norm(places[:, None] - places[None], axis=2) < 0.25 * widest) & (heights[:, None] < heights[None])).any(1)
    centre = np.array([*(_circle(places) if len(rotors) == 3 else places[~lower].mean(0)), heights[~lower].mean()])
    arm = float(np.linalg.norm(places - centre[:2], axis=1).mean())
    around = (places - centre[:2]) / arm

    def turned(deg):
        t = math.radians(deg)
        return around @ np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])

    layouts = [({"class": c, "type": t, "size_m": round(2 * arm, 4)}, _places(c, t)) for c, t in FRAMES] + [({"class": 5, "type": 10}, Y6)]
    if front_deg is None and cruise:
        front_deg = _cruise_nose(np.concatenate([p.points for p in rest[:-1]]) - centre, replace(cruise, position=cruise.position - centre), 2 * arm)
    if front_deg is None:
        front_deg = 90.0
        for _, table in layouts:
            wanted = math.atan2(table[0, 1], table[0, 0])
            options = [a for a in (math.degrees(math.atan2(y, x) - wanted) % 360 for x, y in around) if _fits(turned(a), table)]
            if options:
                front_deg = min(options, key=lambda a: abs(a - 90))
                break
    frame = next((f for f, table in layouts if _fits(turned(front_deg), table)), None)
    nose = _about_up(front_deg)

    def move(x):
        return (x - centre) @ nose.T

    rotors = [Rotor(move(r.position), nose @ r.axis, r.diameter, r.blades, move(r.points)) for r in rotors]
    body, *nacelles = [[replace(p, points=move(p.points)) for p in some] for some in (rest, *nacelles)]
    shape = np.concatenate([p.points for p in body])
    area = _drag_area(shape, max(arm / 200, 0.001))

    motors = _motor_tables(rotors, lower)
    diameters = [r.diameter / 0.0254 for r in rotors]
    if max(diameters) > 1.05 * min(diameters):
        notes.append(f"The propellers have different diameters ({min(diameters):.1f} to {max(diameters):.1f} in): the specification has the mean.")
    if frame and any("axis" in m for m in motors):
        frame = None  # a standard frame has vertical motors
        notes.append("The motors are tilted, so the specification has the position and the direction of each motor.")
    prop_in = round(float(np.mean(diameters)), 1)
    if frame:
        motors = _frame_tables(frame, rotors, lower, prop_in * 0.0254)
    counts = [r.blades for r in rotors]
    return Geometry(rotors, body, frame, motors, prop_in, max(set(counts), key=counts.count), area,
                    float(front_deg % 360), float(shape[..., 2].min()), tilted, nacelles, _wings(shape), notes)


def _swing_up(rotors: list, tilted: list, rest: list, nacelles: list) -> float:
    """Turn the tilted motors to the hover position, each about its hinge, and move their parts from rest to nacelles. Returns the
    direction of the nose (deg): where they tilt to. The hinge is in the part that is the farthest behind the propeller."""
    middle = np.mean([(p.high + p.low) / 2 for p in rest], 0)
    for k in np.flatnonzero(tilted):
        r = rotors[k]
        if r.axis[2] < 0.05 and r.axis @ (r.position - middle) < 0:  # flat: the propellers are ahead of the body
            r.axis = -r.axis
        near = [p for p in rest if np.linalg.norm(p.points - r.position, axis=2).max() < 0.25 * r.diameter]
        rest[:] = [p for p in rest if not any(p is q for q in near)]
        behind = min([((p.high + p.low) / 2 - r.position) @ r.axis for p in near], default=0.0)
        hinge = r.position + behind * r.axis
        across = np.cross(r.axis, (0.0, 0.0, 1.0))
        x, y, z = across / np.linalg.norm(across)
        a = math.acos(np.clip(r.axis[2], -1, 1))
        k3 = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        turn = np.eye(3) + math.sin(a) * k3 + (1 - math.cos(a)) * k3 @ k3

        def swing(points, turn=turn, hinge=hinge):
            return (points - hinge) @ turn.T + hinge

        nacelles[k] = [replace(p, points=swing(p.points)) for p in near]
        rotors[k] = Rotor(swing(r.position), np.array([0.0, 0.0, 1.0]), r.diameter, r.blades, swing(r.points))
        tilted[k] = r.axis  # for the nose; True again below
    nose = sum(a for a in tilted if a is not False)
    tilted[:] = [a is not False for a in tilted]
    return math.degrees(math.atan2(nose[1], nose[0]))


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


def _frame_tables(frame: dict, rotors: list, lower: np.ndarray, diameter: float) -> list:
    """The [[motors]] tables of a standard frame: the places and the directions of rotation that ArduPilot has for each motor."""
    tables = frame_motors({"size_m": 1.0, **frame}, diameter, _num, _positive)
    for table, place in zip(tables, Y6 if "size_m" not in frame else [None] * len(tables)):
        if place is not None:  # the mix is right, but its factors are not the positions of the motors
            level = [r for r, low in zip(rotors, lower) if low == (table["position_m"][2] > 0)]
            table["position_m"] = max(level, key=lambda r: r.position[:2] @ place).position * (1, -1, -1)
        table["position_m"] = [round(float(v), 4) for v in table["position_m"]]
    return tables


def _circle(p: np.ndarray) -> np.ndarray:
    """The centre of the circle through three points."""
    a = 2 * (p[1:] - p[0])
    if abs(np.linalg.det(a)) < 1e-9:
        return p.mean(0)
    return np.linalg.solve(a, (p[1:] ** 2).sum(1) - (p[0] ** 2).sum())


def apply(d: dict, g: Geometry) -> dict:
    """A copy of the specification with the geometry of the STEP file. The measured values of another propeller or frame go."""
    if "vtol" in d and d["vtol"].get("type") != "tailsitter":
        return _apply_vtol(copy.deepcopy(d), g)
    if any(k in d for k in ("wing", "wings", "heli", "vtol")):
        raise SpecError("the STEP import is for a multirotor, a QuadPlane or a tiltrotor")
    if any(g.tilted):
        raise SpecError("the STEP file has a tiltrotor. Start from the specification of one: tricopter_tiltrotor for 3 motors, "
                        "or quadplane with the [vtol] table of tiltrotor for 4")
    d = copy.deepcopy(d)
    places = [m["position_m"][:2] for m in d.get("motors", []) if "position_m" in m]
    before = np.mean([math.hypot(*p) for p in places]) if places else d.get("frame", {}).get("size_m", 0) / 2
    _drop_old_size(d, before / np.mean([math.hypot(*r.position[:2]) for r in g.rotors]))
    for key in ("frame", "motors", "tilt", "vanes", "yaw_servo"):
        d.pop(key, None)
    if g.frame:
        d["frame"] = dict(g.frame)
    if "size_m" not in (g.frame or {}):
        d["motors"] = copy.deepcopy(g.motors)
    _set_propeller(d.setdefault("prop", {}), g)
    for table, key in (("motor", "tau_s"), ("mass", "inertia_kgm2")):
        d.get(table, {}).pop(key, None)
    d.pop("calibrated", None)
    d["aero"] = {"body_drag_area_m2": round(g.drag_area, 5)}
    return d


def _drop_old_size(d: dict, ratio: float) -> None:
    """ratio: the old distance of the motors from their centre / the new one. Another size: spec.complete estimates the arms and the body."""
    if abs(ratio - 1) > 0.1:
        for key in ("arm_kg", "body_size_m"):
            d.get("mass", {}).pop(key, None)


def _set_propeller(prop: dict, g: Geometry) -> None:
    if abs(prop.get("diameter_in", 0) - g.prop_in) > 0.15 or prop.get("blades", 2) != g.blades:
        for key in ("mass_kg", "thrust_max_n", "torque_scale"):
            prop.pop(key, None)
        ratio = prop["pitch_in"] / prop["diameter_in"] if {"pitch_in", "diameter_in"} <= prop.keys() else 0.4
        prop |= {"diameter_in": g.prop_in, "pitch_in": round(ratio * g.prop_in, 1), "blades": g.blades}


def _apply_vtol(d: dict, g: Geometry) -> dict:
    """The motor positions, the propellers and the wings go into the specification of a similar vehicle. The origin is the quarter chord of
    the wing: a plane balances near it, and the centre of the propellers of a tricopter is not near the CG."""
    spec = parse_spec(d)
    if len(spec.rotors) != len(g.rotors):
        raise SpecError(f"the STEP file has {len(g.rotors)} hover motors and the specification has {len(spec.rotors)}: start from one with the same layout")
    if not g.wings:
        raise SpecError("no wing was found in the STEP file")
    origin = np.array([*g.wings[0]["position_m"][:2], 0.0])
    there = np.array([r.position for r in g.rotors]) * (1, -1, -1) - origin
    here = np.array([r.position for r in spec.rotors])

    here, there_flat = (p[:, :2] - p[:, :2].mean(0) for p in (here, there))
    size, new_size = (np.linalg.norm(p, axis=1).max() for p in (here, there_flat))
    _drop_old_size(d, size / new_size)
    apart = np.linalg.norm((here / size)[:, None] - (there_flat / new_size)[None], axis=2)
    order = min(itertools.permutations(range(len(there))), key=lambda o: sum(apart[i, k] for i, k in enumerate(o)))
    if max(apart[i, k] for i, k in enumerate(order)) > 0.5:
        raise SpecError("the motors of the STEP file have another layout than those of the specification: start from one with the same layout")
    given = {m.get("index", n): m for n, m in enumerate(d.get("motors", []), 1)}
    d["motors"] = []
    d.get("frame", {}).pop("size_m", None)  # each motor has its position
    for i, k in enumerate(order):
        table = {key: v for key, v in given.get(i + 1, {}).items() if key != "index"}
        table |= {"position_m": [round(float(v), 4) for v in there[k]], "spin": "ccw" if spec.rotors[i].spin > 0 else "cw"}
        d["motors"].append(table)
        if "diameter_in" in table:
            _set_propeller(table, replace(g, prop_in=round(float(g.rotors[k].diameter) / 0.0254, 1), blades=g.rotors[k].blades))
        table.pop("tau_s", None)
    _set_propeller(d.setdefault("prop", {}), g)
    if d["vtol"]["type"] == "tiltrotor" and any(g.tilted):
        channels = motor_channels(spec.frame_class, len(spec.rotors))
        d["vtol"]["tilt_mask"] = sum(1 << channels[i] for i, k in enumerate(order) if g.tilted[k])

    def kind(dihedral, area, largest):
        return "fin" if abs(dihedral) > 60 else "wing" if area == largest else "tail"

    tables = d["wings"] if "wings" in d else [d["wing"]]
    flat = max(w["area_m2"] for w in tables if abs(w.get("dihedral_deg", 0)) <= 60)
    new = {kind(w["dihedral_deg"], w["area_m2"], g.wings[0]["area_m2"]): w for w in g.wings}
    kinds = [kind(w.get("dihedral_deg", 0), w["area_m2"], flat) for w in tables]
    if sorted(kinds) != sorted(new):  # two panels of a V-tail are one tail in the STEP file
        raise SpecError(f"the STEP file has a {', a '.join(new)}, and the specification has a {', a '.join(kinds)}: "
                        "start from one with the same layout")
    for w, name in zip(tables, kinds):
        found = new[name]
        w["mass_kg"] = round(w["mass_kg"] * found["area_m2"] / w["area_m2"], 4)
        w |= found | {"position_m": [round(float(v), 4) for v in np.array(found["position_m"]) - origin]}
    for table, key in (("motor", "tau_s"), ("mass", "inertia_kgm2")):
        d.get(table, {}).pop(key, None)
    d.pop("calibrated", None)
    return d


def text(g: Geometry) -> str:
    """What the import found, for the user to compare with the vehicle."""
    size = 2 * np.mean([np.hypot(*r.position[:2]) for r in g.rotors])
    layout = "a standard ArduPilot frame" if g.frame else "no standard frame, so each motor has its position"
    wings = [f"{name} {w['span_m']:.2f} m and {w['area_m2']:.3f} m²" for name, w in
             zip(("Wing", "tail", "fin") if len(g.wings) != 2 or g.wings[1]["dihedral_deg"] != 90 else ("Wing", "fin"), g.wings)]
    if wings and (any(g.tilted) or g.notes):
        return " ".join([f"The STEP file has {len(g.rotors)} hover motors with propellers of {g.prop_in:g} in and {g.blades} blades.", ", ".join(wings) + ".",
                         *g.notes, "It does not give the weight, the balance point, the size of the fuselage, the incidence of the wings, the motor and the propeller pitch: check them."])
    return " ".join([f"The STEP file has {len(g.rotors)} propellers of {g.prop_in:g} in with {g.blades} blades, motor to motor {1000 * size:.0f} mm, {layout}, "
                     f"and a drag area of {1e4 * g.drag_area:.0f} cm².", *g.notes,
                     "It does not give the weight, the motor, the propeller pitch and the spin directions: check them."])


def by_colour(parts: list) -> list:
    """[(colour, triangles)]: the parts without those that are too small to see, in at most COLOURS colours."""
    if not parts:
        return []
    span = np.ptp(np.concatenate([p.points.reshape(-1, 3) for p in parts]), axis=0).max()
    seen = [p for p in parts if (p.high - p.low).max() > 0.01 * span]
    area = {}
    for p in seen:
        area[p.colour] = area.get(p.colour, 0) + float(np.prod(np.sort(p.high - p.low)[1:]))
    kept = sorted(area, key=area.get, reverse=True)[:COLOURS]
    nearest = {c: min(kept, key=lambda k: sum((a - b) ** 2 for a, b in zip(k, c))) for c in area}
    return [(k, np.concatenate([p.points for p in seen if nearest[p.colour] == k])) for k in kept]
