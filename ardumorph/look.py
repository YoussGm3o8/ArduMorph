"""The look of the Gazebo model: carbon frame, motors, propellers with blades, battery, wings. Visuals only: no mass and no contact.

Each shape is a loft: closed rings of points, joined in order, with a cap at each end. Axes: x forward, y left, z up, in metres.
"""

import math
import shutil
from pathlib import Path

import numpy as np

from . import airfoil

TEXTURES = Path(__file__).parent / "data" / "look"
CARBON_TILE = 0.016  # m, the side of the carbon texture
# name: (colour, texture, metalness, roughness)
LOOKS = {
    "carbon": ("1 1 1", "carbon.png", 0.2, 0.35),
    "battery": ("1 1 1", "battery.png", 0.0, 0.45),
    "black": ("0.03 0.03 0.035", None, 0.1, 0.5),
    "metal": ("0.75 0.76 0.78", None, 0.3, 0.3),
    "white": ("0.9 0.9 0.9", None, 0.0, 0.6),
    "orange": ("0.95 0.35 0.02", None, 0.0, 0.5),
    "green": ("0.05 0.35 0.12", None, 0.0, 0.6),
    "cargo": ("0.6 0.42 0.22", None, 0.0, 0.8),
    "ccw": ("0.8 0.05 0.05", None, 0.3, 0.4),
    "cw": ("0.05 0.15 0.75", None, 0.3, 0.4),
}


def loft(rings) -> np.ndarray:
    """The triangles (n, 3, 3) of a closed skin over rings (m, k, 3), the outside counterclockwise."""
    r = np.asarray(rings, float)
    s = np.roll(r, -1, axis=1)
    a, b, c, d = r[:-1], s[:-1], s[1:], r[1:]
    faces = [np.stack([a, b, c], 2).reshape(-1, 3, 3), np.stack([a, c, d], 2).reshape(-1, 3, 3)]
    for ring, following in ((s[0], r[0]), (r[-1], s[-1])):
        faces.append(np.stack([np.broadcast_to(ring.mean(0), ring.shape), ring, following], 1))
    t = np.concatenate(faces)
    t = t[np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1) > 1e-14]
    volume = np.einsum("ti,ti", t[:, 0], np.cross(t[:, 1], t[:, 2]))
    return t if volume > 0 else t[:, ::-1]


def oval(a: float, b: float, power: float = 2.0, count: int = 32) -> np.ndarray:
    """A ring (k, 2) with the half sides a and b: power 2 is an ellipse, 8 is a rectangle with round corners."""
    t = 2 * np.pi * (np.arange(count) + 0.5) / count
    x, y = np.cos(t), np.sin(t)
    return np.stack([a * np.sign(x) * np.abs(x) ** (2 / power), b * np.sign(y) * np.abs(y) ** (2 / power)], 1)


def turned(profile, power: float = 2.0, sides=(1.0, 1.0)) -> np.ndarray:
    """A body along z from (z, radius) pairs. sides scales it in x and y."""
    return loft([np.column_stack([oval(r * sides[0], r * sides[1], power), np.full(32, z)]) for z, r in profile])


def block(size, edge: float = 0.08) -> np.ndarray:
    """A box with round edges."""
    x, y, z = np.asarray(size, float) / 2
    e = edge * min(x, y, z)
    return loft([np.column_stack([oval(x - k, y - k, 8.0), np.full(32, h)]) for h, k in ((-z, e), (e - z, 0), (z - e, 0), (z, e))])


def tube(start, end, width: float, height: float | None = None) -> np.ndarray:
    """A tube with round corners between two points; the height is in the vertical direction."""
    start, end = np.asarray(start, float), np.asarray(end, float)
    along = end - start
    along = along / np.linalg.norm(along)
    side = np.cross((0.0, 0.0, 1.0) if abs(along[2]) < 0.95 else (1.0, 0.0, 0.0), along)
    side /= np.linalg.norm(side)
    ring = oval(width / 2, (height or width) / 2, 5.0) @ np.stack([side, np.cross(along, side)])
    return loft([start + ring, end + ring])


def aerofoil(chord: float, thickness: float) -> np.ndarray:
    """A section (k, 2): x from the leading edge (0) to the trailing edge (-chord), z."""
    x = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, 14))
    half = 5 * thickness * (0.2969 * np.sqrt(x) - 0.126 * x - 0.3516 * x**2 + 0.2843 * x**3 - 0.1015 * x**4) + 0.0015
    camber = 0.08 * thickness * 4 * x * (1 - x)
    return chord * np.column_stack([-np.concatenate([x, x[::-1]]), np.concatenate([camber + half, (camber - half)[::-1]])])


def blades(diameter: float, pitch: float, count: int, spin: int, first: float = 0.1, last: float = 1.0, chord: float | None = None) -> np.ndarray:
    """The blades from the fraction first to last of the radius. The rotor turns about +z: spin +1 is counterclockwise from above."""
    radius = diameter / 2
    rings = []
    for s in np.linspace(first, last, 12 if last - first > 0.3 else 4):
        c = chord or 0.2 * radius * np.interp(s, (0.1, 0.35, 0.7, 0.95, 1.0), (0.45, 1.0, 0.8, 0.5, 0.2))
        section = aerofoil(c, 0.12) + (c * 0.35, 0.0)
        angle = math.atan2(pitch, 2 * math.pi * s * radius)
        ahead = section[:, 0] * math.cos(angle) - section[:, 1] * math.sin(angle)
        rings.append(np.column_stack([np.full(len(section), s * radius), spin * ahead, section[:, 0] * math.sin(angle) + section[:, 1] * math.cos(angle)]))
    one = loft(rings)
    around = [2 * math.pi * k / count for k in range(count)]
    return np.concatenate([one @ np.array([[math.cos(a), math.sin(a), 0], [-math.sin(a), math.cos(a), 0], [0, 0, 1.0]]) for a in around])


def wing(line: np.ndarray, forward: np.ndarray, chord: float, name: str | None = None) -> np.ndarray:
    """A wing over the points (m, 3) of its quarter-chord line, from the right to the left; forward is the direction of the chord. name: its airfoil."""
    along = np.gradient(line, axis=0)
    up = np.cross(forward, along)
    up /= np.linalg.norm(up, axis=1, keepdims=True)
    section = chord * (airfoil.outline(name, 15) * (-1, 1) + (0.25, 0.0))
    return loft([p + section[:, :1] * forward + section[:, 1:] * u for p, u in zip(line, up)])


def _normals(t: np.ndarray) -> np.ndarray:
    """A normal for each corner: smooth over the triangles there that differ by less than 40 deg."""
    face = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    unit = face / np.linalg.norm(face, axis=1, keepdims=True)
    owner = np.repeat(np.arange(len(t)), 3)
    _, point = np.unique(np.round(t.reshape(-1, 3), 7), axis=0, return_inverse=True)
    order = np.argsort(point.ravel(), kind="stable")
    out = np.empty((len(owner), 3))
    for group in np.split(order, np.flatnonzero(np.diff(point.ravel()[order])) + 1):
        near = unit[owner[group]] @ unit[owner[group]].T > math.cos(math.radians(40))
        out[group] = near @ face[owner[group]]
    return out / np.linalg.norm(out, axis=1, keepdims=True)


def _texture_places(t: np.ndarray, tile, corner=0.0) -> np.ndarray:
    """The texture coordinates (n, 3, 2): the picture comes from the side that the triangle faces, one per tile (x, y, z), the first at corner."""
    side = np.abs(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])).argmax(1)
    q = (t - corner) / np.broadcast_to(tile, 3)
    pick = np.array([[1, 2], [0, 2], [0, 1]])[side]
    return np.take_along_axis(q, pick[:, None, :].repeat(3, 1), 2)


def write_obj(path: Path, t: np.ndarray, tile, corner=0.0) -> None:
    lines = ["mtllib look.mtl", "usemtl look"]  # Gazebo warns about a mesh without a material; the colour comes from the SDF file
    lines += ["v %.5f %.5f %.5f" % tuple(p) for p in t.reshape(-1, 3)]
    lines += ["vt %.4f %.4f" % tuple(p) for p in _texture_places(t, tile, corner).reshape(-1, 2)]
    lines += ["vn %.3f %.3f %.3f" % tuple(p) for p in _normals(t)]
    lines += ["f " + " ".join(f"{k}/{k}/{k}" for k in (i, i + 1, i + 2)) for i in range(1, 3 * len(t), 3)]
    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def write_stl(path: Path, t: np.ndarray) -> None:
    record = np.zeros(len(t), dtype=[("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("more", "<u2")])
    normal = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    record["normal"], record["corners"] = normal / np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12), t
    path.write_bytes(b"ArduMorph".ljust(80) + len(t).to_bytes(4, "little") + record.tobytes())


class Meshes:
    """The mesh files of one model. visual() gives the SDF text and keeps the mesh; write() makes the files."""

    def __init__(self, model: str):
        self.model, self.made, self.textures = model, {}, set()

    def visual(self, name: str, mesh: np.ndarray, look: str | tuple = "carbon", tile=CARBON_TILE, corner=0.0, clear: float = 0.0) -> str:
        """look: a name of LOOKS, or a colour (r, g, b) of a STEP file, whose large mesh goes into a binary STL file."""
        if isinstance(look, tuple):
            colour, texture, metal, rough, file = " ".join(f"{c:.3g}" for c in look), None, 0.1, 0.5, f"{name}.stl"
        else:
            (colour, texture, metal, rough), file = LOOKS[look], f"{name}.obj"
        self.made[file] = mesh, tile, corner
        picture = ""
        if texture:
            self.textures.add(texture)
            picture = f"<albedo_map>model://{self.model}/materials/textures/{texture}</albedo_map>"
        return (
            f'<visual name="{name}">'
            f"<geometry><mesh><uri>model://{self.model}/meshes/{file}</uri></mesh></geometry>"
            + (f"<transparency>{clear}</transparency><cast_shadows>false</cast_shadows>" if clear else "")
            + f"<material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse><specular>0.3 0.3 0.3 1</specular>"
            f"<pbr><metal>{picture}<metalness>{metal}</metalness><roughness>{rough}</roughness></metal></pbr></material>"
            "</visual>"
        )

    def write(self, folder: Path) -> None:
        for part, names in (("meshes", self.made), ("materials/textures", self.textures)):
            if names:
                (folder / part).mkdir(parents=True, exist_ok=True)
        for file, (mesh, *picture) in self.made.items():
            if file.endswith(".stl"):
                write_stl(folder / "meshes" / file, mesh)
            else:
                write_obj(folder / "meshes" / file, mesh, *picture)
        if any(file.endswith(".obj") for file in self.made):
            (folder / "meshes" / "look.mtl").write_text("newmtl look\nKd 0.8 0.8 0.8\n", encoding="ascii")
        for texture in self.textures:
            shutil.copyfile(TEXTURES / texture, folder / "materials" / "textures" / texture)


def rotor(meshes: Meshes, name: str, diameter: float, pitch: float, count: int, spin: int, stator: float, above: bool = False, foot: float | None = None) -> tuple[str, float]:
    """The propeller on its motor in the axes of the rotor link (z is the thrust), and the z of the foot of the motor.

    above: the motor is over the propeller. foot: the smallest z of the foot; the propeller and its motor move up when they must."""
    way, d = "ccw" if spin > 0 else "cw", stator * 1.2
    h, up = max(0.65 * stator, 0.01), 1 if above else -1
    inner, outer = blades(diameter, pitch, count, spin, last=0.9), blades(diameter, pitch, count, spin, first=0.9)
    gap = max(float((up * inner[..., 2]).max()), float((up * outer[..., 2]).max())) + 0.03 * d  # the hub holds the blades clear of the motor
    hub, top = 0.055 * diameter, -up * 0.8 * gap
    end = up * (gap + h)
    move = np.array([0.0, 0.0, 0.0 if foot is None else max(0.0, foot - end)])
    base = [(up * (gap + z), r) for z, r in ((0, 0.3 * d), (0.02 * h, 0.46 * d), (0.12 * h, 0.5 * d), (0.8 * h, 0.5 * d), (0.82 * h, 0.4 * d), (h, 0.4 * d))]
    band = [(up * (gap + z), r) for z, r in ((0.3 * h, 0.5 * d), (0.3 * h, 0.51 * d), (0.45 * h, 0.51 * d), (0.45 * h, 0.5 * d))]
    parts = (
        ("blades", np.concatenate([inner, turned([(up * gap, hub), (0.8 * top, hub), (top, 0.8 * hub)])]), "carbon", 0.0),
        ("tips", outer, way, 0.0),
        ("motor", turned(base), "black", 0.0),
        ("band", turned(band), way, 0.0),
        ("nut", turned([(up * gap, 0.09 * d), (top - up * 0.2 * d, 0.09 * d), (top - up * 0.25 * d, 0.05 * d)]), "metal", 0.0),
        ("disc", turned([(-0.0005, diameter / 2), (0.0005, diameter / 2)]), "black", 0.93),
    )
    return "".join(meshes.visual(f"{name}_{part}", mesh + move, look, clear=clear) for part, mesh, look, clear in parts), end + move[2]


def heli_rotor(meshes: Meshes, name: str, diameter: float, count: int, spin: int, chord: float, height: float) -> str:
    """Blades of constant chord with a small pitch angle, on a metal head. spin: as in blades()."""
    hub = 0.03 * diameter
    return "".join((
        meshes.visual(f"{name}_blades", blades(diameter, 0.2 * diameter, count, spin, last=0.93, chord=chord) + (0, 0, height), "carbon"),
        meshes.visual(f"{name}_tips", blades(diameter, 0.2 * diameter, count, spin, first=0.93, chord=chord) + (0, 0, height), "orange"),
        meshes.visual(f"{name}_head", np.concatenate([turned([(-0.6 * hub, hub), (0.6 * hub, hub)])] + [
            tube((0, 0, 0), (0.12 * diameter * math.cos(a), 0.12 * diameter * math.sin(a), 0), 0.8 * hub) for a in np.arange(count) * 2 * math.pi / count]) + (0, 0, height), "metal"),
        meshes.visual(f"{name}_disc", turned([(-0.0005, diameter / 2), (0.0005, diameter / 2)]) + (0, 0, height), "black", clear=0.93),
    ))


def arm(foot: np.ndarray, wings: list, body, width: float) -> np.ndarray:
    """The tube that holds a motor, from the body; on an aircraft with wings, from the nearest large wing when the motor is beside the body.
    To a wing above the motor, the tube is level out of the propeller disc, then it goes up.

    wings: (quarter-chord line from right to left, chord direction, chord) of each wing."""
    start = np.array([0.0, 0.0, min(max(foot[2], -0.3 * body[2]), 0.3 * body[2])])
    if wings and abs(foot[1]) > 0.6 * body[1]:
        area = [np.linalg.norm(line[0] - line[-1]) * chord for line, _, chord in wings]
        level = [np.array([np.interp(foot[1], line[:, 1], line[:, k]) for k in range(3)])  # the place beside the motor, or the tip
                 for (line, _, _), a in zip(wings, area) if a > 0.5 * max(area)]  # not a tail
        start = min(level, key=lambda p: np.linalg.norm(p - foot))
        if start[2] > foot[2] and np.linalg.norm(start[:2] - foot[:2]) > width:
            corner = np.array([start[0], start[1], foot[2]])
            return np.concatenate([tube(corner, foot, width, 0.8 * width), tube(corner - (0, 0, 0.4 * width), start, width)])
    if np.linalg.norm(foot - start) < width:  # the motor is on the body or on the wing
        start = foot - (width, 0.0, 0.0)
    return tube(start, foot, width, 0.8 * width)


def struts(meshes: Meshes, wings: list, body, tail_x: float | None) -> list:
    """Two tubes to each wing that does not touch the rest of the aircraft, from the nearest part that is already on the body.

    The body is the root. The nearest wing joins first, so a tailplane can sit on a fin, and the fin on the boom. wings: as in arm()."""
    core = 0.3 * np.asarray(body, float)
    def plate(line, forward, chord, first, last):
        return (line[:, None] + np.linspace(0.25 - first, 0.25 - last, 5)[:, None] * chord * forward).reshape(-1, 3)

    def link(points, joined):
        """The shortest way to the joined parts: (length, start, end). In a tie, the point nearest to the centre line."""
        starts = [np.clip(points, -core, core)]
        if tail_x is not None:
            starts.append(np.column_stack([np.clip(points[:, 0], tail_x, 0.0), np.zeros((len(points), 2))]))
        for other in joined:
            starts.append(other[np.linalg.norm(points[:, None] - other, axis=2).argmin(1)])
        length, k, i = min((np.linalg.norm(points[i] - s[i]) + 1e-3 * abs(points[i, 1]), k, i) for k, s in enumerate(starts) for i in range(len(points)))
        return length, starts[k][i], points[i]

    todo, joined, tubes = [(plate(*w, 0.05, 0.95), w) for w in wings], [], []
    while todo:
        points, w = todo.pop(min(range(len(todo)), key=lambda k: link(todo[k][0], joined)[0]))
        if link(points, joined)[0] > 0.002:
            for part in ((0.1, 0.35), (0.55, 0.8)):
                _, start, end = link(plate(*w, *part), joined)
                tubes.append(tube(start, end, max(0.055 * w[2], 0.006)))  # a short tube is inside the wing
        joined.append(points)
    return [meshes.visual("struts", np.concatenate(tubes), "carbon")] if tubes else []


def wheels(meshes: Meshes, places, radius: float, body) -> list:
    """A wheel at each place, with a leg to the body."""
    tyre = turned([(-0.3 * radius, 0.8 * radius), (-0.2 * radius, radius), (0.2 * radius, radius), (0.3 * radius, 0.8 * radius)])[:, :, [0, 2, 1]][:, ::-1]  # the axle is y
    legs = [tube(np.asarray(p), np.clip(p, *np.outer((-0.3, 0.3), body)), 0.3 * radius) for p in places]
    return [meshes.visual("wheels", np.concatenate([tyre + np.asarray(p) for p in places]), "black"), meshes.visual("legs", np.concatenate(legs), "metal")]


def landing_gear(meshes: Meshes, body, ground: float) -> list:
    """Two skids from the body to the ground."""
    drop = -0.5 * body[2] - ground
    if drop < 0.02:
        return []
    d = min(max(0.06 * body[0], 0.005), 0.4 * drop)
    y, out, x = 0.42 * body[1], 0.35 * drop, 0.32 * body[0]
    legs = [tube((sx * x, sy * 0.25 * body[1], -0.25 * body[2]), (sx * x, sy * (y + out), ground + d / 2), 0.8 * d) for sx in (1, -1) for sy in (1, -1)]
    skids = [tube((-0.6 * body[0], sy * (y + out), ground + d / 2), (0.6 * body[0], sy * (y + out), ground + d / 2), d) for sy in (1, -1)]
    return [meshes.visual("legs", np.concatenate(legs), "carbon"), meshes.visual("skids", np.concatenate(skids), "black")]


def battery(meshes: Meshes, size, at) -> list:
    size, at = np.asarray(size, float), np.asarray(at, float)
    strap = block((0.12 * size[0], 1.03 * size[1], 1.03 * size[2])) + at
    return [meshes.visual("battery", block(size, 0.25) + at, "battery", tile=size, corner=at - size / 2),  # the picture covers each side once
            meshes.visual("battery_strap", strap, "orange")]


def copter_body(meshes: Meshes, spec, battery_at) -> list:
    """Two carbon plates on metal posts, the electronics between them, a GPS receiver, and a camera and an orange stripe at the nose."""
    x, y, z = (float(v) for v in spec.body_size)
    t = min(max(0.015 * x, 0.0015), 0.3 * z)
    plates = [turned([(h - t / 2, 0.5), (h + t / 2, 0.5)], 6.0, (x, y)) for h in (0.5 * z - t / 2, t / 2 - 0.5 * z)]
    r = 0.02 * min(x, y)
    posts = [tube((a * 0.4 * x, b * 0.38 * y, -0.5 * z + t), (a * 0.4 * x, b * 0.38 * y, 0.5 * z - t), 2 * r) for a in (1, -1) for b in (1, -1)]
    eye = min(0.12 * x, 0.25 * y, 0.45 * z, 0.035)
    out = [
        meshes.visual("plates", np.concatenate(plates), "carbon"),
        meshes.visual("posts", np.concatenate(posts), "metal"),
        meshes.visual("nose", block((0.05 * x, 0.6 * y, 1.3 * t)) + (0.44 * x, 0, 0.5 * z), "orange"),
        meshes.visual("camera", np.concatenate([block((eye, 1.2 * eye, eye)) + (0.5 * x, 0, 0), tube((0.46 * x, 0, -0.5 * z), (0.46 * x, 0, 0.5 * z), 0.3 * eye),
                                                tube((0.5 * x, 0, 0), (0.5 * x + 0.8 * eye, 0, 0), 0.7 * eye)]), "black"),
    ]
    if abs(battery_at[2]) > 0.5 * (z + float(spec.battery_size[2])) - 0.3 * z:  # the battery is not between the plates
        out.append(meshes.visual("electronics", block((0.5 * x, 0.55 * y, 0.5 * z)), "green"))
    gps = np.array([-0.3 * x, 0.0, 0.5 * z])
    top = battery_at[2] + 0.5 * float(spec.battery_size[2])
    if top < 0.5 * z + 0.002:  # room on the upper plate
        r = 0.13 * y
        out.append(meshes.visual("gps", turned([(0, 0.9 * r), (0.25 * r, r), (0.5 * r, r), (0.7 * r, 0.7 * r)]) + gps + (0, 0, 0.5 * z), "white"))
        out.append(meshes.visual("gps_mast", tube(gps, gps + (0, 0, 0.5 * z), 0.4 * r), "carbon"))
    return out


def mount(meshes: Meshes, body, payload_size, payload_at, name: str = "payload_mount") -> list:
    """Two posts that hold a payload or a battery below or above the body."""
    z, h = float(payload_at[2]), 0.5 * float(payload_size[2])
    side, r = (1 if z > 0 else -1), 0.06 * float(min(payload_size[:2]))
    if abs(z) - h <= 0.3 * body[2] and max(np.abs(payload_at[:2]) - 0.5 * np.asarray(payload_size[:2]) - 0.5 * np.asarray(body[:2])) <= 0:
        return []
    posts = [tube((payload_at[0] + k * 0.25 * payload_size[0], payload_at[1], z), (np.clip(payload_at[0] + k * 0.25 * payload_size[0], -0.3 * body[0], 0.3 * body[0]), 0, 0.3 * side * body[2]), 2 * r)
             for k in (1, -1)]
    return [meshes.visual(name, np.concatenate(posts), "metal")]


def fuselage(meshes: Meshes, size, battery_size, battery_at, tail_x: float | None, upright: bool = False) -> list:
    """A smooth body with the battery in it, and a carbon boom to a tail that is behind it. upright: the nose points up (a tailsitter)."""
    turn = np.array([[0, 0, -1.0], [0, 1, 0], [1, 0, 0]]) if upright else np.eye(3)  # from the axes of the skin to the axes of the vehicle
    battery_at = battery_at @ turn
    size, battery_size = (np.abs(np.asarray(v, float) @ turn) for v in (size, battery_size))
    x, y, z = (float(v) for v in size)
    high = max(0.5 * z, float(battery_at[2]) + 0.62 * float(battery_size[2]))
    low = min(-0.5 * z, float(battery_at[2]) - 0.62 * float(battery_size[2]))
    y, z, middle = max(y, 1.2 * float(battery_size[1])), high - low, 0.5 * (high + low)
    stations = ((0.5, 0.12), (0.47, 0.42), (0.4, 0.7), (0.25, 0.95), (0.05, 1.0), (-0.2, 0.93), (-0.4, 0.65), (-0.5, 0.35))

    def skin(part, wider):
        return loft([np.column_stack([np.full(32, s * x * wider), oval(0.5 * y * k * wider, 0.5 * z * k * wider, 2.8)]) + (0, 0, middle * min(1, 1.2 - 2.4 * abs(s))) for s, k in part])

    out = [meshes.visual("body", skin(stations, 1.0) @ turn.T, "white"), meshes.visual("nose", skin(stations[:3], 1.02) @ turn.T, "orange")]
    if tail_x is not None:
        out.append(meshes.visual("boom", tube((-0.35 * x, 0, 0), (tail_x, 0, 0), max(0.25 * min(y, z), 0.008)), "carbon"))
    return out
