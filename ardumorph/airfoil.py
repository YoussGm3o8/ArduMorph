"""NACA 4-digit and 5-digit airfoils from their number: the shape, and the zero-lift angle, the largest lift coefficient and the pitching moment.

The shape is the NACA formula. The other values come from data/airfoils.json: XFOIL on these shapes (bench/airfoils.py), interpolated
over the camber, the thickness and the Reynolds number. An airfoil without a NACA number takes the three values of its polar in the specification."""

import json
import math
import re
from dataclasses import dataclass
from functools import lru_cache
from importlib import resources

import numpy as np

VISCOSITY = 1.46e-5  # m^2/s, air at 15 deg C
RANGE = "a camber of 0 to 6 % at 20 to 60 % of the chord (4 digits) or a second digit of 1 to 5 (5 digits), and a thickness of 6 to 24 %"
# 5 digits, second and third digit: (end of the curved part, k1) for a design lift coefficient of 0.3; reflex camber lines: and k2 / k1
FIVE = {"10": (0.0580, 361.400), "20": (0.1260, 51.640), "30": (0.2025, 15.957), "40": (0.2900, 6.643), "50": (0.3910, 3.230),
        "21": (0.1300, 51.990, 0.000764), "31": (0.2170, 15.793, 0.00677), "41": (0.3180, 6.520, 0.0303), "51": (0.4410, 3.191, 0.1355)}


@dataclass(frozen=True)
class Naca:
    """family "4": camber and position in fractions of the chord. "5" and "5r" (reflex): camber is the first digit, position the second."""

    name: str
    family: str
    camber: float
    position: float
    thickness: float  # fraction of the chord


def find(name) -> Naca | None:
    """The airfoil of a name as "NACA 4412", "naca23012" or "0012". None: not a NACA 4- or 5-digit airfoil in RANGE."""
    match = re.fullmatch(r"(?:NACA)?-?(\d{4,5})", "".join(str(name).split()).upper())
    if match is None:
        return None
    digits, thickness = match[1], int(match[1][-2:]) / 100
    if not 0.06 <= thickness <= 0.24:
        return None
    first, second = int(digits[0]), int(digits[1])
    if len(digits) == 4:
        good = (first == 0 and second == 0) or (1 <= first <= 6 and 2 <= second <= 6)
        return Naca("NACA" + digits, "4", first / 100, second / 10, thickness) if good else None
    reflex = digits[2] == "1"
    good = digits[1:3] in FIVE and (first == 2 if reflex else 1 <= first <= 4)
    return Naca("NACA" + digits, "5r" if reflex else "5", first, second, thickness) if good else None


def camber_line(foil: Naca, x: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Height and slope of the camber line at x (0 at the leading edge, 1 at the trailing edge)."""
    if foil.camber == 0:
        return np.zeros_like(x), np.zeros_like(x)
    if foil.family == "4":
        m, p = foil.camber, foil.position
        side = np.where(x < p, p, 1 - p) ** 2
        return m / side * np.where(x < p, 2 * p * x - x**2, 1 - 2 * p + 2 * p * x - x**2), 2 * m / side * (p - x)
    r, k1, *more = FIVE[f"{foil.position:.0f}{1 if foil.family == '5r' else 0}"]
    k1 = k1 * foil.camber / 2 / 6
    if more:
        k = more[0]
        line = lambda c, dx: c - k * (1 - r) ** 3 * x - r**3 * x + r**3 if dx == 0 else c - k * (1 - r) ** 3 - r**3
        ahead, behind = (x - r) ** 3, k * (x - r) ** 3
        slope_ahead, slope_behind = 3 * (x - r) ** 2, 3 * k * (x - r) ** 2
        return k1 * np.where(x < r, line(ahead, 0), line(behind, 0)), k1 * np.where(x < r, line(slope_ahead, 1), line(slope_behind, 1))
    return (k1 * np.where(x < r, x**3 - 3 * r * x**2 + r**2 * (3 - r) * x, r**3 * (1 - x)),
            k1 * np.where(x < r, 3 * x**2 - 6 * r * x + r**2 * (3 - r), -(r**3)))


def section(foil: Naca, points: int = 30) -> np.ndarray:
    """The outline (2 points - 1, 2) for a chord of 1: from the trailing edge over the top to the leading edge, and back below. z is up."""
    x = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, points))
    half = 5 * foil.thickness * (0.2969 * np.sqrt(x) - 0.126 * x - 0.3516 * x**2 + 0.2843 * x**3 - 0.1015 * x**4)
    z, slope = camber_line(foil, x)
    turn = np.arctan(slope)
    top = np.column_stack([x - half * np.sin(turn), z + half * np.cos(turn)])
    bottom = np.column_stack([x + half * np.sin(turn), z - half * np.cos(turn)])
    return np.concatenate([top[::-1], bottom[1:]])


def outline(name: str | None, points: int = 30) -> np.ndarray:
    """The section of a wing: its airfoil, or NACA 0012 for a wing without one or with one that is not a NACA airfoil."""
    return section(find(name) or find("0012"), points)


@lru_cache(maxsize=1)
def table() -> dict:
    return json.loads(resources.files("ardumorph").joinpath("data/airfoils.json").read_text(encoding="utf-8"))


def _between(axis: list, value: float) -> list[tuple[int, float]]:
    """The indices and the weights of the linear interpolation at value. Outside the axis: its end."""
    at = float(np.interp(value, axis, range(len(axis))))
    low = min(int(at), len(axis) - 2)
    return [(low, 1 - at + low), (low + 1, at - low)]


def at(foil: Naca, reynolds: float) -> tuple[float, float, float]:
    """Zero-lift angle (deg), largest lift coefficient and pitching moment about the quarter chord. Outside the table: the nearest value."""
    data = table()
    grid = data["families"][foil.family]
    values = np.array(grid["values"])  # camber, position, thickness, Reynolds number, value
    axes = ((grid["camber"], foil.camber), (grid["position"], foil.position), (data["thickness"], foil.thickness),
            ([math.log(r) for r in data["reynolds"]], math.log(reynolds)))
    for axis, value in axes:
        values = sum(weight * values[i] for i, weight in _between(axis, value))
    return tuple(float(x) for x in values)
