"""Airfoil data for a wing: the zero-lift angle, the largest lift coefficient and the pitching moment, over the Reynolds number.

data/airfoils.json has values from XFOIL polars. Another airfoil needs no entry: the specification takes the three values of its polar."""

import json
import math
from functools import lru_cache
from importlib import resources

import numpy as np

VISCOSITY = 1.46e-5  # m^2/s, air at 15 deg C


@lru_cache(maxsize=1)
def table() -> dict:
    return json.loads(resources.files("ardumorph").joinpath("data/airfoils.json").read_text(encoding="utf-8"))


def find(name) -> str | None:
    """The name in the table, or None: "naca 4412" is NACA4412."""
    key = "".join(str(name).split()).upper()
    return next((x for x in table() if x.upper() == key), None)


def at(name: str, reynolds: float) -> tuple[float, float, float]:
    """Zero-lift angle (deg), largest lift coefficient and pitching moment about the quarter chord. Outside the table: the nearest value."""
    rows = np.array(table()[name]["rows"])
    return tuple(float(np.interp(math.log(reynolds), np.log(rows[:, 0]), rows[:, i])) for i in (1, 2, 3))
