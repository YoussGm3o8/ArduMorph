"""The airfoil table ardumorph/data/airfoils.json: XFOIL on the NACA shapes of ardumorph/airfoil.py.

    XFOIL=/path/to/xfoil python bench/airfoils.py --jobs 12 --out runs/airfoils

Each polar is one line in OUT/polars.jsonl: a polar that is there is not calculated again. nCrit 7 (outdoor air), Mach 0.
A symmetrical airfoil has a zero-lift angle and a moment of zero. A point where XFOIL did not converge takes the values of its neighbours: about 1 of 7, most of them thin airfoils. Below a Reynolds number of 50,000, XFOIL converges too seldom."""

import argparse
import itertools
import json
import multiprocessing
import os
import subprocess
import tempfile
from pathlib import Path

import numpy as np

from ardumorph import airfoil

REYNOLDS = [50_000, 75_000, 100_000, 150_000, 200_000, 300_000, 500_000, 1_000_000, 3_000_000]
THICKNESS = [0.06, 0.09, 0.12, 0.15, 0.18, 0.21, 0.24]
FAMILIES = {"4": ([0.0, 0.02, 0.04, 0.06], [0.2, 0.3, 0.4, 0.5, 0.6]), "5": ([0, 2, 4], [1, 2, 3, 4, 5]), "5r": ([0, 2], [2, 3, 4, 5])}


def polar(job):
    family, camber, position, thickness, reynolds = job
    points = airfoil.section(airfoil.Naca("", family, camber, position, thickness), 100)
    rows = {}
    with tempfile.TemporaryDirectory() as folder:
        Path(folder, "foil.dat").write_text("foil\n" + "\n".join(f"{x:.6f} {z:.6f}" for x, z in points) + "\n")
        for last, step in ((24, 0.5), (-8, -0.5)):  # up and down from 0 deg
            text = (f"PLOP\nG F\n\nLOAD foil.dat\nfoil\nPANE\nOPER\nVISC {reynolds}\nVPAR\nN 7\n\nITER 60\nPACC\np{last}.txt\n\nASEQ 0 {last} {step}\nPACC\n\nQUIT\n")
            try:
                subprocess.run([os.environ["XFOIL"]], input=text, text=True, capture_output=True, cwd=folder, timeout=40)
            except subprocess.TimeoutExpired:
                pass
            out = Path(folder, f"p{last}.txt")
            for line in out.read_text().splitlines()[12:] if out.exists() else ():
                alpha, cl, _, _, cm = map(float, line.split()[:5])
                rows[alpha] = (alpha, cl, cm)
    return {"job": job, "polar": sorted(rows.values())}


def values(rows) -> list:
    """Zero-lift angle, largest lift coefficient and moment at zero lift; NaN where the polar does not show it."""
    if len(rows) < 12:
        return [np.nan] * 3
    a, cl, cm = np.array(rows).T
    line = (a >= -6) & (a <= 4)
    peak = int(np.argmax(cl))
    top = cl[peak] if a[-1] > a[peak] + 0.4 else np.nan  # the polar goes on after the stall
    if line.sum() < 10:
        return [np.nan, top, np.nan]
    slope, start = np.polyfit(a[line], cl[line], 1)
    return [-start / slope, top, float(np.interp(-start / slope, a, cm))]


def fill(grid: np.ndarray) -> tuple[np.ndarray, int]:
    """Each NaN becomes the interpolation over the Reynolds number, then over the thickness."""
    missing = int(np.isnan(grid).any(-1).sum())
    for axis in (3, 2):
        moved = np.moveaxis(grid, axis, -1)
        for index in np.ndindex(moved.shape[:-1]):
            row = moved[index]
            good = np.isfinite(row)
            if good.any() and not good.all():
                row[~good] = np.interp(np.flatnonzero(~good), np.flatnonzero(good), row[good])
    return grid, missing


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    saved = a.out / "polars.jsonl"
    done = {tuple(r["job"]): r["polar"] for r in map(json.loads, saved.read_text().splitlines())} if saved.exists() else {}
    jobs = [(f, c, p, t, r) for f, (cambers, positions) in FAMILIES.items() for c, p, t, r in itertools.product(cambers, positions, THICKNESS, REYNOLDS)
            if c or (f, p) == ("4", 0.4)]  # one symmetrical airfoil for all
    with multiprocessing.Pool(a.jobs) as pool, open(saved, "a") as f:
        for row in pool.imap_unordered(polar, [j for j in jobs if j not in done]):
            done[tuple(row["job"])] = row["polar"]
            f.write(json.dumps(row) + "\n")
            f.flush()
    families = {}
    for name, (cambers, positions) in FAMILIES.items():
        grid = np.array([[[[values(done[(name, c, p, t, r) if c else ("4", 0.0, 0.4, t, r)]) for r in REYNOLDS] for t in THICKNESS] for p in positions] for c in cambers])
        grid, missing = fill(grid)
        grid[0, ..., [0, 2]] = 0.0
        print(f"family {name}: {grid[..., 0].size} points, {missing} from their neighbours")
        families[name] = {"camber": cambers, "position": positions, "values": np.round(grid, 3).tolist()}
    text = json.dumps({"source": "XFOIL 6.99, nCrit 7, Mach 0 (bench/airfoils.py). Values: zero-lift angle (deg), largest lift coefficient, moment about the quarter chord",
                       "reynolds": REYNOLDS, "thickness": THICKNESS, "families": families}, separators=(",", ":"))
    Path(airfoil.__file__).with_name("data").joinpath("airfoils.json").write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
