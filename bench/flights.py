"""Fly fixed vehicle sets in SITL and write one JSONL row per flight. Restartable.

    python bench/flights.py --set smoke --plant calm --out runs/smoke
    python bench/flights.py --set scorecard --plant calm,gust --method ardumorph,quicktune,autotune --seeds 0,1 --out runs/sc --jobs 4
    python bench/flights.py --table runs/smoke

Sets: smoke (quad5, quad10, hexa15), scorecard (the five examples of docs/results.md section 1), random100 (the 100 random
multirotors of section 1, generator seed 12345). Plants: calm (gust 0), gust (default gust 0.05) and quiet (the same airframe
errors with no gust, gyro noise or vibration: the chirps read the true margins of the gust and calm flights). Methods: ardumorph,
quicktune, autotune, qt_at (QuickTune then AutoTune, as docs/results.md section 1). The firmware tuners start from the
prop-size rules and tune at maximum mass.
A flight is done when its row is in OUT/flights.jsonl: a rerun skips it. A row with an error that is not a refusal runs again.
Needs ARDUMORPH_SITL_BIN and a Linux shell (WSL on Windows). Each job uses its own SITL instance: INSTANCE + job number.
"""
import argparse
import json
import math
import multiprocessing
import os
import shutil
import statistics
import subprocess
import sys
import time
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NAMES = ("quad5", "quad10", "hexa15", "x8_coax", "deadcat7")  # the order sets the plant seeds: do not change it
SETS = {"smoke": NAMES[:3], "scorecard": NAMES}
PLANTS = {"calm": {"gust": 0.0}, "gust": {}, "quiet": {"gust": 0.0, "noise": 0.0, "vibration": 0.0}}  # changes to sitl.Rough
PM_LIMIT, GM_LIMIT = 45.0, 6.0  # deg, dB: the target of docs/results.md
AXES = ("roll", "pitch", "yaw")


def _check_checkout():
    """The WSL venv has an editable install of the main checkout: a worktree must not measure that code."""
    import ardumorph

    if not Path(ardumorph.__file__).resolve().is_relative_to(ROOT):
        sys.exit(f"ardumorph is imported from {ardumorph.__file__}, not from {ROOT}: set PYTHONPATH={ROOT}")


def vehicles(set_name: str) -> list:
    """(name, k, spec): k sets the plant seed. The random set is the generator of the 100-vehicle table."""
    from ardumorph import surrogate
    from ardumorph.physics import analyze
    from ardumorph.spec import SpecError, load_spec, parse_spec

    if set_name != "random100":
        return [(n, k, lambda n=n: load_spec(ROOT / f"examples/{n}.toml")) for k, n in enumerate(SETS[set_name])]
    import numpy as np

    rng, specs = np.random.default_rng(12345), []
    while len(specs) < 100:
        d = surrogate.sample_spec(rng)
        try:
            analyze(parse_spec(d))
            specs.append(d)
        except SpecError:
            pass
    return [(f"v{i:03d}", i, lambda i=i, d=d: parse_spec(d | {"name": f"v{i:03d}_{d['name']}"})) for i, d in enumerate(specs)]


def plant_seed(set_name: str, k: int, seed: int) -> int:
    """The seeds of the saved flights: scorecard 10000 + 10 * (10 * seed + k), random100 10 * vehicle (seed 0)."""
    return 10000 + 10 * (10 * seed + k) if set_name != "random100" else 10 * k + 100003 * seed


def fly(job: dict, instance: int, out: Path) -> dict:
    from ardumorph import sitl, validate
    from ardumorph.predict import predict
    from ardumorph.spec import SpecError, TuneError

    row = {k: job[k] for k in ("vehicle", "seed", "plant", "method")} | {"commit": job["commit"]}
    t, run = time.time(), out / "run" / f"{job['vehicle']}_{job['seed']}_{job['plant']}_{job['method']}"
    try:
        prediction = predict(job["make"]())
        rough = sitl.Rough(seed=job["plant_seed"], **PLANTS[job["plant"]])
        m = validate.run(prediction, run, job["method"], instance, rough=rough)
        pm = {a: [m[f"pm_{c}_{a}"] for c in ("max", "min")] for a in AXES}
        gm = {a: [m[f"gm_{c}_{a}"] for c in ("max", "min")] for a in AXES}
        flat_pm, flat_gm = [x for v in pm.values() for x in v], [x for v in gm.values() for x in v]
        low_pm, low_gm = (min((x for x in v if not math.isnan(x)), default=math.nan) for v in (flat_pm, flat_gm))
        unmeasured = sum(math.isnan(x) for x in flat_pm + flat_gm)  # an axis that noise hides: no verdict on it
        row |= {"pm": pm, "gm": gm, "pm_min": low_pm, "gm_min": low_gm, "unmeasured": unmeasured,
                "met": not unmeasured and low_pm >= PM_LIMIT and low_gm >= GM_LIMIT, "settle_s": m["drop_settle_s"],
                "attitude": {c: m[f"attitude_{c}"] for c in ("max", "min")}}
    except (TuneError, SpecError) as e:  # a refusal is a result
        row |= {"met": False, "error": f"refused {type(e).__name__}: {e}"[:300]}
    except Exception as e:
        row |= {"met": False, "error": f"{type(e).__name__}: {e}"[:300]}
    if not job.get("keep"):
        shutil.rmtree(run, ignore_errors=True)
    return row | {"seconds": round(time.time() - t)}


def worker(jobs: list, instance: int, out: Path):
    import torch

    torch.set_num_threads(4)
    for job in jobs:
        row = fly(job, instance, out)
        with open(out / "flights.jsonl", "a") as f:  # one short line per append: safe with several workers
            f.write(json.dumps(row, default=float) + "\n")
        print(json.dumps(row, default=float)[:200], flush=True)


def key(r):
    return r["vehicle"], r["seed"], r["plant"], r["method"]


def finished(out: Path) -> set:
    path = out / "flights.jsonl"
    rows = [json.loads(x) for x in path.read_text().splitlines() if x.strip()] if path.exists() else []
    return {key(r) for r in rows if "error" not in r or r["error"].startswith("refused")}


def commit() -> str:
    """Short sha of HEAD, plus +dirty. A worktree made on Windows has no usable git in WSL: set COMMIT there."""
    if os.environ.get("COMMIT"):
        return os.environ["COMMIT"]
    sha = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    dirty = subprocess.run(["git", "status", "--porcelain", "-uno"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    return sha + ("+dirty" if dirty else "") if sha else "unknown"


def _finite(values) -> list:
    return [x for x in values if not math.isnan(x)]


def _worst_median(x: list) -> str:
    return f"{min(x):.1f} / {statistics.median(x):.1f}" if x else "-"


def _spread(x: list) -> str:
    return f"{max(x) - min(x):.1f}" if len(x) > 1 else "-"


def table(out: Path, exclude=()):
    """exclude: "vehicle" or "vehicle:plant" items that no method can fly (a seed that cannot take off), left out of the counts."""
    rows = [json.loads(x) for x in (out / "flights.jsonl").read_text().splitlines() if x.strip()]
    last = {key(r): r for r in rows if r["vehicle"] not in exclude and f"{r['vehicle']}:{r['plant']}" not in exclude}
    groups, spread = defaultdict(list), defaultdict(list)
    for r in last.values():
        groups[r["plant"], r["method"]].append(r)
        if "error" not in r:
            spread[r["vehicle"], r["plant"], r["method"]].append(r)
    print("| Plant | Method | Flights | Completed | Both limits met | Met where measured, an axis not measured "
          "| Lowest PM worst / median (deg) | Lowest GM worst / median (dB) |")
    print("|---|---|---:|---:|---:|---:|---:|---:|")
    for (plant, method), rs in sorted(groups.items()):
        ok = [r for r in rs if "error" not in r and not math.isnan(r["pm_min"])]
        pm, gm = _finite(r["pm_min"] for r in ok), _finite(r["gm_min"] for r in ok)  # noise can hide the axes of one margin only
        stats = f"{_worst_median(pm)} | {_worst_median(gm)}"
        partial = sum(bool(r.get("unmeasured")) and r["pm_min"] >= PM_LIMIT and r["gm_min"] >= GM_LIMIT for r in ok)
        print(f"| {plant} | {method} | {len(rs)} | {len(ok)} | {sum(r['met'] for r in rs)} / {len(rs)} | {partial} | {stats} |")
    print("\nSeed spread of the lowest margin (max - min over the seeds of a vehicle). FLAKY: the seeds cross a limit.\n")
    print("| Vehicle | Plant | Method | Seeds | PM spread (deg) | GM spread (dB) | |")
    print("|---|---|---|---:|---:|---:|---|")
    for (v, plant, method), rs in sorted(spread.items()):
        if len(rs) < 2:
            continue
        pm, gm = _finite(r["pm_min"] for r in rs), _finite(r["gm_min"] for r in rs)
        flaky = (pm and min(pm) < PM_LIMIT <= max(pm)) or (gm and min(gm) < GM_LIMIT <= max(gm))
        print(f"| {v} | {plant} | {method} | {len(rs)} | {_spread(pm)} | {_spread(gm)} | {'FLAKY' if flaky else ''} |")


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set", choices=("smoke", "scorecard", "random100"))
    ap.add_argument("--plant", default="calm", help="calm, gust, quiet, separated by commas")
    ap.add_argument("--method", default="ardumorph", help="ardumorph, quicktune, autotune, qt_at, separated by commas")
    ap.add_argument("--seeds", default="0")
    ap.add_argument("--vehicles", help="only these vehicles of the set, separated by commas")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--instance", type=int, default=70, help="SITL instance of job 0; job n uses this + n")
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--keep", action="store_true", help="keep the run folder of each flight (log, about 50 MB) in OUT/run")
    ap.add_argument("--table", type=Path, help="print the summary of this output folder and exit")
    ap.add_argument("--exclude", default="", help="with --table: vehicle or vehicle:plant items to leave out, separated by commas")
    a = ap.parse_args(argv)
    if a.table:
        return table(a.table, set(filter(None, a.exclude.split(","))))
    if not (a.set and a.out):
        ap.error("--set and --out are required")
    _check_checkout()
    a.out.mkdir(parents=True, exist_ok=True)
    done, sha, todo, vs = finished(a.out), commit(), [], vehicles(a.set)
    for seed in map(int, a.seeds.split(",")):
        for plant in a.plant.split(","):
            for method in a.method.split(","):
                for name, k, make in vs:
                    if (a.vehicles and name not in a.vehicles.split(",")) or (name, seed, plant, method) in done:
                        continue
                    todo.append({"vehicle": name, "seed": seed, "plant": plant, "method": method, "commit": sha, "make": make, "keep": a.keep,
                                 "plant_seed": plant_seed(a.set, k, seed)})
    print(f"{len(todo)} flights to fly, {len(done)} done", file=sys.stderr)
    if a.jobs == 1:
        return worker(todo, a.instance, a.out)
    procs = [multiprocessing.get_context("fork").Process(target=worker, args=(todo[w :: a.jobs], a.instance + w, a.out)) for w in range(a.jobs)]
    for p in procs:
        p.start()
    for p in procs:
        p.join()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
