"""Fly fixed vehicle sets in SITL and write one JSONL row per flight. Restartable.

    python bench/flights.py --set smoke --plant calm --out runs/smoke
    python bench/flights.py --set scorecard --plant calm,gust --method ardumorph,quicktune,autotune --seeds 0,1 --out runs/sc --jobs 4
    python bench/flights.py --table runs/smoke

Sets: smoke (quad5, quad10, hexa15), scorecard (the five examples of docs/results.md section 1), frames (the other vehicle classes, for maiden), wings (for cruise), random100 (the 100 random
multirotors of section 1, generator seed 12345). Plants: calm (gust 0), gust (default gust 0.05) and quiet (the same airframe
errors with no gust, gyro noise or vibration: the chirps read the true margins of the gust and calm flights). reread: the calibration hover
is in the gust plant and the test flight in the quiet plant: the true margins of a calibrated tune of the gust plant. Methods: ardumorph,
quicktune, autotune, qt_at (QuickTune then AutoTune, as docs/results.md section 1). The firmware tuners start from the
prop-size rules and tune at maximum mass. first: the first-flight tune. maiden: only the first hover of docs/flight-test.md with the
first-flight tune, no chirps; the row tells if the vehicle fell. calibrated: that hover, `calibrate` with its log, and the test flight
of the new tune. sport: the same with the sport profile. cruise: for the vehicles with a wing, a normal flight with the guard on: transition to FBWB, 30 s of cruise with quick
sticks, and back to the hover. The tune is the calibrated one of the hover. A plane has no hover: it flies the tune of its specification.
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
import tomllib
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NAMES = ("quad5", "quad10", "hexa15", "x8_coax", "deadcat7")  # the order sets the plant seeds: do not change it
SETS = {"smoke": NAMES[:3], "scorecard": NAMES,
        # the other vehicle classes: for the method maiden only (the chirps of the other methods need a multirotor)
        "frames": ("tricopter", "y6", "tquad", "single", "coax", "bicopter", "heli500", "quadplane", "tiltrotor", "tricopter_tiltrotor", "bicopter_tiltrotor", "wing45", "tandem",
                   "heli_tandem", "tailsitter"),
        "wings": ("plane", "flying_wing", "quadplane", "tiltrotor", "tricopter_tiltrotor", "bicopter_tiltrotor", "wing45", "tandem", "tailsitter")}
PLANTS = {"calm": {"gust": 0.0}, "gust": {}, "quiet": {"gust": 0.0, "noise": 0.0, "vibration": 0.0}}  # changes to sitl.Rough
PLANTS["reread"] = PLANTS["quiet"]
HOVER_PLANT = {"reread": PLANTS["gust"]}  # the plant of the calibration hover, when it is not the plant of the test flight
LIMITS = defaultdict(lambda: (45.0, 6.0), sport=(35.0, 4.5))  # deg, dB: the floor of each method. tune.PROFILES has the same values
AXES = ("roll", "pitch", "yaw")
LOST = 45.0  # deg: a vehicle with a larger roll or pitch error is out of control


def _check_checkout():
    """The WSL venv has an editable install of the main checkout: a worktree must not measure that code."""
    import ardumorph

    if not Path(ardumorph.__file__).resolve().is_relative_to(ROOT):
        sys.exit(f"ardumorph is imported from {ardumorph.__file__}, not from {ROOT}: set PYTHONPATH={ROOT}")


def vehicles(set_name: str) -> list:
    """(name, k, specification dictionary): k sets the plant seed. The random set is the generator of the 100-vehicle table."""
    from ardumorph import surrogate
    from ardumorph.physics import analyze
    from ardumorph.spec import SpecError, parse_spec

    if set_name != "random100":
        return [(n, k, tomllib.loads((ROOT / f"examples/{n}.toml").read_text(encoding="utf-8"))) for k, n in enumerate(SETS[set_name])]
    import numpy as np

    rng, specs = np.random.default_rng(12345), []
    while len(specs) < 100:
        d = surrogate.sample_spec(rng)
        try:
            analyze(parse_spec(d))
            specs.append(d)
        except SpecError:
            pass
    return [(f"v{i:03d}", i, d | {"name": f"v{i:03d}_{d['name']}"}) for i, d in enumerate(specs)]


def plant_seed(set_name: str, k: int, seed: int) -> int:
    """The seeds of the saved flights: scorecard 10000 + 10 * (10 * seed + k), random100 10 * vehicle (seed 0)."""
    return 10000 + 10 * (10 * seed + k) if set_name != "random100" else 10 * k + 100003 * seed


def quick_sticks(s):
    """Roll, pitch, then yaw quickly from side to side, half way, four times: step 5 of the maiden hover in docs/flight-test.md."""
    for channel in (0, 1, 3):
        for pwm in 4 * (1700, 1300) + (1500,):
            s.rc[channel] = pwm
            s.pump(0.5)
    s.pump(4)


def maiden(d: dict, run: Path, instance: int, rough) -> tuple[Path, dict]:
    """The first hover of docs/flight-test.md without payload: the log, and what the vehicle did in the air."""
    from ardumorph import logs, sitl
    from ardumorph.predict import predict
    from ardumorph.spec import parse_spec

    p = predict(parse_spec(d), first_flight=True)
    with sitl.Sitl(p.vehicle, run, p.values, p.script, payload=0.0, instance=instance, speedup=8.0, rough=rough) as s:
        s.takeoff(10)
        start, low = s.sim_time, [s.alt]
        s.on_tick = lambda: low.append(s.alt)
        s.pump(30)
        quick_sticks(s)
        end = s.sim_time
        s.land()
        log, texts = s.log_path(), list(s.texts)
    data = logs.read(log, ["ATT", "AMRF"])
    att = data["ATT"]
    if p.script and ("AMRF" not in data or data["AMRF"]["t"][-1] < end - 3):
        raise RuntimeError("the script did not run to the end")  # a flight without the guard says nothing about it
    w = (att["t"] >= start) & (att["t"] <= end)
    error = max(float(abs(att["Des" + a][w] - att[a][w]).max()) for a in ("Roll", "Pitch"))
    return log, {"factor": p.factor, "alt_min": min(low), "error_max": error, "fell": min(low) < 1.0 or error > LOST,
                 "guard": [t for t in texts if "osc" in t.lower()]}


def cruise(d: dict, vehicle, run: Path, instance: int, rough) -> dict:
    """The flight of the method cruise with the tune of d: what the vehicle did in the air."""
    from ardumorph import logs, sitl
    from ardumorph.predict import predict
    from ardumorph.spec import parse_spec

    p = predict(parse_spec(d))
    with sitl.Sitl(vehicle, run, p.values, p.script or None, payload=0.0, instance=instance, speedup=8.0, rough=rough) as s:
        plane = s.is_pure_plane
        s.takeoff(40)
        s.pump(15)
        low, speed = [s.alt], []
        s.on_tick = lambda: (low.append(s.alt), speed.append(float((s.airframe.vel**2).sum() ** 0.5)))
        s.rc[1] = s.rc[2] = 1500
        if not plane:
            s.mode("FBWB")
        s.pump(30)
        top = statistics.median(speed[len(speed) // 2:])
        s.doublets(step=250, seconds=2.0)
        s.pump(10)
        if not plane:
            s.mode("QHOVER")
            s.pump(40)
        end = s.sim_time
        s.on_tick = None
        s.land()
        log, texts = s.log_path(), list(s.texts)
    data = logs.read(log, ["ATT", "AMRF"])
    if p.script and ("AMRF" not in data or data["AMRF"]["t"][-1] < end - 3):
        raise RuntimeError("the script did not run to the end")
    att = data["ATT"]
    w = (att["t"] >= end - 8) & (att["t"] <= end)
    trim = {"Roll": 0.0, "Pitch": p.values.get("PTCH_TRIM_DEG", 0.0) if plane else 0.0}  # ArduPlane logs DesPitch without it
    error = max(float(abs(att["Des" + a][w] + trim[a] - att[a][w]).max()) for a in ("Roll", "Pitch"))  # steady flight at the end
    return {"factor": p.factor, "alt_min": min(low), "cruise_ms": top, "error_end": error, "fell": min(low) < 15.0 or error > LOST,
            "guard": [t for t in texts if "osc" in t.lower()]}


def fly(job: dict, instance: int, out: Path) -> dict:
    from ardumorph import calibrate, sitl, validate
    from ardumorph.physics import analyze
    from ardumorph.predict import predict
    from ardumorph.spec import SpecError, TuneError, parse_spec

    row = {k: job[k] for k in ("vehicle", "seed", "plant", "method")} | {"commit": job["commit"]}
    t, run = time.time(), out / "run" / f"{job['vehicle']}_{job['seed']}_{job['plant']}_{job['method']}"
    try:
        d, method = job["spec"], job["method"]
        if method == "sport" and (d.keys() & {"wing", "wings", "heli"} or d.get("frame", {}).get("class") in (8, 9, 10)):
            raise SpecError("the sport profile is for matrix multirotors and Tricopters")  # before the hover
        rough = sitl.Rough(seed=job["plant_seed"], **PLANTS[job["plant"]])
        if method == "cruise":
            vehicle = analyze(parse_spec(d))
            if vehicle.spec.rotors:
                log, row["maiden"] = maiden(d, run / "maiden", instance, rough)
                d, measured = calibrate.calibrate(d, log)
                row["warnings"] = list(measured.warnings)
                if any("do not change to forward flight" in w for w in measured.warnings):  # the user balances the vehicle first
                    return row | {"met": True, "held": "balance", "pm_min": math.nan, "gm_min": math.nan, "seconds": round(time.time() - t)}
            row["cruise"] = cruise(d, vehicle, run / "cruise", instance, rough)
            return row | {"met": not row["cruise"]["fell"], "pm_min": math.nan, "gm_min": math.nan, "seconds": round(time.time() - t)}
        if method in ("maiden", "calibrated", "sport"):
            hover = sitl.Rough(seed=job["plant_seed"], **HOVER_PLANT.get(job["plant"], PLANTS[job["plant"]]))
            log, row["maiden"] = maiden(d, run / "maiden", instance, hover)
            if method == "maiden":
                return row | {"met": not row["maiden"]["fell"], "pm_min": math.nan, "gm_min": math.nan, "seconds": round(time.time() - t)}
            d, measured = calibrate.calibrate(d, log)
            row |= {"warnings": list(measured.warnings), "max_kg": [job["spec"]["mass"].get("max_kg"), d["mass"].get("max_kg")]}
        prediction = predict(parse_spec(d), first_flight=method == "first", profile="sport" if method == "sport" else "standard")
        flown = None
        if method in ("calibrated", "sport"):  # the same vehicle as in the hover, with the payload that the calibration permits
            flown = analyze(parse_spec(job["spec"] | {"mass": job["spec"]["mass"] | {"max_kg": d["mass"].get("max_kg", d["mass"]["min_kg"])}}))
        row["factor"] = prediction.factor
        m = validate.run(prediction, run, "ardumorph" if method in ("first", "calibrated", "sport") else method, instance, rough=rough, flown=flown)
        pm = {a: [m[f"pm_{c}_{a}"] for c in ("max", "min")] for a in AXES}
        gm = {a: [m[f"gm_{c}_{a}"] for c in ("max", "min")] for a in AXES}
        flat_pm, flat_gm = [x for v in pm.values() for x in v], [x for v in gm.values() for x in v]
        low_pm, low_gm = (min((x for x in v if not math.isnan(x)), default=math.nan) for v in (flat_pm, flat_gm))
        unmeasured = sum(math.isnan(x) for x in flat_pm + flat_gm)  # an axis that noise hides: no verdict on it
        row |= {"pm": pm, "gm": gm, "pm_min": low_pm, "gm_min": low_gm, "unmeasured": unmeasured,
                "met": not unmeasured and low_pm >= LIMITS[method][0] and low_gm >= LIMITS[method][1], "settle_s": m["drop_settle_s"],
                "attitude": {c: m[f"attitude_{c}"] for c in ("max", "min")}, "drop_peak_dps": m["drop_rate_error_peak_deg_s"]}
    except (TuneError, SpecError) as e:  # a refusal is a result
        row |= {"met": False, "error": f"refused {type(e).__name__}: {e}"[:300]}
    except calibrate.LogError as e:
        row |= {"met": False, "error": f"refused {type(e).__name__}: {e}"[:300]}
    except Exception as e:
        row |= {"met": False, "error": f"{type(e).__name__}: {e}"[:300]}
    finally:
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
    for r in rows:
        if "unmeasured" in r:  # the limits of now, also for a row of an older version
            r["met"] = not r["unmeasured"] and r["pm_min"] >= LIMITS[r["method"]][0] and r["gm_min"] >= LIMITS[r["method"]][1]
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
        partial = sum(bool(r.get("unmeasured")) and r["pm_min"] >= LIMITS[method][0] and r["gm_min"] >= LIMITS[method][1] for r in ok)
        if method in ("maiden", "cruise"):
            print(f"| {plant} | {method} | {len(rs)} | {sum('error' not in r for r in rs)} | {sum(r['met'] for r in rs)} did not fall | - | - | - |")
            continue
        print(f"| {plant} | {method} | {len(rs)} | {len(ok)} | {sum(r['met'] for r in rs)} / {len(rs)} | {partial} | {stats} |")
    print("\nSeed spread of the lowest margin (max - min over the seeds of a vehicle). FLAKY: the seeds cross a limit.\n")
    print("| Vehicle | Plant | Method | Seeds | PM spread (deg) | GM spread (dB) | |")
    print("|---|---|---|---:|---:|---:|---|")
    for (v, plant, method), rs in sorted(spread.items()):
        if len(rs) < 2:
            continue
        pm, gm = _finite(r["pm_min"] for r in rs), _finite(r["gm_min"] for r in rs)
        flaky = (pm and min(pm) < LIMITS[method][0] <= max(pm)) or (gm and min(gm) < LIMITS[method][1] <= max(gm))
        print(f"| {v} | {plant} | {method} | {len(rs)} | {_spread(pm)} | {_spread(gm)} | {'FLAKY' if flaky else ''} |")


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set", choices=(*SETS, "random100"))
    ap.add_argument("--plant", default="calm", help="calm, gust, quiet, reread, separated by commas")
    ap.add_argument("--method", default="ardumorph", help="ardumorph, first, maiden, calibrated, sport, cruise, quicktune, autotune, qt_at, separated by commas")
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
                for name, k, spec in vs:
                    if (a.vehicles and name not in a.vehicles.split(",")) or (name, seed, plant, method) in done:
                        continue
                    todo.append({"vehicle": name, "seed": seed, "plant": plant, "method": method, "commit": sha, "spec": spec, "keep": a.keep,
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
