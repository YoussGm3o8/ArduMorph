"""The oscillation guard of the Lua adapter in SITL: false trips in hard manoeuvres, and the catch of oscillations.

    python bench/guard.py --out runs/guard --plant calm,rough --jobs 2
    python bench/guard.py --table runs/guard

Phase 0 of the guard redesign (local/guard): it measures the guard that flies now and changes nothing.
Cases: aggressive (full-stick reversals, full yaw, punch-out and chop, a flip; every trip is false), smooth (S-turns with ramped
sticks, no stick step above 0.05 between two script updates; every trip is false), and catch cases that
make the tuned loop wrong in flight: gainN (the inertia divided by 10^(N/20), so N dB more loop gain) and flexF (an arm
bending mode at F Hz that the tune does not know). A row has the trips, the lowest guard factor (AMRF GR GP GY), the lowest
Dmod of the firmware slew limiter (PIDR PIDP PIDY), the peak body rate, the time to the first trip and the time to stable
(body rate RMS over 1 s below 10 deg/s, or below twice its level in the 5 s before the injection on a rough plant) after
the injection. Plants: calm (gust 0), rough (sitl.Rough without gust) and gust (sitl.Rough with its default gust, same seeds).
guard_final is the lowest factor of the three axes at the end of the watch. warmup_trips counts the trips before the start (take-off and warm-up). first: the first flight of docs/flight-test.md with the first-flight
tune, a hover of 30 s and quick sticks on each axis; every trip is false, and this tune moves most in a gust. --vehicles takes v000 to v099 also, the
random multirotors of bench/flights.py. The time to stable starts
SETTLE (1.5 s) after the start, after the excitation doublet. Needs ARDUMORPH_SITL_BIN and a Linux shell, as bench/flights.py. A case in OUT/guard.jsonl is not flown again.
"""
import argparse
import json
import math
import multiprocessing
import shutil
import sys
import time
import tomllib
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import flights  # noqa: E402

NAMES = ("quad5", "quad10", "hexa15", "x8_coax", "deadcat7", "tquad")
CASES = ("first", "aggressive", "smooth", "gain6", "gain12", "gain20", "flex15", "flex25", "flex40")
STABLE = 10.0  # deg/s RMS body rate over 1 s; a rough plant vibrates more: twice its level before the injection
FALSE = ("first", "aggressive", "smooth")  # cases where every trip is false
WATCH = 20.0  # s of flight after an injection
SETTLE = 1.5  # s after the start: the excitation doublet (1 s) and its ring do not count for the time to stable


def trips(texts) -> int:
    return sum("osc, factor" in t for t in texts)


def manoeuvres(s):
    """Full-stick roll and pitch reversals, full yaw both ways, a punch-out and a chop, then a flip (back in ALT_HOLD)."""
    for _ in range(2):
        s.doublets(step=500, seconds=1.0)
    for pwm in (2000, 1000, 1500):
        s.rc[3] = pwm
        s.pump(2.0)
    for pwm, seconds in ((2000, 2.0), (1000, 1.5), (1500, 4.0)):
        s.rc[2] = pwm
        s.pump(seconds)
    s.mode("FLIP")
    s.pump(4.0)
    s.mode("ALT_HOLD")
    s.pump(4.0)


def smooth(s, seconds=8.0, hz=0.3, amplitude=250):
    """Continuous S-turns: roll and pitch sticks in a sine with a step under 0.05 (norm) between two script updates (40 ms), so no stick gate."""
    t = 0.0
    while t < seconds:
        s.rc[0] = round(1500 + amplitude * math.sin(2 * math.pi * hz * t))
        s.rc[1] = round(1500 + amplitude * math.cos(2 * math.pi * hz * t))
        s.pump(0.04)
        t += 0.04
    s.rc[0] = s.rc[1] = 1500
    s.pump(4.0)


def measure(log, texts, start, crashed, end=np.inf, warmup_texts=()) -> dict:
    """The guard, the slew limiter and the body rate from `start` to `end` (seconds since boot): not the fall after the
    disarm in the air that ends a flight."""
    from ardumorph import logs

    m = logs.read(log, ["AMRF", "RATE", "PIDR", "PIDP", "PIDY"])
    row = {"trips": trips(texts), "warmup_trips": trips(warmup_texts), "crashed": crashed}
    if "AMRF" in m:
        a = m["AMRF"]
        after = (a["t"] >= start) & (a["t"] <= end)
        row["guard_min"] = float(min(a[k][after].min() for k in ("GR", "GP", "GY"))) if after.any() else 1.0
        cut = a["t"][after & (np.minimum(np.minimum(a["GR"], a["GP"]), a["GY"]) < 1.0)]
        row["first_trip_s"] = float(cut[0] - start) if len(cut) else None
        row["guard_final"] = float(min(a[k][after][-1] for k in ("GR", "GP", "GY"))) if after.any() else 1.0  # the factor at the end of the watch
    pids = [m[k] for k in ("PIDR", "PIDP", "PIDY") if k in m and "Dmod" in m[k]]
    row["dmod_min"] = float(min(p["Dmod"][(p["t"] >= start) & (p["t"] <= end)].min(initial=1.0) for p in pids)) if pids else None
    rates = [m[k] for k in ("PIDR", "PIDP", "PIDY") if k in m and "SRate" in m[k]]
    row["srate_max"] = [float(p["SRate"][(p["t"] >= start) & (p["t"] <= end)].max(initial=0.0)) for p in rates] if rates else None
    r = m["RATE"]
    level = r["R"] ** 2 + r["P"] ** 2 + r["Y"] ** 2
    before = level[(r["t"] >= start - 5.0) & (r["t"] < start)]
    limit = max(STABLE, 2.0 * float(np.sqrt(before.mean()))) if len(before) else STABLE
    row["rate_before_deg_s"] = float(np.sqrt(before.mean())) if len(before) else None
    after = (r["t"] >= start) & (r["t"] <= end)
    t, w = r["t"][after], np.sqrt(r["R"][after] ** 2 + r["P"][after] ** 2 + r["Y"][after] ** 2)  # deg/s
    row["rate_peak_deg_s"] = float(w.max()) if len(w) else None
    n = max(int(1.0 / max(float(np.median(np.diff(t))), 1e-3)), 1) if len(t) > 2 else 1
    rms = np.sqrt(np.convolve(w**2, np.ones(n) / n, "valid")) if len(w) >= n else np.array([])
    # stable from the start of the first 1 s window after which every window is under the limit; None: never.
    # Only the windows that start SETTLE after the start count: a benign flight has stable_s = 0.
    counted = t[: len(rms)] >= start + SETTLE  # no window at or after start + SETTLE: nothing shows that the flight is stable
    unstable = np.flatnonzero((rms >= limit) & counted)
    row["stable_s"] = None if not counted.any() else 0.0 if not len(unstable) else (float(t[unstable[-1] + 1] - start) if unstable[-1] + 1 < len(rms) else None)
    return row


def fly(job: dict, instance: int, out: Path) -> dict:
    from ardumorph import sitl
    from ardumorph.predict import predict
    from ardumorph.spec import parse_spec

    row = {k: job[k] for k in ("vehicle", "plant", "case", "commit")}
    run, t0 = out / "run" / f"{job['vehicle']}_{job['plant']}_{job['case']}", time.time()
    case = job["case"]
    try:
        prediction = predict(parse_spec(job["spec"]), first_flight=case == "first")
        rough = {"rough": sitl.Rough(seed=job["plant_seed"], gust=0.0), "gust": sitl.Rough(seed=job["plant_seed"])}.get(job["plant"])
        flex = float(case[4:]) if case.startswith("flex") else 0.0  # injected after the start, as the gains
        with sitl.Sitl(prediction.vehicle, run, prediction.values, prediction.script, payload=0.0,
                       instance=instance, speedup=8.0, rough=rough) as s:
            s.takeoff(20)
            s.pump(10)  # the guard learns the level of normal flight
            start, crashed, seen = s.sim_time, False, len(s.texts)  # the trips of the warmup are in warmup_trips, not in trips
            if flex:
                with s.airframe._lock:
                    s.airframe.flex_hz, s.airframe._flex_dt = flex, None
            try:
                if case == "first":
                    s.pump(30)
                    flights.quick_sticks(s)
                elif case == "aggressive":
                    manoeuvres(s)
                elif case == "smooth":
                    smooth(s)
                else:
                    if case.startswith("gain"):
                        s.airframe.scale_inertia(10 ** (float(case[4:]) / 20))
                    for pwm in (1600, 1500):  # a small stick step starts the oscillation
                        s.rc[0] = pwm
                        s.pump(0.5)
                    s.pump(WATCH)
                crashed = bool(s.alt < 0.5)
            except RuntimeError as e:  # the plant fell: the log so far still counts
                crashed, row["note"] = True, str(e)[:200]
            texts, end, warmup = list(s.texts)[seen:], s.sim_time, list(s.texts)[:seen]
            s.land()
            log = s.log_path()
        row |= measure(log, texts, start, crashed, end, warmup)
        if "guard_min" not in row:  # no AMRF messages: this flight says nothing about the guard
            row["error"] = "the script did not run to the end"
    except Exception as e:
        row["error"] = f"{type(e).__name__}: {e}"[:300]
    shutil.rmtree(run, ignore_errors=True)
    return row | {"seconds": round(time.time() - t0)}


def worker(jobs: list, instance: int, out: Path):
    for job in jobs:
        row = fly(job, instance, out)
        with open(out / "guard.jsonl", "a") as f:
            f.write(json.dumps(row, default=float) + "\n")
        print(json.dumps(row, default=float)[:240], flush=True)


def key(r):
    return r["vehicle"], r["plant"], r["case"]


def table(out: Path):
    rows = {key(r): r for r in (json.loads(x) for x in (out / "guard.jsonl").read_text().splitlines() if x.strip())}
    fmt = lambda v, f="{:.2f}": "-" if v is None or (isinstance(v, float) and math.isnan(v)) else f.format(v)
    print("| Vehicle | Plant | Case | Trips | Warm-up trips | Guard min | Dmod min | Peak rate (deg/s) | First trip (s) | Stable (s) | Final factor | Crashed |")
    print("|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|")
    for k in sorted(rows):
        r = rows[k]
        if "error" in r:
            print(f"| {k[0]} | {k[1]} | {k[2]} | error: {r['error'][:80]} |||||||||")
            continue
        print(f"| {k[0]} | {k[1]} | {k[2]} | {r['trips']} | {r.get('warmup_trips', '-')} | {fmt(r.get('guard_min'))} | {fmt(r.get('dmod_min'))} | "
              f"{fmt(r.get('rate_peak_deg_s'), '{:.0f}')} | {fmt(r.get('first_trip_s'), '{:.1f}')} | "
              f"{fmt(r.get('stable_s'), '{:.1f}')} | {fmt(r.get('guard_final'))} | {'yes' if r['crashed'] else ''} |")
    flown = [r for r in rows.values() if "error" not in r]
    false = [r for r in flown if r["case"] in FALSE]
    caught = [r for r in flown if r["case"] not in FALSE]
    print(f"\nFalse trips: {sum(r['trips'] > 0 for r in false)} of {len(false)} flights with no fault. Warm-up trips: {sum(r.get('warmup_trips') or 0 for r in flown)}. "
          f"Caught (no crash, stable at the end, and a trip or no oscillation): {sum(not r['crashed'] and r['stable_s'] is not None and (r['trips'] > 0 or r['stable_s'] == 0.0) for r in caught)} "
          f"of {len(caught)}. Crashed: {sum(r['crashed'] for r in flown)}.")


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--plant", default="calm", help="calm, rough, gust, or several separated by commas")
    ap.add_argument("--cases", default=",".join(CASES))
    ap.add_argument("--vehicles", default=",".join(NAMES))
    ap.add_argument("--instance", type=int, default=130, help="SITL instance of job 0; job n uses this + n")
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--table", action="store_true", help="print the summary of OUT and exit")
    a = ap.parse_args(argv)
    if a.table:
        return table(a.out)
    flights._check_checkout()
    a.out.mkdir(parents=True, exist_ok=True)
    path = a.out / "guard.jsonl"
    done = {key(r) for r in (json.loads(x) for x in path.read_text().splitlines() if x.strip()) if "error" not in r} if path.exists() else set()
    sha, todo, names = flights.commit(), [], a.vehicles.split(",")
    vehicles = [(n, 20000 + 10 * k, tomllib.loads((flights.ROOT / f"examples/{n}.toml").read_text(encoding="utf-8"))) for k, n in enumerate(NAMES) if n in names]
    if any(n not in NAMES for n in names):
        vehicles += [(n, flights.plant_seed("random100", k, 0), spec) for n, k, spec in flights.vehicles("random100") if n in names]
    for plant in a.plant.split(","):
        for case in a.cases.split(","):
            for name, seed, spec in vehicles:
                if (name, plant, case) not in done:
                    todo.append({"vehicle": name, "plant": plant, "case": case, "commit": sha, "plant_seed": seed, "spec": spec})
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
