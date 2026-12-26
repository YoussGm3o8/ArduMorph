"""Golden snapshot of predict for every example: parameters, margins and run time.

    python bench/golden.py --update            write tests/data/golden.json (tests/test_golden.py reads it)
    python bench/golden.py out.json [names]    write a full snapshot (parameters, margins, script, report, seconds)
    python bench/golden.py --same a.json b.json  exact comparison of two full snapshots, with the speed ratio

The full snapshot is for refactors and speed work on one machine: the outputs must be identical. The tracked
snapshot has only parameters and margins: tests/test_golden.py compares them with a tolerance, because the last
bits change between platforms and numpy versions. The tuner removes these bits after each step (tune.GRID).
"""
import json
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
TRACKED = ROOT / "tests/data/golden.json"


def _check_checkout():
    """The WSL venv has an editable install of the main checkout: a worktree must not measure that code."""
    import ardumorph

    if not Path(ardumorph.__file__).resolve().is_relative_to(ROOT):
        sys.exit(f"ardumorph is imported from {ardumorph.__file__}, not from {ROOT}: set PYTHONPATH={ROOT}")


def _hwing():
    """wing45 at one mass with a 50 deg wing: a tailsitter tune that needs the upset-check ladder."""
    from ardumorph import spec

    text = (ROOT / "examples/wing45.toml").read_text()
    text = text.replace('name = "wing45"', 'name = "hwing"').replace("min_kg = 1.6", "min_kg = 1.7").replace("max_kg = 2.1", "max_kg = 1.7")
    text = text.replace("incidence_deg = 45", "incidence_deg = 50")
    path = Path(tempfile.mkdtemp()) / "hwing.toml"
    path.write_text(text)
    return spec.load_spec(path)


def cases(upset_check=False):
    """Name -> function that returns a Prediction. Every example without the upset check, quad10 for a first flight,
    and (with upset_check) hwing with the check."""
    from ardumorph import predict, spec

    out = {p.stem: (lambda p=p: predict.predict(spec.load_spec(p))) for p in sorted((ROOT / "examples").glob("*.toml"))}
    out["quad10_first_flight"] = lambda: predict.predict(spec.load_spec(ROOT / "examples/quad10.toml"), first_flight=True)
    if upset_check:
        out["hwing_check"] = lambda: predict.predict(_hwing())
    return out


def plain(x):
    if isinstance(x, dict):
        return {str(k): plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return plain(x.tolist())
    if isinstance(x, (np.floating, np.integer, np.bool_)):
        return x.item()
    return x


def run(name, make, full):
    """One case as a JSON record. A refusal (SpecError, TuneError) is a result too."""
    from ardumorph import predict

    t = time.perf_counter()
    check = predict.UPSET_CHECK
    predict.UPSET_CHECK = name == "hwing_check"
    try:
        p = make()
    except (ValueError, RuntimeError) as e:
        return {"error": f"{type(e).__name__}: {e}"} | ({"seconds": time.perf_counter() - t} if full else {})
    finally:
        predict.UPSET_CHECK = check
    rec = {"values": plain(p.values), "checks": plain(p.checks), "factor": p.factor, "takeoff": p.takeoff}
    if full:
        rec |= {"seconds": time.perf_counter() - t, "script": p.script, "report": p.report}
        if p.upset is not None:
            rec["upset"] = plain({"rows": p.upset.rows, "worst": p.upset.worst, "dash": p.upset.dash, "alt_min": p.upset.alt_min})
            rec["floor"] = p.rate_p_floor
    return rec


def snapshot(names=None, full=False):
    all_cases = cases(upset_check=full)
    out = {}
    for name in names or all_cases:
        out[name] = run(name, all_cases[name], full)
        print(name, round(out[name].get("seconds", 0), 2) if full else "", flush=True, file=sys.stderr)
    return out


def same(a, b):
    """Exact comparison. Returns the number of cases that differ."""
    bad = 0
    for name in [*a, *(n for n in b if n not in a)]:
        if name not in a or name not in b:
            print(f"{name}: missing from {'the first' if name not in a else 'the second'} snapshot")
            bad += 1
            continue
        x, y = a[name], b[name]
        diff = [k for k in sorted({*x, *y} - {"seconds"}) if k not in x or k not in y or x[k] != y[k]]  # a key on one side only differs
        bad += bool(diff)
        ratio = x.get("seconds", 0) / max(y.get("seconds", 0), 1e-9)
        print(f"{name}: {x.get('seconds', 0):.2f}s -> {y.get('seconds', 0):.2f}s ({ratio:.2f}x)", "IDENTICAL" if not diff else f"DIFFERENT {diff}")
    return bad


def main(argv):
    if argv[:1] == ["--same"]:
        a, b = (json.loads(Path(f).read_text()) for f in argv[1:3])
        return 1 if same(a, b) else 0
    _check_checkout()
    try:
        import torch

        torch.set_num_threads(4)  # parallel runs thrash without it
    except ImportError:
        pass
    if argv[:1] == ["--update"]:  # names: update only these cases
        old = json.loads(TRACKED.read_text()) if argv[1:] and TRACKED.exists() else {}
        TRACKED.write_text(json.dumps(old | snapshot(argv[1:] or None), indent=1, sort_keys=True) + "\n")
        print(f"wrote {TRACKED}", file=sys.stderr)
        return 0
    Path(argv[0]).write_text(json.dumps(snapshot(argv[1:] or None, full=True), default=float))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
