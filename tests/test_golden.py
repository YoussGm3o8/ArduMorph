"""predict on every example gives the parameters and margins of tests/data/golden.json.

A deliberate model change updates the snapshot: python bench/golden.py --update [names], and the PR gives the
reason for each change. The tolerance covers the last bits that change between platforms, not a model change."""

import importlib.util
import json
import math
import os
from pathlib import Path

import pytest

from ardumorph import predict

ROOT = Path(__file__).resolve().parent.parent
GOLDEN = json.loads((ROOT / "tests/data/golden.json").read_text(encoding="utf8"))
_spec = importlib.util.spec_from_file_location("bench_golden", ROOT / "bench/golden.py")
bench = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bench)

ABS = 1e-6
REL = 6e-3 if os.environ.get("CI") else 2e-3  # parameters have 4 significant digits (export._round): one step in the last digit is 1e-3.
# The runners of the CI have other processors: tricopter_tiltrotor moves 5e-3 there, with the same margins
# tandem has two tunes with almost the same cost, and the last bits of the linear algebra select one of them: the gains are up to 11 %
# apart, the lowest margins of an axis 0.3 deg and 0.4 dB. The runners of the CI have different processors: there, each of the two is correct.
# The pitch of tailsitter in cruise is a second case: 4 %.
TWO_TUNES, APART = ("tandem", "tailsitter"), 0.12
MARGIN = 0.5  # deg and dB: the tailsitter margins (tandem, wing45) move up to 0.35 between Windows and Linux, same gains


def _diff(path, want, got, tol_abs):
    if isinstance(want, dict) and isinstance(got, dict):
        out = [f"{path}: keys {sorted(set(want) ^ set(got))}"] if set(want) != set(got) else []
        return out + [d for k in want if k in got for d in _diff(f"{path}.{k}", want[k], got[k], tol_abs)]
    if isinstance(want, list) and isinstance(got, list):
        if len(want) != len(got):
            return [f"{path}: length {len(want)} -> {len(got)}"]
        return [d for i, (a, b) in enumerate(zip(want, got)) for d in _diff(f"{path}[{i}]", a, b, tol_abs)]
    if isinstance(want, (int, float)) and isinstance(got, (int, float)) and not isinstance(want, bool):
        return [] if math.isclose(want, got, rel_tol=REL, abs_tol=tol_abs) else [f"{path}: {want} -> {got}"]
    return [] if want == got else [f"{path}: {want!r} -> {got!r}"]


def _lowest(checks, kind):
    """Lowest PM and GM of each axis in the checks of one kind (predict.kind)."""
    rows = [v for k, v in checks.items() if predict.kind(k) == kind]
    return [min(r[i][axis] for r in rows) for i in (0, 1) for axis in range(3)]


def _other_tune(want, got):
    """What makes got a worse tune than want, or a very different one."""
    a, b = want["values"], got["values"]
    out = [f"keys: {sorted(set(a) ^ set(b))}"] if set(a) != set(b) else []
    out += [f"{k}: {a[k]} -> {b[k]}" for k in a if k in b and not math.isclose(a[k], b[k], rel_tol=APART if k.startswith(("ATC_", "PTCH")) else REL, abs_tol=ABS)]
    out += [f"{k}: {want[k]} -> {got[k]}" for k in ("factor", "takeoff") if want[k] != got[k]]
    out += [f"checks: {sorted(set(want['checks']) ^ set(got['checks']))}"] if set(want["checks"]) != set(got["checks"]) else []
    for kind in {predict.kind(k) for k in want["checks"]} if set(want["checks"]) == set(got["checks"]) else ():
        for a, b, drop, high in zip(_lowest(want["checks"], kind), _lowest(got["checks"], kind), 3 * (2.0,) + 3 * (1.0,), 3 * (55.0,) + 3 * (10.0,)):  # deg, dB: roll, pitch, yaw. A drop that stays 10 deg and 4 dB above the limits is no loss
            out += [f"lowest margin: {a} -> {b}"] if b < min(a - drop, high) else []
    return out


def test_a_worse_second_tune_is_found():
    want = GOLDEN["tandem"]
    worse = want | {"checks": {k: [[x - 2.5 for x in v[0]], v[1]] for k, v in want["checks"].items()}}
    far = want | {"values": want["values"] | {"ATC_RAT_RLL_P": 1.2 * want["values"]["ATC_RAT_RLL_P"]}}
    capped = want | {"checks": {k: [v[0], [min(x, 8) for x in v[1]]] for k, v in want["checks"].items()}}  # the yaw has 13 dB
    assert not _other_tune(want, want)
    assert all(_other_tune(want, bad) for bad in (worse, far, capped, want | {"factor": 0.5}, want | {"values": want["values"] | {"NEW": 1.0}}))


@pytest.mark.parametrize("name", sorted(GOLDEN))
def test_predict_matches_the_golden_snapshot(name):
    got = bench.run(name, bench.cases()[name], full=False)
    want = GOLDEN[name]
    diffs = [d for key in ("error", "factor", "takeoff", "values") if key in want or key in got
             for d in _diff(key, want.get(key), got.get(key), ABS)]
    diffs += _diff("checks", want.get("checks"), got.get("checks"), MARGIN)
    if diffs and name in TWO_TUNES and os.environ.get("CI") and "error" not in got:
        diffs = _other_tune(want, got)
    assert not diffs, f"{name} differs from tests/data/golden.json:\n" + "\n".join(diffs[:30])


def test_the_snapshot_has_every_example():
    assert {p.stem for p in (ROOT / "examples").glob("*.toml")} <= set(GOLDEN)


def test_same_flags_a_key_or_a_case_that_only_the_second_snapshot_has(capsys):
    a = {"quad5": {"kp": 1.0, "seconds": 1.0}}
    assert bench.same(a, {"quad5": {"kp": 1.0, "seconds": 2.0}}) == 0
    assert bench.same(a, {"quad5": {"kp": 1.0, "floor": 3.0}}) == 1
    assert bench.same(a, {"quad5": {"kp": 1.0}, "quad10": {"kp": 2.0}}) == 1
    assert "DIFFERENT ['floor']" in capsys.readouterr().out
