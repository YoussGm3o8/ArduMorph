"""predict on every example gives the parameters and margins of tests/data/golden.json.

A deliberate model change updates the snapshot: python bench/golden.py --update [names], and the PR gives the
reason for each change. The tolerance covers the last bits that change between platforms, not a model change."""

import importlib.util
import json
import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
GOLDEN = json.loads((ROOT / "tests/data/golden.json").read_text(encoding="utf8"))
_spec = importlib.util.spec_from_file_location("bench_golden", ROOT / "bench/golden.py")
bench = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bench)

ABS = 1e-6
REL = 2e-3  # parameters have 4 significant digits (export._round): one step in the last digit is 1e-3
MARGIN = 0.1  # deg and dB. The tuner takes the same path on every processor (tune.GRID), so the margins are those of equal gains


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


@pytest.mark.parametrize("name", sorted(GOLDEN))
def test_predict_matches_the_golden_snapshot(name):
    got = bench.run(name, bench.cases()[name], full=False)
    want = GOLDEN[name]
    diffs = [d for key in ("error", "factor", "takeoff", "values") if key in want or key in got
             for d in _diff(key, want.get(key), got.get(key), ABS)]
    diffs += _diff("checks", want.get("checks"), got.get("checks"), MARGIN)
    assert not diffs, f"{name} differs from tests/data/golden.json:\n" + "\n".join(diffs[:30])


def test_the_snapshot_has_every_example():
    assert {p.stem for p in (ROOT / "examples").glob("*.toml")} <= set(GOLDEN)


def test_same_flags_a_key_or_a_case_that_only_the_second_snapshot_has(capsys):
    a = {"quad5": {"kp": 1.0, "seconds": 1.0}}
    assert bench.same(a, {"quad5": {"kp": 1.0, "seconds": 2.0}}) == 0
    assert bench.same(a, {"quad5": {"kp": 1.0, "floor": 3.0}}) == 1
    assert bench.same(a, {"quad5": {"kp": 1.0}, "quad10": {"kp": 2.0}}) == 1
    assert "DIFFERENT ['floor']" in capsys.readouterr().out
