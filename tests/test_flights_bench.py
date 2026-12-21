"""bench/flights.py: the summary table with margins that noise hides, and one vehicle set per run."""

import importlib.util
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
_spec = importlib.util.spec_from_file_location("bench_flights", ROOT / "bench/flights.py")
flights = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(flights)


def _row(seed, pm, gm, plant="calm"):
    return {"vehicle": "quad5", "seed": seed, "plant": plant, "method": "ardumorph", "pm_min": pm, "gm_min": gm,
            "unmeasured": 6 if math.isnan(gm) else 0, "met": False}


def _table(tmp_path, rows, capsys):
    (tmp_path / "flights.jsonl").write_text("\n".join(json.dumps(r) for r in rows), encoding="utf8")
    flights.table(tmp_path)
    return capsys.readouterr().out


def test_table_survives_seeds_without_a_gain_margin(tmp_path, capsys):
    out = _table(tmp_path, [_row(0, 50.0, math.nan), _row(1, 52.0, math.nan)], capsys)
    assert "| 50.0 / 51.0 | - |" in out  # the phase margin shows, no gain margin to show
    assert "| 2.0 | - |" in out  # the spread of the phase margin only


def test_table_leaves_a_nan_gain_margin_out_of_the_statistics(tmp_path, capsys):
    rows = [_row(0, 50.0, math.nan), _row(1, 52.0, 8.0), _row(2, 51.0, 10.0)]
    out = _table(tmp_path, rows, capsys)
    assert "| 50.0 / 51.0 | 8.0 / 9.0 |" in out


def test_one_vehicle_set_for_all_seeds_plants_and_methods(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(flights, "_check_checkout", lambda: None)
    monkeypatch.setattr(flights, "vehicles", lambda name: calls.append(name) or [("quad5", 0, None)])
    monkeypatch.setattr(flights, "worker", lambda todo, instance, out: len(todo))
    flights.main(["--set", "smoke", "--plant", "calm,gust", "--method", "ardumorph,quicktune", "--seeds", "0,1", "--out", str(tmp_path)])
    assert calls == ["smoke"]  # random100 analyzes 100 vehicles for each call
