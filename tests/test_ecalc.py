"""ArduMorph against eCalc. The results of eCalc stay on the machine of the person who typed them (bench/ecalc.py tells why)."""

import importlib.util
import tomllib
from pathlib import Path

import pytest

_spec = importlib.util.spec_from_file_location("ecalc", Path(__file__).parent.parent / "bench" / "ecalc.py")
ecalc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ecalc)


@pytest.mark.skipif(not ecalc.RESULTS.exists(), reason="no local/ecalc.toml: refer to bench/ecalc.py")
def test_the_figures_agree_with_ecalc():
    rows = ecalc.compare(tomllib.loads(ecalc.RESULTS.read_text(encoding="utf-8")))
    assert rows, "local/ecalc.toml has no results"
    assert not [f"{name} {k}: {a:.1f}, eCalc {b:.1f}" for name, k, a, b, off in rows if abs(off) > ecalc.TOLERANCE]


def test_the_comparison_finds_a_difference_and_the_sheet_has_each_vehicle():
    model = ecalc.ours("quad10")
    rows = ecalc.compare({"quad10": {"hover_min": model["hover_min"], "twr": 2 * model["twr"], "full_current_a": 0}})
    assert [(k, round(off, 6)) for _, k, _, _, off in rows] == [("hover_min", 0.0), ("twr", -0.5)]  # 0 is a figure that is not filled in
    with pytest.raises(ValueError, match="quad10"):
        ecalc.compare({"quad10": {"hover": 1}})
    for name in ecalc.VEHICLES:
        text = ecalc.sheet(name)
        assert "KV" in text and "nan" not in text
    assert "4, coax" in ecalc.sheet("x8_coax") and "2100 g" in ecalc.sheet("quad10")
