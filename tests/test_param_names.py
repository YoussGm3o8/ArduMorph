"""Every exported parameter name must exist in ArduPilot 4.7. The list of names comes from the SITL firmware
(tests/data/ardupilot_params.json; refresh it with local/dev/param_audit.sh and local/dev/param_snapshot.py)."""
import json
from pathlib import Path

import pytest

from ardumorph import export, predict, spec

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
KNOWN = {fw: set(names) for fw, names in json.loads((Path(__file__).parent / "data/ardupilot_params.json").read_text())["firmware"].items()}


def firmware(sp) -> str:
    return "arduplane" if sp.wings else ("arducopter-heli" if sp.heli is not None else "arducopter")


@pytest.mark.parametrize("name", sorted(p.stem for p in EXAMPLES.glob("*.toml")))
def test_every_exported_parameter_name_exists_in_the_firmware(name, monkeypatch):
    monkeypatch.setattr(predict, "UPSET_CHECK", False)  # the names do not depend on the large-disturbance check
    sp = spec.load_spec(EXAMPLES / f"{name}.toml")
    p = predict.predict(sp, iters=30)
    unknown = sorted(set(export.firmware_values(p.vehicle, p.values)) - KNOWN[firmware(sp)])
    assert not unknown, f"{name}: not ArduPilot 4.7 parameters: {unknown}"


def test_the_check_finds_a_name_that_the_firmware_does_not_have():
    assert "ATC_RAT_RLL_P" in KNOWN["arducopter"] and "Q_A_RAT_RLL_P" in KNOWN["arduplane"]
    assert "ATC_RAT_RLL_PP" not in KNOWN["arducopter"]  # a misspelt name fails the test above
