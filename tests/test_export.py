"""Export checks: the parameter file follows the Methodic Configurator rules and the limits table."""

import math
import re
from pathlib import Path

import pytest
import torch

from ardumorph import export, params
from ardumorph.physics import analyze
from ardumorph.spec import load_spec

EXAMPLES = Path(__file__).parent.parent / "examples"
# rate P, I, D, FLTD, FLTE, angle P for roll, pitch, yaw
TUNED = torch.tensor([[0.08, 0.6, 0.007, 22.0, 0.0, 4.5], [0.08, 0.6, 0.007, 22.0, 0.0, 4.5], [0.6, 0.5, 0.0, 0.0, 15.0, 9.0]])


@pytest.fixture(scope="module", params=["quad10.toml", "deadcat7.toml"])
def values(request):
    v = analyze(load_spec(EXAMPLES / request.param))
    return export.fixed(v) | export.scheduled(v, v.min, TUNED)


def test_parameter_file_follows_methodic_configurator_rules(values):
    text = export.param_file(values, "a reason")
    assert text.endswith("\n")
    names = []
    for line in text.splitlines():
        match = re.fullmatch(r"([A-Z][A-Z_0-9]*),(\S+)(  # .+)?", line)
        assert match, line
        assert len(match[1]) <= 16
        assert math.isfinite(float(match[2]))
        assert float(match[2]) == pytest.approx(values[match[1]], rel=1e-6)
        names.append(match[1])
    assert len(names) == len(set(names)) == len(values)
    assert names == sorted(names, key=lambda n: n.split("_"))  # Mission Planner order
    assert "ATC_RAT_RLL_P,0.08  # a reason" in text


def test_exported_values_are_inside_the_limits(values):
    params.check(values)
    assert isinstance(values["INS_GYRO_FILTER"], int)  # integer parameter in the firmware
    assert values["ATC_RAT_YAW_D"] == 0 and 5 <= values["ATC_RAT_YAW_FLTD"] <= 50


def test_custom_frame_uses_the_scripting_mixer():
    v = analyze(load_spec(EXAMPLES / "deadcat7.toml"))
    assert export.fixed(v)["FRAME_CLASS"] == 17 and "FRAME_TYPE" not in export.fixed(v)
    v = analyze(load_spec(EXAMPLES / "quad10.toml"))
    assert (export.fixed(v)["FRAME_CLASS"], export.fixed(v)["FRAME_TYPE"]) == (1, 1)


def test_check_rejects_bad_values():
    with pytest.raises(KeyError, match="NOT_A_PARAM"):
        params.check({"NOT_A_PARAM": 1})
    with pytest.raises(ValueError, match="ATC_ANG_RLL_P"):
        params.check({"ATC_ANG_RLL_P": 20.0})
    with pytest.raises(ValueError):
        export.param_file({"MOT_THST_HOVER": 0.9}, "a reason")
