"""Export checks: the parameter file follows the Methodic Configurator rules and the limits table."""

import math
import re
from pathlib import Path

import numpy as np
import pytest

from ardumorph import export, params
from ardumorph.physics import analyze
from ardumorph.spec import load_spec

EXAMPLES = Path(__file__).parent.parent / "examples"
# rate P, I, D, FLTD, FLTE, angle P for roll, pitch, yaw
TUNED = np.array([[0.08, 0.6, 0.007, 22.0, 0.0, 4.5], [0.08, 0.6, 0.007, 22.0, 0.0, 4.5], [0.6, 0.5, 0.0, 0.0, 15.0, 9.0]])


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
        export.firmware_values(analyze(load_spec(EXAMPLES / "quad10.toml")), {"MOT_THST_HOVER": 0.9})


def test_a_vehicle_with_a_wing_gets_arduplane_names(tmp_path):
    from ardumorph import lua

    v = analyze(load_spec(EXAMPLES / "wing45.toml"))
    low = export.scheduled(v, v.min, TUNED)
    values = export.fixed(v) | low
    export.write(tmp_path, v, values, lua.render(v, low, low, {"angle_p": 1, "accel": 1, "input_tc": 1}), "report")
    names = {line.split(",")[0]: float(line.split(",")[1].split()[0]) for line in (tmp_path / "ardumorph.param").read_text().splitlines()}
    assert names["Q_A_RAT_RLL_P"] == values["ATC_RAT_RLL_P"] and names["Q_M_THST_HOVER"] == values["MOT_THST_HOVER"]
    assert names["Q_TAILSIT_ENABLE"] == 2 and names["Q_TRIM_PITCH"] == pytest.approx(-45) and names["SCHED_LOOP_RATE"] == 400
    assert not any(n.startswith(("ATC_", "MOT_", "PSC_", "FRAME_")) for n in names)
    assert all(len(n) <= 16 for n in names)
    script = (tmp_path / "ardumorph.lua").read_text()
    assert "Q_A_RAT_RLL_P = " in script and 'input_tc = "Q_A_INPUT_TC"' in script and "ATC_" not in script.split("local UPDATE_HZ")[0]
    assert f"view = {v.spec.incidence:.6g}" in script
    banner = "\n".join(export._report_banner(v, False, 1.0, 1.0))
    assert "Q_TRIM_PITCH = -45" in banner and "[-10, 10]" in banner
    first = "\n".join(export._report_banner(v, False, 0.7, 1.0))
    assert "hover loop bandwidth" in first and "`ardumorph calibrate`" in first


def test_the_first_flight_report_offers_calibration_only_where_it_works():
    heli = "\n".join(export._report_banner(analyze(load_spec(EXAMPLES / "heli500.toml")), False, 0.7, 1.0))
    quad = "\n".join(export._report_banner(analyze(load_spec(EXAMPLES / "quad10.toml")), False, 0.7, 1.0))
    assert "not available for this frame" in heli and "ardumorph calibrate" not in heli
    assert "`ardumorph calibrate`" in quad and "hover loop" not in quad


def test_the_report_gives_the_lean_limit_that_holds_altitude():
    v = analyze(load_spec(EXAMPLES / "quad10.toml"))
    text = "\n".join(export._report_model(v))
    lean = math.degrees(math.acos(v.max.hover / 0.8))
    assert f"| Lean limit that holds altitude (deg) | {math.degrees(math.acos(v.min.hover / 0.8)):.0f} | {lean:.0f} |" in text
    assert f"{9.80665 * math.tan(math.radians(lean)):.1f} |" in text and "ATC_ANGLE_MAX" in text
