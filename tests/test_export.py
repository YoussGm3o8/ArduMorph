"""Export checks: the parameter file follows the Methodic Configurator rules and the limits table."""

import math
import re
from pathlib import Path

import numpy as np
import pytest
from conftest import example

from ardumorph import export, params, physics
from ardumorph.physics import analyze
from ardumorph.spec import SpecError, load_spec, parse_spec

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
    banner = "\n".join(export._report_banner(v, False, 1.0, 1.0, False))
    assert "Q_TRIM_PITCH = -45" in banner and "[-10, 10]" in banner
    first = "\n".join(export._report_banner(v, False, 0.7, 1.0, True))
    assert "hover loop bandwidth" in first and "`ardumorph calibrate`" in first


def test_the_first_flight_report_offers_calibration_only_where_it_works():
    plane = "\n".join(export._report_banner(analyze(load_spec(EXAMPLES / "plane.toml")), False, 0.7, 1.0, True))
    heli = "\n".join(export._report_banner(analyze(load_spec(EXAMPLES / "heli500.toml")), False, 0.7, 1.0, True))
    quad = "\n".join(export._report_banner(analyze(load_spec(EXAMPLES / "quad10.toml")), False, 0.7, 1.0, True))
    assert "not available for this frame" in plane and "ardumorph calibrate" not in plane
    assert "`ardumorph calibrate`" in heli
    assert "`ardumorph calibrate`" in quad and "hover loop" not in quad


def test_the_report_gives_the_lean_limit_that_holds_altitude():
    v = analyze(load_spec(EXAMPLES / "quad10.toml"))
    text = "\n".join(export._report_model(v))
    ends = [physics.pack_ends(v, c) for c in (v.min, v.max)]
    full = [min(export.lean_limit(c), e.lean_full) for c, e in zip((v.min, v.max), ends)]
    lean = full[1]
    assert (f"| Lean limit that holds altitude, full / empty pack (deg) | {full[0]:.0f} / {ends[0].lean_empty:.0f} "
            f"| {full[1]:.0f} / {ends[1].lean_empty:.0f} |") in text
    assert f"{9.80665 * math.tan(math.radians(lean)):.1f} |" in text and "ATC_ANGLE_MAX" in text


def test_multirotor_aero_drag_area_parsing():
    raw = example("quad10")
    est = parse_spec(raw)
    assert not est.body_drag_area_given and est.body_drag_area > 0
    given = parse_spec(raw | {"aero": {"body_drag_area_m2": 0.04}})
    assert given.body_drag_area == pytest.approx(0.04) and given.body_drag_area_given
    for bad in ({"cruise_ms": 15.0}, {"body_drag_area_m2": 0.04, "cd0": 0.03}, {}, {"body_drag_area_m2": 0.0}):
        with pytest.raises(SpecError):
            parse_spec(raw | {"aero": bad})


def test_report_level_speed_falls_with_drag_and_with_the_thrust_at_speed():
    raw = example("quad10")
    v1 = analyze(parse_spec(raw | {"aero": {"body_drag_area_m2": 0.04}}))
    v4 = analyze(parse_spec(raw | {"aero": {"body_drag_area_m2": 0.16}}))
    for case1, case4 in ((v1.min, v4.min), (v1.max, v4.max)):
        th_def = min(export.ANGLE_MAX_DEFAULT, export.lean_limit(case1))
        drag_only = math.sqrt(2 * case1.mass * 9.80665 * math.tan(math.radians(th_def)) / (1.225 * 0.04))
        assert export.level_speed(v4, case4, th_def) < export.level_speed(v1, case1, th_def) <= drag_only + 1e-6
        # at any lean the speed is finite: the thrust of the tilted rotors falls with the inflow
        assert export.level_speed(v1, case1, 89.0) < 100.0
    text1 = "\n".join(export._report_model(v1))
    text_est = "\n".join(export._report_model(analyze(parse_spec(raw))))
    v_min_1 = export.level_speed(v1, v1.min, min(export.ANGLE_MAX_DEFAULT, export.lean_limit(v1.min)))
    v_max_1 = export.level_speed(v1, v1.max, min(export.ANGLE_MAX_DEFAULT, export.lean_limit(v1.max)))
    assert f"| Max level speed / steady wind at default lean (m/s) | {v_min_1:.1f} | {v_max_1:.1f} |" in text1
    assert "given in `[aero] body_drag_area_m2`" in text1 and "drag of the rotors" in text1
    assert "estimated from body, battery, motors and arms" in text_est
    # Heli and winged reports do not include multirotor level speed rows
    assert "| Max level speed / steady wind" not in "\n".join(export._report_model(analyze(load_spec(EXAMPLES / "heli500.toml"))))
    assert "| Max level speed / steady wind" not in "\n".join(export._report_model(analyze(load_spec(EXAMPLES / "wing45.toml"))))


def test_report_warns_when_high_drag_speed_is_below_wp_spd_default():
    raw = example("quad10")
    normal = "\n".join(export._report_model(analyze(parse_spec(raw))))
    assert "WP_SPD" not in normal
    high_drag = "\n".join(export._report_model(analyze(parse_spec(raw | {"aero": {"body_drag_area_m2": 0.25}}))))
    assert "**High drag for default waypoint speed:**" in high_drag and "`WP_SPD`" in high_drag


def test_the_report_says_that_fast_propeller_tips_make_the_speed_too_high():
    """The model has one thrust coefficient at all tip speeds. Before, the warning did not say what that does to the values of the report,
    and it did not look at the airspeed: tips at 240 m/s in a flight at 100 m/s passed."""
    raw = {"name": "fast_quad", "frame": {"class": 1, "type": 1, "size_m": 0.24}, "mass": {"min_kg": 2.2, "max_kg": 2.2, "body_size_m": [0.08, 0.08, 0.45]},
           "battery": {"cells": 14, "mass_kg": 0.95, "size_m": [0.05, 0.045, 0.25]},
           "motor": {"kv": 1300, "mass_kg": 0.11, "stator_diameter_mm": 28, "stator_height_mm": 15},
           "prop": {"diameter_in": 5, "pitch_in": 5, "blades": 2}, "aero": {"body_drag_area_m2": 0.003}}
    row, note = "| Propeller tip speed at full throttle and that speed (m/s) |", "**Fast propeller tips:**"
    seen = {}
    for kv in (400, 700, 1300):
        raw["motor"]["kv"] = kv
        v = analyze(parse_spec(raw))
        tip, text = physics.tip_speed(v), "\n".join(export._report_model(v))
        total = math.hypot(tip, export.level_speed(v, v.max, 89.0))
        assert f"{row} {total:.0f} | {total:.0f} |" in text
        seen[kv] = (tip > 260, total > 260, note in text, any("thrust and level speed are lower" in w for w in physics.warnings(v)))
    assert seen == {400: (False, False, False, False), 700: (False, True, True, False), 1300: (True, True, False, True)}


def test_the_report_warns_when_the_empty_pack_cannot_hover():
    raw = example("x8_coax")
    text = "\n".join(export._report_model(analyze(parse_spec(raw))))
    assert "| Thrust to weight with battery sag, full / empty pack |" in text and "BATT_MONITOR" in text
    assert "**Cannot hover at the end of the pack:**" in text
    raw["battery"]["cell_v_min"] = 3.7  # land earlier
    assert "Cannot hover at the end of the pack" not in "\n".join(export._report_model(analyze(parse_spec(raw))))


@pytest.mark.parametrize("kv", [420, 215])
def test_the_notch_of_unequal_rotors_covers_all_of_them_and_keeps_q_above_zero(kv):
    """ArduPilot sets Q = 0 when the centre is not above half the bandwidth. The stopband must also reach the fastest rotor."""
    d = example("tricopter_tiltrotor")
    d["motors"][0] |= {"diameter_in": 22, "kv": kv}  # a slow rear rotor: a speed ratio of 2 and 3.4
    v = analyze(parse_spec(d))
    hzs = physics.hover_frequencies(v)
    out = export.notch(v, False)
    hz, bw = out["INS_HNTCH_FREQ"], out["INS_HNTCH_BW"]
    assert out["INS_HNTCH_OPTS"] == 0  # an old option (a notch for each motor) has a longer delay than the model
    assert hz > 0.5 * bw
    assert hz - bw / 2 <= hzs.min() and hz + bw / 2 >= hzs.max()


def test_an_arduplane_vtol_gets_the_loop_rate_of_the_tune():
    """ArduPlane defaults SCHED_LOOP_RATE to 300 Hz with Q_ENABLE; the tune runs at controller.loop_hz."""
    for name in ("quadplane", "tiltrotor", "wing45"):
        v = analyze(load_spec(EXAMPLES / f"{name}.toml"))
        assert export.fixed(v).get("SCHED_LOOP_RATE") == 400, name


def test_the_report_of_a_plane_has_no_rotor_placeholders():
    """A plane without rotors has a placeholder hover case (authority 10, thrust to weight 2). Before, the report printed it as
    data, asked for the arm mass, did not say that the battery mass is an estimate, named the variants of a multirotor and
    left out the rate FF."""
    from ardumorph.predict import predict

    p = predict(load_spec(EXAMPLES / "plane.toml"), iters=30)
    assert "Authority" not in p.report and "Morphology" not in p.report
    assert "mass.arm_kg" not in p.report and "`battery.mass_kg`" in p.report
    assert "slow motor or servo" in p.report and "arm mode" not in p.report
    assert "| Axis | Rate P | Rate I | Rate D | Rate FF |" in p.report
    row = next(line for line in p.report.splitlines() if line.startswith("| pitch |"))
    assert float(row.split("|")[5]) == pytest.approx(p.values["PTCH_RATE_FF"], rel=1e-3)


def test_the_lean_limit_of_the_full_pack_includes_the_battery_sag():
    """quad5 has thrust to weight 9.6 at the full voltage and 6.8 with the sag of the pack. Before, the report gave the firmware
    limit acos(hover / 0.8) = 85 deg, where 0.8 of the thrust that the pack can give holds only 0.47 of the weight."""
    v = analyze(load_spec(EXAMPLES / "quad5.toml"))
    text = "\n".join(export._report_model(v))
    ends = physics.pack_ends(v, v.min)
    lean = float(re.search(r"\| Lean limit that holds altitude, full / empty pack \(deg\) \| (\d+) / (\d+) \|", text)[1])
    assert lean < math.degrees(math.acos(v.min.hover / 0.8)) - 3
    assert 0.8 * ends.twr_full * math.cos(math.radians(lean)) == pytest.approx(1.0, abs=0.06)
