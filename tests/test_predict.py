"""Predict pipeline checks with the shipped surrogate model."""

import math
from pathlib import Path

import numpy as np
import pytest
from conftest import example

from ardumorph import export, params, physics, surrogate, tune
from ardumorph.predict import MAIDEN_FACTOR, _stall, kind, predict
from ardumorph.spec import load_spec, parse_spec

EXAMPLES = Path(__file__).parent.parent / "examples"
SPEC = EXAMPLES / "quad10.toml"
ITERS = 150


def inside_limits(checks):
    for name, (pm, gm) in checks.items():
        pm_limit, gm_limit = (tune.PM_CROSS_LIMIT, tune.GM_CROSS_LIMIT) if kind(name) == "cross" else (tune.PM_LIMIT, tune.GM_LIMIT)
        if not ((pm >= pm_limit).all() and (gm >= gm_limit).all()):
            return False
    return True


@pytest.fixture(scope="module")
def prediction():
    model = surrogate.load()
    model["spread_limit"] = float("inf")  # the test does not depend on the spread of the shipped model
    return predict(load_spec(SPEC), model, iters=ITERS)


def test_every_flight_case_meets_the_margin_limits(prediction):
    assert len(prediction.checks) == 9  # five flight cases and four cross cases
    assert inside_limits(prediction.checks)
    assert not prediction.maiden


def test_outputs_are_consistent(prediction):
    params.check(prediction.values)
    v = prediction.vehicle
    low = export.scheduled(v, v.min, prediction.tuned["min"])
    high = export.scheduled(v, v.max, prediction.tuned["max"])
    assert low.items() <= prediction.values.items()  # the parameter file holds the minimum-mass set
    assert "local DATA = {" in prediction.script and "Motors_dynamic" in prediction.script
    for table, case in (("low", low), ("high", high)):
        line = next(x for x in prediction.script.splitlines() if x.strip().startswith(f"{table} = "))
        for name, value in case.items():
            assert f"{name} = {value:.6g}" in line
    assert f"u_max = {v.max.hover:.6g}" in prediction.script
    assert "## Stability margins" in prediction.report and "Maiden factor" not in prediction.report


def _everything_outside(monkeypatch):
    full = surrogate.predict
    monkeypatch.setattr(surrogate, "predict", lambda model, inv, plant: (full(model, inv, plant)[0], np.ones(len(inv), bool)))


def test_maiden_factor_outside_the_training_cohort(prediction, monkeypatch):
    _everything_outside(monkeypatch)  # every vehicle is now out of distribution
    maiden = predict(load_spec(SPEC), iters=ITERS)
    assert maiden.maiden and "Maiden factor" in maiden.report
    for case in ("min", "max"):
        lo, _ = tune.bounds(np.array([False, False, True]))
        scale = np.array([MAIDEN_FACTOR, MAIDEN_FACTOR**2, 1.0, 1.0, 1.0, MAIDEN_FACTOR])
        assert np.allclose(maiden.tuned[case], np.maximum(prediction.tuned[case] * scale, lo), rtol=1e-3)
    assert inside_limits(maiden.checks)
    # the takeoff factor needs a calibrated specification; a full tune has none
    assert maiden.takeoff == 1 and "takeoff = 1," in maiden.script
    assert prediction.takeoff == 1 and "takeoff = 1," in prediction.script


def test_takeoff_factor_of_a_calibrated_maiden_tune(prediction, monkeypatch):
    """A calibrated specification with the maiden factor flies roll and pitch at the full bandwidth in the first seconds of a flight."""
    _everything_outside(monkeypatch)
    d = example("quad10")
    v = prediction.vehicle
    d["motor"]["tau_s"] = float(v.min.tau_m)  # the calibration fields, at the model values
    d["mass"]["inertia_kgm2"] = [float(x) for x in np.diag(physics.mass_properties(v.spec, 0.0)[2])]
    maiden = predict(parse_spec(d), iters=ITERS)
    assert maiden.maiden and maiden.takeoff == pytest.approx(1 / maiden.factor) and f"takeoff = {maiden.takeoff:.6g}," in maiden.script
    assert "full bandwidth" in maiden.report


def test_wing_prediction_has_an_airspeed_schedule():
    prediction = predict(load_spec(EXAMPLES / "wing45.toml"), iters=150)
    speed = prediction.speed
    assert speed[0].airspeed == 0 and speed[-1].airspeed == pytest.approx(prediction.vehicle.spec.cruise)
    sensors = [p.sensor for p in speed]
    assert all(b > a for a, b in zip(sensors, sensors[1:]))
    assert any(b.airspeed - a.airspeed < 1.0 for a, b in zip(speed, speed[1:]))  # two points close together: one on each side of the stall
    assert {"own", "cross", "stall"} <= {kind(name) for name in prediction.checks}  # the names keep their groups (app rows and limits)
    for name, (pm, gm) in prediction.checks.items():
        short_time = kind(name) != "own"
        pm_limit, gm_limit = (tune.PM_CROSS_LIMIT, tune.GM_CROSS_LIMIT) if short_time else (tune.PM_LIMIT, tune.GM_LIMIT)
        assert (pm >= pm_limit).all() and (gm >= gm_limit).all(), name
    # less motor authority at cruise: the roll rate P is higher than in hover
    assert speed[-1].low["ATC_RAT_RLL_P"] > 1.2 * speed[0].low["ATC_RAT_RLL_P"]
    assert prediction.values.items() >= speed[0].low.items()
    data = prediction.script.split("local UPDATE_HZ")[0]
    assert data.count("{airspeed = ") == len(speed) - 1 and "mass_ratio = " in data
    names = export.firmware_values(prediction.vehicle, prediction.values)
    assert names["Q_A_ANGLE_MAX"] == pytest.approx(-math.degrees(speed[-1].trims[1].pitch), abs=0.5) and "Q_A_RAT_RLL_P" in names
    assert names["Q_ASSIST_SPEED"] < names["AIRSPEED_MIN"] < names["AIRSPEED_CRUISE"] < names["AIRSPEED_MAX"]
    assert "## Forward flight" in prediction.report and "through the stall" in prediction.report and "inf times" not in prediction.report


def test_a_guard_cut_on_a_correct_vehicle_keeps_margin(prediction):
    """The oscillation guard can operate on noise. The smallest guard factor of ardumorph.lua must not make the vehicle oscillate."""
    assert 'power = term == "I" and 2 or 1' in prediction.script and "GUARD_MIN = 0.25" in prediction.script and "ANGLE_P_SAFE = 0.5" in prediction.script
    both = np.concatenate([prediction.tuned["min"], prediction.tuned["max"]])
    plant = surrogate.plants_of([prediction.vehicle])
    both[:, 5] = np.maximum(both[:, 5], tune.BOUNDS_RP[5][0])  # as the script: the tuner floor, then the guard factor
    cut = both * np.array([0.25, 0.25**2, 0.25, 1.0, 1.0, 0.25])
    cut[:, 5] = np.maximum(cut[:, 5], 0.5)  # ANGLE_P_SAFE
    assert tune.check(plant, cut).pm.min() > tune.PM_CROSS_LIMIT
    plain = both * np.array([0.4, 0.4, 0.4, 1.0, 1.0, 1.0])  # the guard of the first edition
    assert tune.check(plant, plain).pm.min() < tune.PM_CROSS_LIMIT


def test_fixed_mass_standard_frame_enables_hover_learn():
    spec = load_spec(SPEC)
    spec.mass_max = spec.mass_min
    p = predict(spec, iters=50)
    assert p.values["MOT_HOVER_LEARN"] == 2
    assert "optional" in p.report and "fixed_mass" in p.script


def test_stall_ignores_a_scan_with_no_stall():
    """A scan with no stall does not add its largest normal step to the stall interval."""
    smooth = np.radians([0.0, 1.0, 3.0, 4.0, 5.0, 6.0])  # largest step 2 deg, at index 1
    stalled = np.radians([0.0, 1.0, 2.0, 3.0, 10.0, 11.0])  # 7 deg jump at index 3
    assert _stall([smooth, stalled]) == (3, 4)
    assert _stall([smooth, smooth]) is None


def test_a_quadplane_tune_reports_one_rising_progress():
    """The fixed-wing tune and the VTOL tune share one progress bar: it does not go back to zero half way."""
    seen = []
    predict(load_spec(EXAMPLES / "quadplane.toml"), iters=20, progress=seen.append)
    assert seen and all(b >= a for a, b in zip(seen, seen[1:])) and seen[-1] <= 1.0 and max(seen) > 0.5


def test_a_first_flight_tailsitter_scales_the_hover_gains_only():
    """The first flights are hovers. At airspeed a lower rate P brings back the updraft limit cycle (upset.py), so the airspeed
    points keep the gains of the full tune."""
    s = load_spec(EXAMPLES / "wing45.toml")
    full, first = predict(s, iters=40), predict(s, iters=40, first_flight=True)
    assert first.factor < 1.0
    hover_full, hover_first = full.speed[0].low["ATC_RAT_PIT_P"], first.speed[0].low["ATC_RAT_PIT_P"]
    # the exported gains have 4 significant figures
    assert hover_first == pytest.approx(max(first.factor * hover_full, tune.BOUNDS_RP[0][0]), rel=2e-4)
    for a, b in zip(full.speed[1:], first.speed[1:]):
        assert b.low["ATC_RAT_PIT_P"] == pytest.approx(a.low["ATC_RAT_PIT_P"], rel=1e-9)
        assert b.high["ATC_RAT_RLL_P"] == pytest.approx(a.high["ATC_RAT_RLL_P"], rel=1e-9)


def test_the_plane_report_shows_the_exported_gains_and_a_change_from_the_tuner_start():
    plane = predict(load_spec(EXAMPLES / "plane.toml"), iters=20)
    damp = plane.values["YAW2SRV_DAMP"]
    assert f"| yaw damper (YAW2SRV_DAMP) | {damp:.4g} | | | | | |" in plane.report  # one gain, no invented filters
    assert "from the start of the tuner to the refined value: 1.00 times" not in plane.report
    qp = predict(load_spec(EXAMPLES / "quadplane.toml"), iters=20)
    assert "## Tuned gains (ArduPlane fixed-wing)" in qp.report and "| Minimum mass | roll |" in qp.report
    assert f"{qp.values['RLL_RATE_P']:.4g}" in qp.report.split("## Tuned gains (ArduPlane fixed-wing)")[1]


def test_a_large_network_spread_alone_keeps_the_full_bandwidth():
    """x8_coax is inside the training range, but the networks disagree on its maximum-mass case: a poor start, not a reason for the maiden factor."""
    v = physics.analyze(load_spec(EXAMPLES / "x8_coax.toml"))
    model = surrogate.load()
    x, outside = surrogate.encode(surrogate.invariants_of([v]), model["lo"], model["hi"])
    assert not outside.any()
    p = predict(load_spec(EXAMPLES / "x8_coax.toml"), iters=ITERS)
    assert not p.maiden and p.factor == 1.0 and inside_limits(p.checks)


def test_takeoff_check_uses_the_gains_that_the_script_flies(prediction, monkeypatch):
    """ardumorph.lua multiplies the exported (reduced, clamped at the lower bound) roll and pitch gains by the takeoff factor:
    rate P and angle P by s, rate I by s squared. The takeoff check must check these gains, also when a reduced gain is clamped."""
    import ardumorph.predict as pr

    _everything_outside(monkeypatch)
    monkeypatch.setattr(pr, "FIRST_FLIGHT_FACTORS", (0.4,))  # a strong reduction: some reduced gains sit at the lower bound
    calls = []
    checks = pr._checks
    monkeypatch.setattr(pr, "_checks", lambda vehicle, plant, params, pair, **kw: calls.append(np.array(params)) or checks(vehicle, plant, params, pair, **kw))
    d = example("quad10")
    v = prediction.vehicle
    d["motor"]["tau_s"] = float(v.min.tau_m)
    d["mass"]["inertia_kgm2"] = [float(x) for x in np.diag(physics.mass_properties(v.spec, 0.0)[2])]
    calls.clear()
    maiden = predict(parse_spec(d), iters=ITERS)
    exported, checked = calls[-2], calls[-1]  # the passing factor check, then the takeoff check
    lo, _ = tune.bounds(np.array([False, False, True]))
    assert (exported[[0, 1, 3, 4]] <= lo[[0, 1, 0, 1]] + 1e-12).any(), "no clamped gain: the case does not test the bug"
    s = 1 / 0.4
    # rate P and I: the exported gains times the factor
    np.testing.assert_allclose(checked[[0, 1, 3, 4], :2], exported[[0, 1, 3, 4], :2] * np.array([s, s * s]), rtol=1e-12)
    # angle P: the script value (DATA.low and DATA.high) times the factor, floored at the lower bound as ardumorph.lua does
    import re

    data = {part: dict(re.findall(r"(\w+) = ([-\d.e]+)", re.search(part + r" = \{([^}]*)\}", maiden.script).group(1))) for part in ("low", "high")}
    for row, (part, axis) in zip((0, 1, 3, 4), (("low", "RLL"), ("low", "PIT"), ("high", "RLL"), ("high", "PIT"))):
        flown = max(float(data[part][f"ATC_ANG_{axis}_P"]) * s, lo[0, 5])
        assert checked[row, 5] == pytest.approx(flown, rel=1e-3), (row, checked[row, 5], flown)  # the script rounds to 4 digits
    assert maiden.takeoff in (1.0, pytest.approx(s))


def test_sport_profile_needs_a_calibrated_specification_and_gives_more_bandwidth(prediction):
    """profile="sport": margin floor 35 deg / 4.5 dB and 0.1 of the motor-noise weight (the SITL variant of docs/results.md).
    A spec without the calibration fields is refused; the module limits are the standard ones again after the call."""
    with pytest.raises(ValueError, match="calibrate"):
        predict(load_spec(SPEC), iters=30, profile="sport")
    d = example("quad10")
    v = prediction.vehicle
    d["motor"]["tau_s"] = float(v.min.tau_m)
    d["mass"]["inertia_kgm2"] = [float(x) for x in np.diag(physics.mass_properties(v.spec, 0.0)[2])]
    calibrated = parse_spec(d)
    standard = predict(calibrated, iters=ITERS)
    sport = predict(calibrated, iters=ITERS, profile="sport")
    assert (tune.PM_LIMIT, tune.GM_LIMIT, tune.W_JITTER) == (45.0, 6.0, 500.0)
    rate_p = [f"ATC_RAT_{a}_P" for a in ("RLL", "PIT")]
    assert np.mean([sport.values[n] / standard.values[n] for n in rate_p]) > 1.05
    own = [(pm, gm) for name, (pm, gm) in sport.checks.items() if kind(name) == "own"]
    assert min(pm.min() for pm, _ in own) >= 35 and min(gm.min() for _, gm in own) >= 4.5
    assert "sport" in sport.report and "35 deg" in sport.report
    with pytest.raises(ValueError, match="multirotor"):
        predict(load_spec(EXAMPLES / "wing45.toml"), iters=30, profile="sport")
    # the calibration does not measure the motor lag of vane and tilt frames: "calibrate" would send the user in a loop
    with pytest.raises(ValueError, match="matrix multirotors and Tricopters"):
        predict(load_spec(EXAMPLES / "single.toml"), iters=30, profile="sport")


def test_the_report_gives_the_sport_gain_margin_limit_exactly():
    """The sport floor is 4.5 dB. Before, the report rounded it to "4 dB"."""
    from ardumorph import export, tune

    with tune.profile("sport"):
        lines = export._report_margins(load_spec(EXAMPLES / "quad10.toml"), {}, None)
    assert "Limits: phase margin 35 deg, gain margin 4.5 dB." in lines


def test_a_full_tune_just_outside_a_limit_gets_less_bandwidth_and_not_an_error():
    """The calibrated specification of a good simulated hover of quad10. Before, `predict` stopped: 44.3 of 45 deg on roll at middle mass,
    so the documented way from the first hover to the final tune ended in an error."""
    d = example("quad10")
    d["mass"]["inertia_kgm2"] = [0.01079, 0.01182, 0.02229]
    d["motor"]["tau_s"] = 0.1301
    d["prop"] |= {"thrust_max_n": 15.76, "torque_scale": 0.8888}
    p = predict(parse_spec(d))
    assert 0.85 <= p.factor < 1.0 and inside_limits(p.checks)
    assert "**Reduced bandwidth.**" in p.report and "First-flight tune" not in p.report


def test_a_sport_tune_is_not_scaled_down_as_a_maiden(monkeypatch, prediction):
    """Sport needs a calibrated specification, so the surrogate range does not matter. Before, a calibrated vehicle outside
    the surrogate range got the 0.7 maiden factor under --profile sport: a slow tune that the user asked to be fast."""
    import ardumorph.predict as pr

    real = surrogate.predict
    monkeypatch.setattr(surrogate, "predict", lambda *a, **k: (lambda s, o: (s, np.ones_like(o, dtype=bool)))(*real(*a, **k)))
    d = example("quad10")
    v = prediction.vehicle
    d["motor"]["tau_s"] = float(v.min.tau_m)
    d["mass"]["inertia_kgm2"] = [float(x) for x in np.diag(physics.mass_properties(v.spec, 0.0)[2])]
    d["prop"]["thrust_max_n"] = float(v.prop.k_t * v.prop.omega(1.0) ** 2)
    assert pr.predict(parse_spec(d), iters=40).factor < 1.0  # the standard tune keeps the maiden factor
    assert pr.predict(parse_spec(d), iters=40, profile="sport").factor == 1.0


def test_a_servo_yaw_tilt_vehicle_does_not_start_from_the_surrogate(monkeypatch):
    """The surrogate has yaw D = 0; a vectored-yaw tiltrotor tunes yaw D, so it starts from the initial guess."""
    from ardumorph import surrogate

    def refuse(*_a, **_k):
        raise AssertionError("the surrogate start is used with servo yaw")

    monkeypatch.setattr(surrogate, "predict", refuse)
    predict(parse_spec(example("tiltrotor")), iters=20, first_flight=True)
