"""Tests for VTOL transition parameter optimization, tiltrotor safety, and relative longitudinal equilibrium checks.

Note: `transition.simulate_transition()` uses an idealized continuous lift-canceling vertical controller
as a relative equilibrium sanity check across parameter sets, NOT a quantitative predictor of ArduPlane
TECS/Q_P_D altitude excursions (see `docs/results.md` for actual ArduPlane 4.7 SITL transition excursions).
"""

import tomllib
from pathlib import Path

import pytest

from ardumorph import params, physics, predict, spec, transition

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


def test_vtol_transition_params_and_equilibrium_sanity():
    """Verify exported transition parameters and relative equilibrium sanity in simulate_transition()."""
    for name in ("quadplane", "tiltrotor", "wing45", "tandem"):
        p = predict.predict(spec.load_spec(EXAMPLES / f"{name}.toml"), iters=120)
        params.check(p.values)
        assert "Q_ASSIST_SPEED" in p.values and "Q_TRANSITION_MS" in p.values
        if "AIRSPEED_MIN" in p.values:
            assert p.values["Q_ASSIST_SPEED"] < p.values["AIRSPEED_MIN"], (name, p.values["Q_ASSIST_SPEED"], p.values["AIRSPEED_MIN"])
        assert "Q_P_D_POS_P" in p.values and "Q_P_D_VEL_P" in p.values
        assert "Q_P_POSZ_P" not in p.values and "Q_P_VELZ_P" not in p.values
        assert "PTCH_TRIM_DEG" in p.values
        # Idealized equilibrium sanity check (not real ArduPlane TECS altitude error)
        fwd = transition.simulate_transition(p.vehicle, p.values, "forward")
        back = transition.simulate_transition(p.vehicle, p.values, "back")
        assert fwd.max_alt_error_m < 1.0, (name, fwd)
        # A motor tailsitter flies AIRSPEED_MIN at 1.2 x the maximum-mass wing stall speed, so this simplified model starts
        # its pitch-up faster and the wing lift gives a small climb (wing45: 2.0 m). A sink is the hazard: it stays below 1 m.
        assert back.sink_m < 1.0, (name, back)
        assert back.climb_m < (2.5 if name in ("wing45", "tandem") else 1.0), (name, back)


def test_tiltrotor_mask_validation_and_quadx_vectored_yaw():
    raw = tomllib.loads((EXAMPLES / "tiltrotor.toml").read_text(encoding="utf8"))
    # Quad X diagonal mask (3 = M1 FR + M2 RL) and out-of-range masks must be rejected.
    for bad_mask in (0, 1, 3, 16):
        bad = {**raw, "vtol": {**raw["vtol"], "tilt_mask": bad_mask}}
        with pytest.raises(spec.SpecError, match="tilt_mask"):
            spec.parse_spec(bad)

    # Quad X dual-front (5 = M1 FR + M3 FL) with tilt_type = 2 models vectored yaw and tilt servo lag.
    v_vec = physics.analyze(spec.parse_spec(raw))
    v_std = physics.analyze(spec.parse_spec({**raw, "vtol": {**raw["vtol"], "tilt_type": 0}}))
    assert v_vec.min.tau_z == 0.0
    assert v_vec.min.sat[2] == pytest.approx(1.0)
    assert v_vec.min.tau_axes is not None and v_vec.min.tau_axes[2] == pytest.approx(v_vec.spec.vtol.tilt_tau)
    assert v_vec.min.ka[2] > v_std.min.ka[2]


def test_tricopter_tiltrotor_mot4_bitmask_and_vtol_field_ranges():
    """H-7 / M-2: Tricopter (class 7) uses MOT_1 (1), MOT_2 (2), MOT_4 (8), skipping MOT_3 (4); vtol fields are range-checked."""
    raw = tomllib.loads((EXAMPLES / "tricopter_tiltrotor.toml").read_text(encoding="utf8"))

    # Default tilt_mask for Tricopter all-3-tilt must be 11 (1 + 2 + 8), not 7 (which sets MOT_3 yaw servo bit).
    no_mask = {**raw, "vtol": {k: v for k, v in raw["vtol"].items() if k != "tilt_mask"}}
    s_default = spec.parse_spec(no_mask)
    assert s_default.vtol.tilt_mask == 11
    v_all = physics.analyze(s_default)
    assert v_all.min.ka[2] > 0

    # Explicit mask = 11 (MOT_1 + MOT_2 + MOT_4) is valid; mask = 4 or 7 (sets MOT_3) must be rejected.
    assert spec.parse_spec({**raw, "vtol": {**raw["vtol"], "tilt_mask": 11}}).vtol.tilt_mask == 11
    for bad_mask in (4, 7, 15):
        with pytest.raises(spec.SpecError, match="tilt_mask"):
            spec.parse_spec({**raw, "vtol": {**raw["vtol"], "tilt_mask": bad_mask}})

    # M-2: vtol.tilt_type, tilt_max_deg, and tilt_yaw_angle_deg must be validated in spec.py.
    with pytest.raises(spec.SpecError, match="tilt_type"):
        spec.parse_spec({**raw, "vtol": {**raw["vtol"], "tilt_type": 3}})
    with pytest.raises(spec.SpecError, match="tilt_max_deg"):
        spec.parse_spec({**raw, "vtol": {**raw["vtol"], "tilt_max_deg": 90.0}})
    with pytest.raises(spec.SpecError, match="tilt_yaw_angle_deg"):
        spec.parse_spec({**raw, "vtol": {**raw["vtol"], "tilt_yaw_angle_deg": 45.0}})


def test_tiltrotor_rate_dn_forward_and_rate_up_back_respect_tilt_rate_dps():
    raw = tomllib.loads((EXAMPLES / "tiltrotor.toml").read_text(encoding="utf8"))
    capped = {**raw, "vtol": {**raw["vtol"], "tilt_rate_dps": 25.0}}
    v = physics.analyze(spec.parse_spec(capped))
    tp = transition.transition_params(v, v.spec.airspeed_min, v.spec.cruise)
    assert tp["Q_TILT_RATE_DN"] <= 25.0
    assert tp["Q_TILT_RATE_UP"] <= 25.0

    # ArduPlane semantics: Q_TILT_RATE_DN controls hover -> FW; Q_TILT_RATE_UP controls FW -> hover.
    base = {**tp, "AIRSPEED_CRUISE": v.spec.cruise, "AIRSPEED_MIN": v.spec.airspeed_min}
    fast_fwd = transition.simulate_transition(v, {**base, "Q_TILT_RATE_DN": 60.0, "Q_TILT_RATE_UP": 15.0}, "forward")
    slow_fwd = transition.simulate_transition(v, {**base, "Q_TILT_RATE_DN": 15.0, "Q_TILT_RATE_UP": 60.0}, "forward")
    assert slow_fwd.duration_s > fast_fwd.duration_s

    # Q_TILT_RATE_DN = 0 inherits Q_TILT_RATE_UP.
    inherit = transition.simulate_transition(v, {**base, "Q_TILT_RATE_DN": 0.0, "Q_TILT_RATE_UP": 60.0}, "forward")
    assert inherit.duration_s == pytest.approx(fast_fwd.duration_s, abs=1e-6)




def test_motor_only_tailsitter_back_transition_throttle_is_a_quarter_of_hover_thrust():

    v = physics.analyze(spec.load_spec(EXAMPLES / "wing45.toml"))
    thr = transition.transition_params(v, 12.0, 17.0)["Q_TAILSIT_THR_VT"]
    lin = lambda a: (a / 100 - physics.SPIN_MIN) / (physics.SPIN_MAX - physics.SPIN_MIN)  # actuator_to_thrust before the curve
    thrust = lambda c: (1 - v.prop.expo) * c + v.prop.expo * c * c
    assert 100 * physics.SPIN_MIN < thr < 100 * physics.SPIN_MAX
    assert thrust(lin(thr)) == pytest.approx(0.25 * v.min.hover, abs=0.01)


def test_motor_only_tailsitter_gives_attitude_priority_in_manual_throttle_modes_too(monkeypatch):
    monkeypatch.setattr(predict, "UPSET_CHECK", False)
    p = predict.predict(spec.load_spec(EXAMPLES / "wing45.toml"), iters=20)
    assert p.values["ATC_THR_MIX_MAN"] == p.values["ATC_THR_MIX_MAX"] == predict.THR_MIX_MAX
    assert params.plane(p.values)["Q_A_THR_MIX_MAN"] == predict.THR_MIX_MAX


def test_airspeed_min_keeps_twenty_percent_above_the_model_stall():
    """AIRSPEED_MIN is 1.2 times the stall speed of the wing model, not of an assumed lift coefficient of 1.2."""
    import math

    import numpy as np

    from ardumorph import aero, fixedwing

    for name in ("wing45", "tandem"):
        v = physics.analyze(spec.load_spec(EXAMPLES / f"{name}.toml"))
        alpha = np.radians(np.linspace(0.0, 30.0, 301))
        lift = sum(w.area * abs(math.cos(w.dihedral)) * aero.coefficients(alpha, w.span**2 / w.area, v.spec.cd0)[0].max() for w in v.spec.wings)
        v_stall = math.sqrt(2 * v.max.mass * physics.G / (physics.RHO * lift))
        v_min, cruise, _ = fixedwing._airspeed_bounds(v)
        assert v_min >= min(1.2 * v_stall, 0.85 * cruise) - 1e-9, (name, v_min, v_stall)


def test_a_nose_heavy_flying_wing_gets_a_trim_warning_and_a_faster_airspeed_min():
    import dataclasses

    import numpy as np

    from ardumorph import fixedwing

    wing = spec.load_spec(EXAMPLES / "flying_wing.toml")
    payload = wing.mass_max - wing.mass_min
    good = physics.analyze(wing)
    assert fixedwing.pitch_trim(good, payload, wing.airspeed_min, fixedwing.BANK_LOAD) < fixedwing.TRIM_LIMIT
    assert not any(w.startswith("Pitch trim") for w in physics.warnings(good))
    # CG 45 % MAC ahead of the neutral point: the trim in a 45 deg turn needs more than the full elevon travel
    heavy = dataclasses.replace(wing, wings=[dataclasses.replace(wing.wings[0], position=np.array([0.04, 0.0, 0.0]))])
    assert fixedwing.pitch_trim(physics.analyze(heavy), payload, 13.0, fixedwing.BANK_LOAD) > 1.0
    assert any(w.startswith("Pitch trim") for w in physics.warnings(physics.analyze(heavy)))
    auto = physics.analyze(dataclasses.replace(heavy, airspeed_min=None))
    assert fixedwing._airspeed_bounds(auto)[0] > 13.0


def test_wing_cm0_gives_a_pitching_moment_and_reflex_reduces_the_flying_wing_trim():
    import dataclasses
    import math

    import numpy as np

    from ardumorph import aero, fixedwing

    wing = spec.load_spec(EXAMPLES / "flying_wing.toml")
    w0 = wing.wings[0]
    assert w0.cm0 == 0.0
    # no lift and no sweep: the only pitching moment is cm0 * q * S * c, nose up for a positive cm0
    flat = dataclasses.replace(w0, sweep=0.0, incidence=0.0, cm0=0.05)
    v = np.array([20.0, 0.0, 0.0])
    m = aero.wing_loads(flat, flat.position, v, np.zeros(3), 0.0)[1]
    expected = 0.5 * aero.RHO * 20.0**2 * flat.area * (flat.area / flat.span) * 0.05
    assert math.isclose(m[1], expected, rel_tol=1e-4) and abs(m[0]) < 1e-12 and abs(m[2]) < 1e-12
    # a nose-heavy wing: reflex (cm0 > 0) holds part of the nose-down moment, so the elevon trim falls
    payload = wing.mass_max - wing.mass_min
    heavy = dataclasses.replace(w0, position=np.array([0.08, 0.0, 0.0]))
    plain = fixedwing.pitch_trim(physics.analyze(dataclasses.replace(wing, wings=[heavy])), payload, 15.0)
    reflex = fixedwing.pitch_trim(physics.analyze(dataclasses.replace(wing, wings=[dataclasses.replace(heavy, cm0=0.02)])), payload, 15.0)
    assert reflex < 0.8 * plain, (plain, reflex)


def test_wing_cm0_is_read_from_the_spec_and_checked(tmp_path):
    import pytest

    text = (EXAMPLES / "flying_wing.toml").read_text().replace("sweep_deg = 22.0", "sweep_deg = 22.0\ncm0 = 0.02")
    (tmp_path / "a.toml").write_text(text)
    assert spec.load_spec(tmp_path / "a.toml").wings[0].cm0 == 0.02
    (tmp_path / "b.toml").write_text(text.replace("cm0 = 0.02", "cm0 = 0.5"))
    with pytest.raises(spec.SpecError, match="cm0"):
        spec.load_spec(tmp_path / "b.toml")


@pytest.mark.parametrize("name", ["wing45", "tandem"])
def test_the_exported_airspeed_min_of_a_motor_tailsitter_is_above_its_heavy_stall(name):
    """predict() takes AIRSPEED_MIN of a motor tailsitter from the trim scan where the wing reaches the stall angle. It must
    be the scan at maximum mass. Before, it was the minimum-mass scan: wing45 got 10 m/s, and the heavy wing stalls at 10.9."""
    from ardumorph import predict as pr

    v = physics.analyze(spec.load_spec(EXAMPLES / f"{name}.toml"))
    index, trims, stall, _ = pr._wing_schedule(v, {"minimum mass": (v.min, 0.0), "maximum mass": (v.max, v.spec.mass_max - v.spec.mass_min)})
    heavy_stall = float(trims["maximum mass"][index.index(stall[1])].airspeed)
    p = pr.predict(v.spec, iters=20)
    assert p.values["AIRSPEED_MIN"] >= heavy_stall - 0.5  # rounded to whole m/s



@pytest.mark.parametrize("name", ["tiltrotor", "tricopter_tiltrotor", "bicopter_tiltrotor"])
def test_tilt_rates_are_whole_numbers(name):
    """Q_TILT_RATE_UP and Q_TILT_RATE_DN are AP_Int16: the firmware cuts 34.6 to 34 and the upload sees another value."""
    values = predict.predict(spec.load_spec(Path(__file__).parent.parent / f"examples/{name}.toml"), iters=10).values
    for key in ("Q_TILT_RATE_UP", "Q_TILT_RATE_DN"):
        assert values[key] == int(values[key]), f"{key} = {values[key]}"
