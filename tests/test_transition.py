"""Tests for VTOL transition parameter optimization, tiltrotor safety, and longitudinal simulation."""

import tomllib
from pathlib import Path

import pytest

from ardumorph import params, physics, predict, spec, transition

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


def test_vtol_transition_params_and_simulation():
    for name in ("quadplane", "tiltrotor", "wing45", "tandem"):
        p = predict.predict(spec.load_spec(EXAMPLES / f"{name}.toml"), iters=120)
        params.check(p.values)
        assert "Q_ASSIST_SPEED" in p.values and "Q_TRANSITION_MS" in p.values
        if "AIRSPEED_MIN" in p.values:
            assert p.values["Q_ASSIST_SPEED"] < p.values["AIRSPEED_MIN"], (name, p.values["Q_ASSIST_SPEED"], p.values["AIRSPEED_MIN"])
        assert "Q_P_D_POS_P" in p.values and "Q_P_D_VEL_P" in p.values
        assert "Q_P_POSZ_P" not in p.values and "Q_P_VELZ_P" not in p.values
        assert "PTCH_TRIM_DEG" in p.values
        fwd = transition.simulate_transition(p.vehicle, p.values, "forward")
        back = transition.simulate_transition(p.vehicle, p.values, "back")
        assert fwd.max_alt_error_m < 1.0, (name, fwd)
        assert back.max_alt_error_m < 1.0, (name, back)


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

