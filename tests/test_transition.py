"""Tests for VTOL transition parameter optimization and longitudinal simulation."""

from pathlib import Path

from ardumorph import params, predict, spec, transition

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
