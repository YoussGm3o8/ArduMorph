"""One short flight in ArduCopter SITL. Run with: pytest -m sitl (needs ARDUMORPH_SITL_BIN)."""

from pathlib import Path

import pytest

from ardumorph import cli, logs, sitl
from ardumorph.predict import predict
from ardumorph.spec import load_spec

ROOT = Path(__file__).parent.parent


@pytest.mark.sitl
def test_predicted_parameters_and_adapter_fly(capsys):
    prediction = predict(load_spec(ROOT / "examples" / "quad10.toml"), iters=150)
    # no payload: the mass factor must stay at 0 and the parameters at the exported set
    with sitl.Sitl(prediction.vehicle, ROOT / "local/sitl/pytest", prediction.values, prediction.script,
                   payload=0.0, speedup=8, instance=5) as s:
        s.pump(until=lambda: any("ArduMorph adapter loaded" in text for text in s.texts), timeout=30)
        for name, value in prediction.values.items():
            assert s.get_param(name) == pytest.approx(value, rel=1e-3, abs=1e-6), name
        s.takeoff(10)
        s.pump(8)
        assert 9 < s.alt < 13
        s.land()
        log = s.log_path()

    messages = logs.read(log, ["RATE", "AMRF"])
    assert len(messages["RATE"]["t"]) > 1000
    assert messages["AMRF"]["Lam"].max() < 0.1
    assert messages["AMRF"]["GR"].min() == 1.0  # the oscillation guard did not act

    cli.main(["analyze", str(log)])
    assert "roll: rate_error_rms_deg_s" in capsys.readouterr().out
