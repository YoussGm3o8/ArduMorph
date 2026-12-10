"""Short flights in ArduCopter and ArduPlane SITL. Run with: pytest -m sitl (needs ARDUMORPH_SITL_BIN)."""

from pathlib import Path

import pytest

from ardumorph import cli, logs, params, sitl
from ardumorph.predict import predict
from ardumorph.spec import load_spec

ROOT = Path(__file__).parent.parent


@pytest.mark.sitl
def test_predicted_parameters_and_adapter_fly(capsys):
    prediction = predict(load_spec(ROOT / "examples" / "quad10.toml"), iters=150)
    # no payload: the script starts with the maximum-mass set, then the mass factor goes to 0
    with sitl.Sitl(prediction.vehicle, ROOT / "local/sitl/pytest", prediction.values, prediction.script,
                   payload=0.0, speedup=8, instance=5) as s:
        s.pump(until=lambda: any("ArduMorph adapter loaded" in text for text in s.texts), timeout=30)
        s.pump(2)  # the first parameter write is 1 s after the load message
        for name, value in (prediction.values | prediction.high).items():
            assert s.get_param(name) == pytest.approx(value, rel=1e-3, abs=1e-6), name
        s.takeoff(10)
        s.pump(8)
        assert 9 < s.alt < 13
        s.land()
        log = s.log_path()

    messages = logs.read(log, ["RATE", "AMRF"])
    assert len(messages["RATE"]["t"]) > 1000
    assert messages["AMRF"]["Lam"][0] == 1.0 and messages["AMRF"]["Lam"].min() < 0.1
    assert messages["AMRF"]["GR"].min() == 1.0  # the oscillation guard did not act

    cli.main(["analyze", str(log)])
    assert "roll: rate_error_rms_deg_s" in capsys.readouterr().out


@pytest.mark.sitl
def test_parameters_have_their_quadplane_names_and_fly_on_arduplane():
    prediction = predict(load_spec(ROOT / "examples" / "quad10.toml"), iters=150)
    values = {k: v for k, v in prediction.values.items() if not k.startswith(("SCR_", "LOG_"))}  # standard frame: no script
    with sitl.Sitl(prediction.vehicle, ROOT / "local/sitl/pytest_plane", values, payload=0.0, speedup=8, instance=5, plane=True) as s:
        s.wait_ready()
        for name, value in params.plane(values).items():
            assert s.get_param(name) == pytest.approx(value, rel=1e-3, abs=1e-6), name
        assert s.get_param("SCHED_LOOP_RATE") == 400
        s.takeoff(10)
        s.pump(8)
        assert 9 < s.alt < 13
        s.land()
        log = s.log_path()
    messages = logs.read(log, ["RATE", "PIQR"])
    assert len(messages["RATE"]["t"]) > 1000 and len(messages["PIQR"]["t"]) > 1000


@pytest.mark.sitl
def test_wing_setup_parameters_exist_in_arduplane():
    import numpy as np

    from ardumorph import export
    from ardumorph.physics import analyze

    v = analyze(load_spec(ROOT / "examples" / "wing45.toml"))
    gains = np.array([[0.1, 0.5, 0.005, 20.0, 0.0, 4.5], [0.07, 0.5, 0.004, 20.0, 0.0, 4.5], [1.0, 0.5, 0.0, 0.0, 10.0, 6.0]])
    values = {k: x for k, x in (export.fixed(v) | export.scheduled(v, v.min, gains) | {"ATC_ANGLE_MAX": 42.0}).items() if not k.startswith("SCR_")}
    with sitl.Sitl(v, ROOT / "local/sitl/pytest_wing", values, payload=0.0, speedup=8, instance=5) as s:
        s.wait_ready()
        for name, value in export.firmware_values(v, values).items():
            assert s.get_param(name) == pytest.approx(value, rel=1e-3, abs=1e-6), name
