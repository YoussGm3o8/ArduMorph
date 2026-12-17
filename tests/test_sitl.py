"""Short flights in ArduCopter and ArduPlane SITL. Run with: pytest -m sitl (needs ARDUMORPH_SITL_BIN)."""

from pathlib import Path

import numpy as np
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
    from ardumorph import export

    prediction = predict(load_spec(ROOT / "examples" / "wing45.toml"), iters=120)
    values = {k: x for k, x in prediction.values.items() if not k.startswith("SCR_")}
    with sitl.Sitl(prediction.vehicle, ROOT / "local/sitl/pytest_wing", values, payload=0.0, speedup=8, instance=5) as s:
        s.wait_ready()
        for name, value in export.firmware_values(prediction.vehicle, values).items():
            assert s.get_param(name) == pytest.approx(value, rel=1e-3, abs=1e-6), name


def test_airframe_rough_perturbations_and_small_frame_flex():
    from ardumorph import physics

    v_small = physics.analyze(load_spec(ROOT / "examples" / "quad5.toml"))
    af_small = sitl.Airframe(v_small, payload=0.0, rough=sitl.Rough(seed=7))
    assert 0.0 < af_small.flex_hz <= 0.45 * sitl.SENSOR_HZ
    assert 0.002 <= af_small.delay_s <= 0.008

    # Voltage sag lowers steady-state rotor speed; transport delay defers step response; spindown is slower than spinup.
    v = physics.analyze(load_spec(ROOT / "examples" / "quad10.toml"))
    clean = sitl.Airframe(v, payload=0.0)
    sagged = sitl.Airframe(v, payload=0.0, rough=sitl.Rough(seed=1, noise=0.0, vibration=0.0, flex=False, airframe=False,
                                                           voltage_sag=0.10, spindown_factor=0.5, delay_ms=(6.0, 6.0), gust=0.0))
    for _ in range(4):  # 4 ms < 6 ms transport delay -> sagged rotors stay at 0 while clean rotors accelerate
        clean.step([1600] * 4, 0.001)
        sagged.step([1600] * 4, 0.001)
    assert clean.rotor.mean() > 10.0 and sagged.rotor.mean() == 0.0

    for _ in range(600):
        clean.step([1600] * 4, 0.001)
        sagged.step([1600] * 4, 0.001)
    assert sagged.rotor.mean() < clean.rotor.mean() * 0.96  # voltage sag reduces steady RPM

    # Asymmetric spin-down slows deceleration relative to symmetric braking.
    w_clean_0, w_sag_0 = clean.rotor.mean(), sagged.rotor.mean()
    for _ in range(40):
        clean.step([1000] * 4, 0.001)
        sagged.step([1000] * 4, 0.001)
    drop_clean = (w_clean_0 - clean.rotor.mean()) / w_clean_0
    drop_sag = (w_sag_0 - sagged.rotor.mean()) / w_sag_0
    assert drop_sag < drop_clean

    # A small slow-down in hover keeps a positive motor torque: the missing active braking does not change it.
    rough = lambda f: sitl.Rough(seed=1, noise=0.0, vibration=0.0, flex=False, airframe=False, voltage_sag=0.0, spindown_factor=f,
                                 delay_ms=(0.0, 0.0), gust=0.0)
    braking, weak = sitl.Airframe(v, payload=0.0, rough=rough(1.0)), sitl.Airframe(v, payload=0.0, rough=rough(0.6))
    for pwm in [1500] * 800 + [1450] * 30:
        braking.step([pwm] * 4, 0.001)
        weak.step([pwm] * 4, 0.001)
    assert np.allclose(weak.rotor, braking.rotor)

    # External gust perturbs angular rate even under symmetric hover throttle.
    gusty = sitl.Airframe(v, payload=0.0, rough=sitl.Rough(seed=3, noise=0.0, vibration=0.0, flex=False, airframe=False,
                                                         voltage_sag=0.0, spindown_factor=1.0, delay_ms=(0.0, 0.0), gust=0.1))
    gusty.pos[2] = -5.0
    for _ in range(200):
        gusty.step([1500] * 4, 0.0025)
    assert float((gusty.omega**2).sum()) > 1e-6

