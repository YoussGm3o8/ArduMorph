"""Short flights in ArduCopter and ArduPlane SITL. Run with: pytest -m sitl (needs ARDUMORPH_SITL_BIN)."""

import json
import math
import tomllib
from dataclasses import replace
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


@pytest.mark.sitl
def test_the_guard_does_not_cut_a_tailsitter_after_an_aborted_transition():
    """FBWB for 4 s and back to QHOVER, two times: the target attitude makes a step at the end of the transition, with no oscillation."""
    prediction = predict(load_spec(ROOT / "examples" / "tailsitter.toml"), iters=150)
    with sitl.Sitl(prediction.vehicle, ROOT / "local/sitl/pytest_abort", prediction.values, prediction.script, speedup=8, instance=5) as s:
        s.pump(3)
        s.takeoff(30)
        s.pump(10)
        for _ in range(2):
            s.mode("FBWB")
            s.pump(4)
            s.mode("QHOVER")
            s.pump(8)
        s.land()
        texts = [str(text) for text in s.texts]
    assert any("Transition FW done" in text for text in texts)
    assert not [text for text in texts if " osc, factor" in text]


@pytest.mark.sitl
@pytest.mark.parametrize("name", ["heli_tandem", "tailsitter"])
def test_a_tandem_helicopter_and_a_surface_tailsitter_fly_quick_sticks(name):
    prediction = predict(load_spec(ROOT / f"examples/{name}.toml"), iters=150)
    with sitl.Sitl(prediction.vehicle, ROOT / f"local/sitl/pytest_{name}", prediction.values, prediction.script, payload=0.0, speedup=8, instance=5) as s:
        s.takeoff(20)
        s.pump(8)
        start = s.sim_time
        s.doublets()
        for pwm in (1700, 1300, 1500):  # yaw
            s.rc[3] = pwm
            s.pump(1.5)
        s.pump(3)
        end, alt = s.sim_time, s.alt
        assert json.dumps(s.lowest < 2.0) == "false"  # a NumPy value here stopped the result file of a wing flight
        s.land()
        att = logs.read(s.log_path(), ["ATT"])["ATT"]
    w = (att["t"] >= start) & (att["t"] <= end)
    assert 15 < alt < 27 and max(abs(att["Des" + a][w] - att[a][w]).max() for a in ("Roll", "Pitch")) < 6.0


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

    # The gust acts through the rotors, as the controls do: the same fraction of the control moment on each axis. A yaw
    # gust as large as the roll gust buried the yaw chirp of a coaxial frame (yaw authority 8 % of roll).
    seen = []
    for _ in range(20000):
        gusty.step([1500] * 4, 0.0025)
        seen.append(gusty._gust.copy())
    control = v.max.ka * v.max.inertia
    size = np.std(seen, axis=0)
    assert size[2] / size[0] == pytest.approx(control[2] / max(control[:2]), rel=0.3)


def test_servo_actuator_dynamics_and_limits():
    import math

    max_ang = math.radians(30.0)
    rate_dps = 200.0
    act = sitl._ServoActuator(channel=0, lo=-max_ang, hi=max_ang, tau=0.02, rate_max=math.radians(rate_dps))
    # First-order + rate-limited step to +max_ang
    dt = 0.001
    prev = 0.0
    for _ in range(20):
        ang = act.step([2000], dt)
        assert (ang - prev) / dt <= math.radians(rate_dps) + 1e-9
        prev = ang
    assert 0.0 < act.angle < max_ang
    # Converges to +max_ang and clamps even when PWM > 2000
    for _ in range(400):
        act.step([2500], dt)
    assert act.angle == pytest.approx(max_ang, abs=1e-4)
    # Clamps at -max_ang
    for _ in range(800):
        act.step([500], dt)
    assert act.angle == pytest.approx(-max_ang, abs=1e-4)


def test_tricopter_yaw_servo_moment_and_channel_map():
    from ardumorph import export, physics

    v = physics.analyze(load_spec(ROOT / "examples" / "tricopter.toml"))
    fns = export.servo_functions(v.spec)
    assert fns["SERVO1_FUNCTION"] == 33 and fns["SERVO2_FUNCTION"] == 34 and fns["SERVO4_FUNCTION"] == 36
    assert fns["SERVO7_FUNCTION"] == 39

    af = sitl.Airframe(v, payload=0.0, servo_map=fns)
    af.pos[2] = -10.0
    # Spin all 3 rotors to hover speed, then deflect yaw servo right (PWM 1800 on SERVO7 -> index 6)
    pwm = [1500] * 16
    pwm[0] = pwm[1] = pwm[3] = 1600  # MOT_1, MOT_2, MOT_4
    pwm[6] = 1500  # neutral yaw servo
    for _ in range(400):
        af.step(pwm, 0.001)
    af.omega[:] = 0.0
    pwm[6] = 1800  # positive yaw command -> yaw right (+M_z)
    for _ in range(100):
        af.step(pwm, 0.001)
    assert af.omega[2] > 0.1  # positive yaw rate

    # Channel map respects remapped SERVOx_FUNCTION (move tail servo from SERVO7 to SERVO10)
    custom = {k: v_fn for k, v_fn in fns.items() if k != "SERVO7_FUNCTION"} | {"SERVO10_FUNCTION": 39}
    af2 = sitl.Airframe(v, payload=0.0, servo_map=custom)
    assert af2.servo_functions[39] == 9
    af2.pos[2] = -10.0
    pwm2 = [1500] * 16
    pwm2[0] = pwm2[1] = pwm2[3] = 1600
    for _ in range(400):
        af2.step(pwm2, 0.001)
    af2.omega[:] = 0.0
    pwm2[9] = 1800
    for _ in range(100):
        af2.step(pwm2, 0.001)
    assert af2.omega[2] > 0.1


def test_tiltrotor_tilt_servo_rotates_thrust_and_vectored_yaw():
    from ardumorph import export, physics

    v = physics.analyze(load_spec(ROOT / "examples" / "tiltrotor.toml"))
    fns = export.servo_functions(v.spec)
    af = sitl.Airframe(v, payload=0.0, servo_map=fns)
    ch_l, ch_r = af.servo_functions[75], af.servo_functions[76]
    # Command full forward tilt (PWM 2000 on both tilt servos)
    pwm = [1500] * 16
    for ch in af._motor_ch:
        pwm[ch] = 1600
    pwm[ch_l] = pwm[ch_r] = 2000
    for _ in range(600):
        af.step(pwm, 0.001)
    # Tilted front rotors (indices 0 and 2) should point forward (+X)
    assert af.rotor_axes[0, 0] > 0.99 and abs(af.rotor_axes[0, 2]) < 0.05
    assert af.rotor_axes[2, 0] > 0.99 and abs(af.rotor_axes[2, 2]) < 0.05
    # Untilt rear rotors (indices 1 and 3) stay vertical (-Z)
    assert af.rotor_axes[1, 2] < -0.99 and af.rotor_axes[3, 2] < -0.99

    # Vectored yaw in hover: left tilts forward (higher PWM), right tilts aft (lower PWM) -> +M_z (yaw right)
    af_y = sitl.Airframe(v, payload=0.0, servo_map=fns)
    af_y.pos[2] = -20.0
    pwm_y = [1500] * 16
    for ch in af_y._motor_ch:
        pwm_y[ch] = 1600
    hover_u = 30.0 / 120.0
    pwm_y[ch_l] = pwm_y[ch_r] = int(1000 + 1000 * hover_u)
    for _ in range(400):
        af_y.step(pwm_y, 0.001)
    af_y.omega[:] = 0.0
    pwm_y[ch_l] = int(1000 + 1000 * (hover_u + 0.15))
    pwm_y[ch_r] = int(1000 + 1000 * (hover_u - 0.15))
    for _ in range(100):
        af_y.step(pwm_y, 0.001)
    assert af_y.omega[2] > 0.1


def test_fixed_wing_control_surface_moment_signs():
    from ardumorph import export, physics

    v = physics.analyze(load_spec(ROOT / "examples" / "plane.toml"))
    fns = export.servo_functions(v.spec)
    ch_ail, ch_elv, ch_rud = fns["SERVO1_FUNCTION"], fns["SERVO2_FUNCTION"], fns["SERVO4_FUNCTION"]
    assert (ch_ail, ch_elv, ch_rud) == (4, 19, 21)

    def run_deflection(ch_idx, pwm_val):
        af = sitl.Airframe(v, payload=0.0, servo_map=fns)
        af.pos[2] = -50.0
        af.vel = np.array([18.0, 0.0, 0.0])
        pwm = [1500] * 16
        pwm[2] = 1000  # throttle off
        pwm[ch_idx] = pwm_val
        for _ in range(100):
            af.step(pwm, 0.001)
        return af.omega.copy()

    # Elevator up (PWM 1800 on ch 1) -> nose-up pitch rate (+omega_y)
    w_elv_up = run_deflection(1, 1800)
    w_elv_dn = run_deflection(1, 1200)
    assert w_elv_up[1] > w_elv_dn[1] + 0.2

    # Aileron right (PWM 1800 on ch 0) -> roll-right rate (+omega_x)
    w_ail = run_deflection(0, 1800)
    assert w_ail[0] > 0.2

    # Rudder right (PWM 1800 on ch 3) -> yaw-right rate (+omega_z)
    w_rud = run_deflection(3, 1800)
    assert w_rud[2] > 0.1


def test_vanes_and_bicopter_and_heli_guard():
    from ardumorph import physics
    from ardumorph.spec import parse_spec

    # SingleCopter vanes produce roll moment in prop wash
    sc_raw = {
        "name": "single",
        "frame": {"class": 8, "type": 0, "size_m": 0.4},
        "mass": {"min_kg": 1.0, "max_kg": 1.0},
        "motor": {"kv": 900, "stator_diameter_mm": 28, "stator_height_mm": 10},
        "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
        "battery": {"cells": 4},
        "vanes": {"area_m2": 0.03, "arm_m": 0.2, "max_deg": 30, "tau_s": 0.03},
    }
    v_sc = physics.analyze(parse_spec(sc_raw, "single"))
    af_sc = sitl.Airframe(v_sc, payload=0.0)
    af_sc.pos[2] = -10.0
    pwm = [1500] * 16
    pwm[4] = 1650  # MOT_5 main rotor
    pwm[0], pwm[2] = 1800, 1200  # roll right vane deflection
    for _ in range(300):
        af_sc.step(pwm, 0.001)
    assert af_sc.omega[0] > 0.1

    # Matrix multirotor keeps _has_actuators False (fast path unchanged)
    v_quad = physics.analyze(load_spec(ROOT / "examples" / "quad10.toml"))
    assert sitl.Airframe(v_quad, payload=0.0)._has_actuators is False



def _heli_pwm(af, roll=0.0, pitch=0.0, col=None, tail=None):
    """H1 swashplate PWM: SERVO1 roll, SERVO2 pitch, SERVO3 collective, SERVO4 tail, SERVO8 RSC at its set point."""
    h = af.heli
    pwm = [1500.0] * 16
    pwm[0], pwm[1] = 1500 + 450 * roll, 1500 + 450 * pitch  # H1 swashplate of ArduPilot: 1500 + 450 x firmware output
    pwm[2] = 1000 + 1000 * (h.col_hover(af.mass) if col is None else col)
    pwm[3] = 1500 + 500 * (h.tail_trim(af.mass) if tail is None else tail)
    pwm[7] = 1000 + 10 * sitl.HELI_PARAMS["H_RSC_SETPOINT"]
    return pwm


def test_heli_plant_hovers_at_the_model_collective_and_tail_trim():
    from ardumorph import physics

    v = physics.analyze(load_spec(ROOT / "examples" / "heli500.toml"))
    af = sitl.Airframe(v, payload=0.0)
    af.heli.rotor = af.heli.omega0  # rotor at head speed
    af.pos[2] = -20.0
    pwm = _heli_pwm(af)
    af.heli.servo[2:] = af.heli.col_hover(af.mass), af.heli.tail_trim(af.mass)  # the servos are in place: the rotor damps a sink rate only slowly
    for _ in range(2000):  # 2 s
        af.step(pwm, 0.001)
    assert abs(af.vel[2]) < 0.05 and np.all(np.abs(af.omega) < 0.02), (af.vel, af.omega)
    # the hover collective of the plant is the hover throttle of the model
    h = v.spec.heli
    theta = math.degrees(h.collective_max) * v.min.hover
    lo, hi = sitl.HELI_PARAMS["H_COL_ANG_MIN"], sitl.HELI_PARAMS["H_COL_ANG_MAX"]
    assert math.isclose(af.heli.col_hover(af.mass), (theta - lo) / (hi - lo), rel_tol=1e-6)


def test_heli_plant_roll_and_pitch_authority_and_damping_follow_the_firmware_cyclic_scale():
    """ArduPilot gives the full cyclic (H_CYC_MAX, set up to the measured cyclic_max_deg) at a firmware output of
    H_CYC_MAX / 4500, so one unit of output is cyclic_max * 4500 / H_CYC_MAX of blade pitch."""
    from ardumorph import physics

    v = physics.analyze(load_spec(ROOT / "examples" / "heli500.toml"))
    per_unit = 1.0  # the model has the firmware cyclic scale (heli.h_cyc_max)
    for axis in (0, 1):
        af = sitl.Airframe(v, payload=0.0)
        af.heli.rotor = af.heli.omega0
        af.pos[2] = -20.0
        u = 0.05  # firmware output
        pwm = _heli_pwm(af, roll=u if axis == 0 else 0.0, pitch=u if axis == 1 else 0.0)
        for _ in range(1200):  # 0.6 s: the rate settles where the flapping damping holds the cyclic moment
            af.step(pwm, 0.0005)
        ka, damp = v.min.ka[axis], v.min.damping[axis]
        assert math.isclose(af.omega[axis], ka * u * per_unit / damp, rel_tol=0.03), (axis, af.omega)  # positive: right roll, nose up


@pytest.mark.sitl
def test_upload_sets_every_parameter_and_starts_the_script(tmp_path):
    """`ardumorph upload` on a SITL with default parameters: every exported value is set (with the reboots that new
    parameters need), the script is written with MAVFTP and runs after the last reboot. With too little memory for the script, the
    firmware does not load it, and the upload tells it."""
    from ardumorph import export, upload

    p = predict(load_spec(ROOT / "examples" / "deadcat7.toml"), iters=30)
    export.write(tmp_path, p.vehicle, p.values, p.script, p.report)
    s = sitl.Sitl(p.vehicle, ROOT / "local/sitl/pytest_upload", {}, None, speedup=1, instance=150)
    with s:
        s.mav.close()  # SERIAL0 is free for the upload link; the reboots reconnect it
        device = f"tcp:127.0.0.1:{5760 + 10 * 150}"
        out = upload.upload(tmp_path, device)
        assert out["script"] == "scripts/ardumorph.lua"
        assert not [w for w in out["warnings"] if "did not start" in w]
        assert out["backup"] and len(upload.read_param_file(out["backup"])) > 500  # all parameters of the vehicle before the set
        assert (ROOT / "local/sitl/pytest_upload/scripts/ardumorph.lua").read_text(encoding="utf-8") == p.script
        m = upload._connect(device, 115200)
        values = upload.read_param_file(tmp_path / "ardumorph.param")
        for name in ("FRAME_CLASS", "SCR_ENABLE", "MOT_THST_EXPO", "INS_HNTCH_FREQ"):  # the running script changes the gains
            if name in values:
                m.param_fetch_one(name)
                got = m.recv_match(type="PARAM_VALUE", condition=f"PARAM_VALUE.param_id=='{name}'", blocking=True, timeout=10)
                assert got is not None and got.param_value == pytest.approx(values[name], rel=1e-5, abs=1e-7), name
        m.close()
        param = tmp_path / "ardumorph.param"
        param.write_text(param.read_text(encoding="utf-8").replace("SCR_HEAP_SIZE,139264", "SCR_HEAP_SIZE,61440"), encoding="utf-8")
        assert [w for w in upload.upload(tmp_path, device)["warnings"] if "did not start" in w]
        s.mav = upload._connect(device, 115200)  # for the exit


@pytest.mark.sitl
@pytest.mark.parametrize("name", ["bicopter_tiltrotor", "tricopter_tiltrotor"])
def test_upload_of_a_tiltrotor_to_a_new_arduplane(tmp_path, name):
    """A new ArduPlane (default parameters): Q_FRAME_CLASS must not reach a boot before Q_TILT_TYPE, or Tailsitter::setup
    saves Q_TAILSIT_ENABLE = 1 and the bicopter tiltrotor stops with a config error. The tilt rates are whole numbers."""
    from ardumorph import export, upload

    p = predict(load_spec(ROOT / "examples" / f"{name}.toml"), iters=30)
    export.write(tmp_path, p.vehicle, p.values, p.script, p.report)
    s = sitl.Sitl(p.vehicle, ROOT / f"local/sitl/pytest_upload_{name}", {}, None, speedup=1, instance=8)
    with s:
        s.mav.close()
        device = f"tcp:127.0.0.1:{5760 + 10 * 8}"
        upload.upload(tmp_path, device)  # raises on a missing parameter or another value
        m = upload._connect(device, 115200)
        for param, want in (("Q_TAILSIT_ENABLE", 0), ("Q_TILT_TYPE", upload.read_param_file(tmp_path / "ardumorph.param")["Q_TILT_TYPE"])):
            m.param_fetch_one(param)
            got = m.recv_match(type="PARAM_VALUE", condition=f"PARAM_VALUE.param_id=='{param}'", blocking=True, timeout=10)
            assert got is not None and got.param_value == want, param
        error = m.recv_match(type="STATUSTEXT", condition="'Config error' in STATUSTEXT.text or 'Config Error' in STATUSTEXT.text",
                             blocking=True, timeout=10)
        assert error is None, error.text
        assert m.recv_match(type="HEARTBEAT", blocking=True, timeout=10) is not None  # still running
        m.close()
        s.mav = upload._connect(device, 115200)


def test_a_run_without_a_script_removes_the_script_of_an_earlier_run(tmp_path, monkeypatch):
    """No SITL binary is started: the constructor only prepares the run directory."""
    from conftest import example

    from ardumorph import physics
    from ardumorph.spec import parse_spec

    binary = tmp_path / "a/b/c/arducopter"
    parm = tmp_path / "Tools/autotest/default_params/copter.parm"
    parm.parent.mkdir(parents=True)
    parm.write_text("")
    monkeypatch.setattr(sitl, "binary", lambda plane, heli: binary)
    run = tmp_path / "run"
    (run / "scripts").mkdir(parents=True)
    (run / "scripts/ardumorph.lua").write_text("-- the script of an earlier run")
    vehicle = physics.analyze(parse_spec(example("quad5")))
    sitl.Sitl(vehicle, run, {"SCR_ENABLE": 1})
    assert not (run / "scripts/ardumorph.lua").exists()
    sitl.Sitl(vehicle, run, {}, "-- new")
    assert (run / "scripts/ardumorph.lua").read_text() == "-- new"


@pytest.mark.parametrize("deg", [8.0, 15.0])
def test_heli_plant_collective_range_follows_the_spec(deg):
    """H_COL_ANG_MAX is the collective limit of the spec: full collective gives the maximum thrust at any collective_max_deg."""
    from ardumorph import physics

    spec = load_spec(ROOT / "examples" / "heli500.toml")
    spec = replace(spec, heli=replace(spec.heli, collective_max=math.radians(deg)))
    af = sitl.Airframe(physics.analyze(spec), payload=0.0)
    assert af.heli.params["H_COL_ANG_MAX"] == pytest.approx(deg)
    assert af.heli.thrust(1.0) == pytest.approx(af.heli.t_max)
    assert 0.2 < af.heli.col_hover(af.mass) < 0.8


TANDEM = tomllib.loads((ROOT / "examples/heli_tandem.toml").read_text(encoding="utf-8"))


def _tandem_pwm(af, roll=0.0, pitch=0.0, yaw=0.0):
    """AP_MotorsHeli_Dual::mix_tandem and AP_MotorsHeli_Swash (H1) at the hover collective."""
    p = af.heli.params
    col = af.heli.col_hover(af.mass) * (p["H_COL_MAX"] - p["H_COL_MIN"]) * 1e-3 + (p["H_COL_MIN"] - 1000) * 1e-3
    dcp = 0.45 * p["H_DCP_SCALER"] * pitch
    pwm = [1500.0] * 16
    pwm[0], pwm[2] = 1500 + 450 * (roll + yaw), 1000 + 1000 * (col + dcp)
    pwm[3], pwm[5] = 1500 + 450 * (roll - yaw), 1000 + 1000 * (col - dcp)
    pwm[7] = 1000 + 10 * p["H_RSC_SETPOINT"]
    return pwm


def _tandem(d=TANDEM):
    from ardumorph import physics
    from ardumorph.spec import parse_spec

    v = physics.analyze(parse_spec(d))
    af = sitl.Airframe(v, payload=0.0)
    af.heli.rotor, af.pos[2] = af.heli.omega0, -50.0
    af.heli.servo[2] = af.heli.servo[5] = (_tandem_pwm(af)[2] - 1000) / 1000
    return v, af


def test_tandem_plant_hovers_at_the_model_collective():
    v, af = _tandem()
    for _ in range(2000):
        af.step(_tandem_pwm(af), 0.001)
    assert abs(af.vel[2]) < 0.05 and np.all(np.abs(af.omega) < 0.02), (af.vel, af.omega)
    p = af.heli.params
    theta = math.degrees(v.spec.heli.collective_max) * v.min.hover
    assert math.isclose(af.heli.col_hover(af.mass), (theta - p["H_COL_ANG_MIN"]) / (p["H_COL_ANG_MAX"] - p["H_COL_ANG_MIN"]), rel_tol=1e-6)


@pytest.mark.parametrize("more", [{}, {"h_dcp_scaler": 0.6}, {"collective_travel_deg": 20.0}, {"h_cyc_max": 4500}])
@pytest.mark.parametrize("axis", [0, 1, 2])
def test_tandem_plant_has_the_authority_of_the_model(axis, more):
    """The plant gets servo pulses only. Its first acceleration, after the servo and flap lags, is the authority of the tuner:
    H_DCP_SCALER and the travel of the collective set the pitch, H_CYC_MAX sets the roll and the yaw."""
    v, af = _tandem(TANDEM | {"heli": TANDEM["heli"] | more})
    u = 0.02
    pwm, dt, rates = _tandem_pwm(af, **{("roll", "pitch", "yaw")[axis]: u}), 0.0005, []
    for _ in range(300):
        af.step(pwm, dt)
        rates.append(af.omega[axis])
    ka, damp, tau, flap = v.min.ka[axis], v.min.damping[axis], v.min.tau_axes[axis], v.min.tau_flap[axis]
    servo = disk = w = 0.0  # the plant of sim.Plant for one axis
    for _ in range(300):
        servo += (u - servo) * dt / (tau - flap)
        if flap:
            disk += (servo - disk - damp / ka * w) / flap * dt
        w += (ka * disk if flap else ka * servo - damp * w) * dt
    assert w > 0 and math.isclose(rates[-1], w, rel_tol=0.06), (rates[-1], w)  # pitch: the model has the small damping of the hubs without the flap lag


def test_tandem_keys_are_checked():
    from ardumorph.spec import SpecError, parse_spec

    with pytest.raises(SpecError, match="tandem"):
        parse_spec(TANDEM | {"frame": {"class": 6, "type": 0}, "heli": {k: x for k, x in TANDEM["heli"].items() if k != "dual_separation_m"} | {"h_dcp_scaler": 0.3}})
    with pytest.raises(SpecError, match="collective_travel_deg"):
        parse_spec(TANDEM | {"heli": TANDEM["heli"] | {"collective_travel_deg": 8.0}})
    with pytest.raises(SpecError, match="180 or less"):
        parse_spec(TANDEM | {"heli": TANDEM["heli"] | {"collective_travel_deg": 4000.0}})


def _biplane(surfaces=True):
    d = tomllib.loads((ROOT / "examples/tailsitter.toml").read_text(encoding="utf-8"))
    return d if surfaces else {k: x for k, x in d.items() if k not in ("surfaces", "vtol")}


def test_elevons_in_the_propeller_wash_add_hover_yaw_and_the_plant_agrees():
    """The firmware moves the elevons with the hover yaw output. Behind the propellers they give more yaw than the motor torque: a tune
    without them had 2.7 times the loop gain."""
    from ardumorph import fixedwing, physics
    from ardumorph.spec import parse_spec

    v, motors = physics.analyze(parse_spec(_biplane())), physics.analyze(parse_spec(_biplane(False)))
    assert v.min.ka[2] > 2.0 * motors.min.ka[2] and v.min.ka[0] == pytest.approx(motors.min.ka[0])
    add = v.min.ka - motors.min.ka
    af = sitl.Airframe(v, 0.0, view_pitch=math.radians(90))
    hover = [float(v.prop.omega(v.prop.duty(v.min.hover)))] * 4
    for axis, right in ((1, 1.0), (2, -1.0)):
        for item in af._surface_items:
            item["act_l"].angle = fixedwing.MIXING_GAIN * math.radians(25)
            item["act_r"].angle = right * item["act_l"].angle
        acc = np.array(af._wash_loads(hover, af.cg.tolist(), (0.0, 0.0, 0.0))[3:]) / v.min.inertia
        assert acc[axis] == pytest.approx(add[axis], rel=0.02) and abs(np.delete(acc, axis)).max() < 1e-6
    # yaw: the lumped lag and lead against the motors and the elevons in parallel
    s, a, c, m = 2j * np.pi * np.linspace(0.5, 15.0, 30), add[2], v.min, motors.min
    exact = (m.ka[2] * (1 + m.tau_z * s) / (1 + m.tau_m * s) + a / (1 + v.spec.surfaces[0].tau_servo * s)) / c.ka[2]
    ratio = (1 + c.tau_z * s) / (1 + c.tau_axes[2] * s) / exact
    assert np.abs(20 * np.log10(np.abs(ratio))).max() < 1.6 and np.degrees(np.abs(np.angle(ratio))).max() < 6.0
    # a wing at 45 deg to the propellers is stalled in the wash, and a wing beside the propellers gets none
    from ardumorph import aero

    s = v.spec
    assert all(aero.wash_strips(s, x) for x in s.surfaces)
    for change in (lambda w: {"incidence": math.radians(45)}, lambda w: {"position": (2 * w.position[0], 0.0, w.position[2])}):
        moved = replace(s, wings=[replace(w, **change(w)) for w in s.wings])
        assert not any(aero.wash_strips(moved, x) for x in moved.surfaces)
    # both rotors of a coaxial pair blow on the strip
    pair = replace(s, rotors=[*s.rotors, *s.rotors])
    assert all(len(aero.wash_strips(pair, x)) == 2 * len(aero.wash_strips(s, x)) for x in s.surfaces)


def test_a_v_tail_in_the_propeller_wash_gives_hover_pitch_and_roll():
    """The firmware sends the hover pitch output to the elevator part and the hover roll output to the rudder part of a V-tail."""
    from ardumorph import fixedwing, physics
    from ardumorph.spec import parse_spec

    s = parse_spec(_biplane())
    vee = replace(s.wings[0], dihedral=math.radians(10))  # a small angle: the panels stay in the wash
    s = replace(s, wings=[vee if i == 0 else w for i, w in enumerate(s.wings)], surfaces=[replace(s.surfaces[0], kind="ruddervator", wing=0)])
    v = physics.analyze(s)
    t = physics._thrust_vec(v.prop, v.props, v.min.hover * v.factors[:, 3]) * v.derate
    ka, _ = fixedwing.hover_wash(s, t, v.min.cg, v.min.inertia)
    assert ka[0] > 0 and ka[1] > 0 and ka[2] == 0
    af = sitl.Airframe(v, 0.0, view_pitch=math.radians(90))
    hover = [float(v.prop.omega(v.prop.duty(v.min.hover)))] * 4
    item, angle = af._surface_items[0], fixedwing.MIXING_GAIN * s.surfaces[0].max_deflection
    for axis, right in ((1, 1.0), (0, -1.0)):
        item["act_l"].angle, item["act_r"].angle = angle, right * angle
        acc = np.array(af._wash_loads(hover, af.cg.tolist(), (0.0, 0.0, 0.0))[3:]) / v.min.inertia
        assert abs(acc[axis]) == pytest.approx(ka[axis], rel=0.02)


def test_pitch_trim_counts_the_lift_of_the_elevons():
    """In SITL this nose-heavy flying wing held its elevons at the stop at 18 m/s. Without the lift that raised elevons take away, the trim read 62 %."""
    from ardumorph import fixedwing, physics
    from ardumorph.spec import parse_spec

    d = tomllib.loads((ROOT / "examples/wing45.toml").read_text(encoding="utf-8"))
    d["vtol"] = {"type": "tailsitter"}
    d["wing"] |= {"incidence_deg": 90.0, "position_m": [0.0, 0.0, 0.04]}
    d["surfaces"] = [{"type": "elevon", "wing": 0, "span_fraction": [0.25, 0.9], "chord_fraction": 0.25, "max_deg": 20.0, "tau_s": 0.04}]
    v = physics.analyze(parse_spec(d))
    assert fixedwing.pitch_trim(v, 0.5, 18.0) > 1.0
    light, heavy = fixedwing.turn_trim(v, 16.0)
    assert light == heavy == math.inf and any("take so much lift away that the wing stalls" in w for w in physics.warnings(v))
