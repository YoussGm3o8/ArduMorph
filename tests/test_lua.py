"""Headless Lua 5.3 runtime tests for ardumorph.lua (B1, B2, B3, H3, H4, H6.5, H7, M4, M5, L1)."""

import json
from pathlib import Path

import lupa.lua53
import numpy as np
import pytest
from conftest import example

from ardumorph import export, lua, params, physics, predict, spec

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"

HARNESS = r"""
local state = {
    params = {RCMAP_ROLL = 1, RCMAP_PITCH = 2, RCMAP_YAW = 4},
    texts = {},
    logs = {},
    amrg = {},
    loaded_factors = {},
    mixer_ops = {},
    mixer_motors = 0,
    armed = false,
    flying = false,
    rel_d = 0,
    throttle = 0.4,
    roll_cmd = 0,
    pitch_cmd = 0,
    airspeed = 0,
    accel_z = -9.80665,
    up_z = -1,
    gyro_len = 0.02,  -- rad/s, amplitude of a gyro that changes sign on every update: an oscillation of the body rate
    gyro_dc = 0,      -- rad/s, steady body rate (a flip, a turn)
    gyro_pitch = 0,   -- rad/s, as gyro_len, on the pitch axis
    stick = 0,        -- pilot roll, pitch and yaw input outside the dead zone (state.rc_valid = false: no receiver, the firmware reports -1)
    srate = {0.5, 0.5, 0.5},
    fw_type = 2,
    in_vtol = true,
    in_assist = false,
    dial_norm = nil,
    add_table_ok = true,
}

function Vector3f()
    local v = {_x = 0, _y = 0, _z = 0}
    function v:x(val) if val ~= nil then self._x = val end return self._x end
    function v:y(val) if val ~= nil then self._y = val end return self._y end
    function v:z(val) if val ~= nil then self._z = val end return self._z end
    function v:length() return math.sqrt(self._x^2 + self._y^2 + self._z^2) end
    return v
end

param = {
    add_table = function(_, _, _, _) return state.add_table_ok end,
    add_param = function(_, _, _, name, default)
        state.params["AMRF_" .. name] = default
        return true
    end,
    get = function(_, name) return state.params[name] end,
}

-- Matches ArduPilot AP_Scripting: zero-arg Parameter() + p:init(name) is safe for missing params;
-- 1-arg Parameter(name) raises an error when the parameter does not exist.
function Parameter(name)
    local bound = nil
    if name ~= nil then
        if state.params[name] == nil then
            error("Parameter(" .. tostring(name) .. ") not found in parameter tree")
        end
        bound = name
    end
    local obj = {}
    function obj:init(n)
        if state.params[n] ~= nil then
            bound = n
            return true
        end
        return false
    end
    function obj:get()
        if bound == nil then return nil end
        return state.params[bound]
    end
    function obj:set(val)
        assert(bound ~= nil and state.params[bound] ~= nil, "set on unbound Parameter")
        state.params[bound] = val
    end
    function obj:set_and_save(val)
        obj:set(val)
        state.saved = state.saved or {}
        state.saved[bound] = val
    end
    return obj
end

function motor_factor_table()
    local t = {r = {}, p = {}, y = {}, th = {}}
    function t:roll(i, v) assert(i >= 0, "negative motor index"); self.r[i + 1] = v end
    function t:pitch(i, v) assert(i >= 0, "negative motor index"); self.p[i + 1] = v end
    function t:yaw(i, v) assert(i >= 0, "negative motor index"); self.y[i + 1] = v end
    function t:throttle(i, v) assert(i >= 0, "negative motor index"); self.th[i + 1] = v end
    return t
end

Motors_dynamic = {
    add_motor = function(_, idx, num)
        assert(idx >= 0 and num >= 1, "invalid motor index/num")
        state.mixer_motors = state.mixer_motors + 1
        state.mixer_ops[#state.mixer_ops + 1] = "add"
    end,
    load_factors = function(_, t)
        assert(state.mixer_motors > 0, "load_factors called before add_motor")
        state.loaded_factors = t
        state.mixer_ops[#state.mixer_ops + 1] = "load"
    end,
    init = function(_, n)
        assert(n == state.mixer_motors, "init motor count mismatch")
        state.mixer_ops[#state.mixer_ops + 1] = "init"
        return true
    end,
}

motors = {
    set_frame_string = function() end,
    get_throttle = function() return state.throttle end,
    get_roll = function() return state.roll_cmd end,
    get_pitch = function() return state.pitch_cmd end,
}

arming = {is_armed = function() return state.armed end}
vehicle = {get_likely_flying = function() return state.flying end, get_mode = function() return state.mode or 0 end}
FWVersion = {type = function() return state.fw_type end}
rc = {
    get_channel = function() return {norm_input_dz = function() return state.stick end} end,
    has_valid_input = function() return state.rc_valid ~= false end,
    find_channel_for_option = function(_, opt)
        if opt == 300 and state.dial_norm ~= nil then
            return {norm_input_ignore_trim = function() return state.dial_norm end}
        end
        return nil
    end,
    get_aux_cached = function(_, func) return state.aux and state.aux[func] end,
}
gcs = {send_text = function(_, sev, text) state.texts[#state.texts + 1] = text end}
logger = {
    write = function(_, name, cols, fmt, ...)
        local into = name == "AMRG" and state.amrg or state.logs  -- the guard events: apart, so that the last AMRF row is state.logs[#state.logs]
        into[#into + 1] = {name = name, cols = cols, vals = {...}}
    end
}
ahrs = {
    get_accel = function() local v = Vector3f(); v:z(state.accel_z); return v end,
    body_to_earth = function(_, v)
        local out = Vector3f()
        if v:z() == state.accel_z then out:z(state.accel_z) else out:z(state.up_z) end
        return out
    end,
    airspeed_estimate = function() return state.airspeed end,
    get_gyro = function()
        state.gyro_calls = (state.gyro_calls or 0) + 1
        local v = Vector3f()
        v:x(state.gyro_dc + (state.gyro_calls % 2 == 0 and 1 or -1) * state.gyro_len)
        v:y((state.gyro_calls % 2 == 0 and 1 or -1) * state.gyro_pitch)
        return v
    end,
    get_relative_position_D_home = function() return state.rel_d end,
}
AC_AttitudeControl = {
    get_rpy_srate = function() return state.srate[1], state.srate[2], state.srate[3] end
}
"""

QUADPLANE_GLOBAL = r"""
if state.fw_type == 3 then
    quadplane = {
        in_vtol_mode = function() return state.in_vtol end,
        in_assisted_flight = function() return state.in_assist end,
    }
end
"""


def _seed_params(prediction, plane: bool = False) -> str:
    merged = {**prediction.low, **prediction.values}
    fw = params.plane(merged) if plane else merged
    lines = []
    for k, v in fw.items():
        if isinstance(v, (int, float)):
            lines.append(f'state.params["{k}"] = {v}')
    tc = "Q_A_INPUT_TC" if plane else "ATC_INPUT_TC"
    lines.append(f'state.params["{tc}"] = 0.15')
    return "\n".join(lines)


def _lua(code: str) -> dict:
    """Run the code in a new Lua 5.3 state, the version of the ArduPilot scripting. The last line that it prints is JSON."""
    runtime = lupa.lua53.LuaRuntime(unpack_returned_tuples=True)
    lines = []
    runtime.globals().print = lambda *a: lines.append("\t".join(map(str, a)))
    runtime.execute(code)
    return json.loads(lines[-1])


def _run_lua(script: str, scenario: str, init: str = "") -> dict:
    driver = (
        HARNESS
        + "\n"
        + init
        + "\n"
        + QUADPLANE_GLOBAL
        + "\nlocal update = (function()\n"
        + script
        + "\nend)()\n"
        + scenario
        + "\n"
    )
    return _lua(driver)


def test_lua_handles_nil_params_before_q_enable_reboot():
    v = physics.analyze(spec.load_spec(EXAMPLES / "quadplane.toml"))
    p = predict.predict(v.spec, iters=60)
    script = lua.render(v, p.low, p.high, predict.GENTLE, plane=True)
    # Q_* parameters are completely absent (nil) before Q_ENABLE=1 reboot.
    scenario = """
    for _ = 1, 5 do update() end
    print(string.format('{"texts": %d, "warn": %q}', #state.texts, state.texts[#state.texts] or ""))
    """
    out = _run_lua(script, scenario, init="state.fw_type = 3")
    assert "reboot required" in out["warn"]


def test_lua_freezes_hover_and_lambda_in_quadplane_fw_cruise_and_resets_guard_blanking():
    p = predict.predict(spec.load_spec(EXAMPLES / "quadplane.toml"), iters=60)
    init = "state.fw_type = 3\n" + _seed_params(p, plane=True)
    scenario = """
    state.armed = true
    state.flying = true
    state.rel_d = -15.0
    -- Calm hover (< 3 m/s airspeed) at low mass adapts lambda downward
    state.in_vtol = true
    state.throttle = 0.28
    state.airspeed = 1.5
    for _ = 1, 100 do update() end
    local lam_hover = state.logs[#state.logs].vals[1]
    local hov_hover = state.logs[#state.logs].vals[2]
    -- Moderate headwind (5 m/s >= 3 m/s) with low throttle must NOT drag hover/lambda further
    state.throttle = 0.16
    state.airspeed = 5.0
    for _ = 1, 100 do update() end
    local lam_wind = state.logs[#state.logs].vals[1]
    -- Q-assist mode with nil airspeed must NOT corrupt hover/lambda
    state.in_vtol = false
    state.in_assist = true
    state.airspeed = nil
    state.throttle = 0.15
    for _ = 1, 100 do update() end
    local lam_assist = state.logs[#state.logs].vals[1]
    -- Transition to fixed-wing cruise: VTOL motors off, airspeed 22 m/s
    state.in_assist = false
    state.throttle = 0.0
    state.airspeed = 22.0
    for _ = 1, 120 do update() end
    local lam_cruise = state.logs[#state.logs].vals[1]
    local hov_cruise = state.logs[#state.logs].vals[2]
    local spd_cruise = state.logs[#state.logs].vals[9]
    -- Return to VTOL back-transition with transient high slew for 2.0 s (< OSC_DELAY = 3.0 s): guard must NOT trip
    state.in_vtol = true
    state.throttle = 0.45
    state.srate = {25.0, 0.2, 0.2}
    state.gyro_len = 0.2
    for _ = 1, 50 do update() end
    local gr_back = state.logs[#state.logs].vals[3]
    print(string.format('{"lam_h":%.4f,"hov_h":%.4f,"lam_w":%.4f,"lam_a":%.4f,"lam_c":%.4f,"hov_c":%.4f,"spd_c":%.2f,"gr_b":%.3f}',
        lam_hover, hov_hover, lam_wind, lam_assist, lam_cruise, hov_cruise, spd_cruise, gr_back))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["lam_h"] < 0.85
    assert out["lam_w"] == pytest.approx(out["lam_h"], abs=1e-2)
    assert out["lam_a"] == pytest.approx(out["lam_w"], abs=1e-3)
    assert out["spd_c"] > 15.0
    assert out["lam_c"] == pytest.approx(out["lam_a"], abs=1e-3)
    assert out["hov_c"] == pytest.approx(out["hov_h"], abs=1e-2)
    assert out["gr_b"] == pytest.approx(1.0)  # fresh post-cruise OSC_DELAY blanking prevented false trip


ABORTED_TRANSITION = """
    state.armed = true
    state.flying = true
    state.rel_d = -30
    state.throttle = 0.4
    for _ = 1, 25 * 10 do update() end  -- hover: the levels are learned and the blanking of the lift-off is over
    state.in_vtol, state.in_assist = false, true  -- FBWB: Q assist runs in all of the aborted transition
    for _ = 1, 25 * 4 do update() end
    local function pitch() return state.logs[#state.logs].vals[4] end
    local function slew_tail(seconds)  -- the target attitude jumps: the slew rate goes to 20 and decays with 1 s while the vehicle turns
        for i = 1, 25 * seconds do
            state.srate = {0.2, math.max(0.2, 20 * math.exp(-i / 25)), 0.2}
            state.gyro_pitch = 0.5 * math.exp(-i / 50)
            update()
        end
    end
"""


def test_lua_guard_ignores_the_attitude_step_of_an_aborted_transition():
    """SITL, examples/tailsitter.toml: FBWB for 4 s, then QHOVER. Q assist ran all the time, so the guard had no new blanking, and it cut the
    pitch gains two times with no oscillation."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quadplane.toml"), iters=60)
    init = "state.fw_type = 3\n" + _seed_params(p, plane=True)
    scenario = ABORTED_TRANSITION + """
    for _ = 1, 2 do
        state.in_vtol, state.in_assist = true, false
        slew_tail(5)
        state.in_vtol, state.in_assist = false, true
        for _ = 1, 25 * 4 do update() end
    end
    print(string.format('{"pitch":%.3f,"n":%d}', pitch(), #state.amrg))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["pitch"] == pytest.approx(1.0) and out["n"] == 0


@pytest.mark.parametrize("change, longest", [
    ("", 1.9),  # no change of mode
    ("state.in_assist = i % 10 < 5", 1.9),  # Q assist that comes and goes gives no new blanking
    ("if i == 1 then state.in_vtol = false end", 4.9)])  # one blanking of 3 s, then 1.5 s of count
def test_lua_guard_still_cuts_an_oscillation_near_a_mode_change(change, longest):
    p = predict.predict(spec.load_spec(EXAMPLES / "quadplane.toml"), iters=60)
    init = "state.fw_type = 3\n" + _seed_params(p, plane=True)
    scenario = ABORTED_TRANSITION + """
    state.in_vtol = true
    for _ = 1, 25 * 10 do update() end
    state.srate, state.gyro_pitch = {0.2, 12, 0.2}, 0.4
    local cut = 99
    for i = 1, 25 * 10 do
        CHANGE
        update()
        if #state.amrg > 0 then cut = i / 25 break end
    end
    print(string.format('{"cut":%.2f}', cut))
    """.replace("CHANGE", change)
    assert 1.0 < _run_lua(p.script, scenario, init=init)["cut"] < longest


def test_lua_guard_fast_trips_a_severe_oscillation_just_after_a_mode_change():
    p = predict.predict(spec.load_spec(EXAMPLES / "quadplane.toml"), iters=60)
    init = "state.fw_type = 3\n" + _seed_params(p, plane=True)
    scenario = ABORTED_TRANSITION + """
    state.in_vtol, state.in_assist = true, false
    state.srate, state.gyro_pitch = {0.2, 60, 0.2}, 2.0
    for _ = 1, 25 * 1 do update() end
    print(string.format('{"pitch":%.3f}', pitch()))
    """
    assert _run_lua(p.script, scenario, init=init)["pitch"] <= 0.65


def test_lua_plane_no_gps_liftoff_fallback():
    p = predict.predict(spec.load_spec(EXAMPLES / "quadplane.toml"), iters=60)
    # High-TWR VTOL with u_min = 0.22 must detect liftoff below 0.25 throttle when GPS rel_d is nil
    script = p.script.replace(f"u_min = {p.vehicle.min.hover:.6g}", "u_min = 0.22")
    init = "state.fw_type = 3\nstate.rel_d = nil\n" + _seed_params(p, plane=True)
    scenario = """
    state.armed = true
    state.flying = true
    state.in_vtol = true
    state.throttle = 0.20
    state.airspeed = 0.0
    for _ = 1, 100 do update() end
    local lam = state.logs[#state.logs].vals[1]
    print(string.format('{"lam":%.4f}', lam))
    """
    out = _run_lua(script, scenario, init=init)
    assert out["lam"] < 0.85


def test_lua_heli_keeps_lambda_zero_and_guard_scales_ff():
    v = physics.analyze(spec.load_spec(EXAMPLES / "heli500.toml"))
    p = predict.predict(v.spec, iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = """
    state.armed = true
    state.flying = true
    state.throttle = 0.40
    state.srate = {0.2, 0.2, 0.2}
    for _ = 1, 90 do update() end
    local lam_fly = state.logs[#state.logs].vals[1]
    local ff_before = state.params["ATC_RAT_RLL_FF"]
    local p_before = state.params["ATC_RAT_RLL_P"]
    -- Inject beating oscillation (3 ticks high, 1 tick low) for 3.5 s: leaky decay must still trip guard
    state.gyro_len = 0.3
    for i = 1, 90 do
        state.srate = {(i % 4 == 0) and 1.0 or 25.0, 0.2, 0.2}
        update()
    end
    local ff_after = state.params["ATC_RAT_RLL_FF"]
    local p_after = state.params["ATC_RAT_RLL_P"]
    -- Disarm and verify reset back to lambda = 0 and nominal FF
    state.armed = false
    state.flying = false
    update()
    local ff_reset = state.params["ATC_RAT_RLL_FF"]
    local lam_disarm = state.logs[#state.logs].vals[1]
    print(string.format('{"lam":%.3f,"lam_d":%.3f,"ff0":%.5f,"ff1":%.5f,"p0":%.5f,"p1":%.5f,"ffr":%.5f}',
        lam_fly, lam_disarm, ff_before, ff_after, p_before, p_after, ff_reset))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["lam"] == 0.0 and out["lam_d"] == 0.0
    assert out["ff1"] < out["ff0"] * 0.75
    assert out["p1"] < out["p0"] * 0.75
    assert out["ffr"] == pytest.approx(out["ff0"], rel=1e-2)


def test_lua_guard_fast_trips_on_severe_oscillation():
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = """
    state.armed = true
    state.flying = true
    state.throttle = 0.35
    -- 1.2 s airborne (> OSC_WARMUP = 1.0 s, < OSC_DELAY = 3.0 s)
    state.srate = {0.2, 0.2, 0.2}
    state.gyro_len = 0.02
    for _ = 1, 30 do update() end
    -- Moderate calibration doublet (srate 18 < 5*5=25, gyro 34 deg/s < 45 deg/s) must NOT fast-trip
    state.srate = {18.0, 0.2, 0.2}
    state.gyro_len = 0.60
    for _ = 1, 15 do update() end
    local gr_doublet = state.logs[#state.logs].vals[3]
    -- Severe oscillation (> 5x limit and > 45 deg/s RMS) for 0.6 s must fast-trip before OSC_DELAY
    state.srate = {40.0, 0.2, 0.2}
    state.gyro_len = 1.2  -- the 1 Hz high-pass keeps 86% of a change of sign on every update: 1.0 rad/s AC, 57 deg/s
    for _ = 1, 15 do update() end
    local gr_severe = state.logs[#state.logs].vals[3]
    print(string.format('{"gr_d":%.3f,"gr_s":%.3f}', gr_doublet, gr_severe))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["gr_d"] == pytest.approx(1.0)
    assert out["gr_s"] <= 0.81


def test_lua_guard_ignores_the_slew_rate_tail_of_one_sharp_gust():
    """One sharp gust: the firmware slew-rate estimate stays above the limit for about 1.5 s after the vehicle is calm again
    (SITL tandem, 4 m/s updraft that stops in one step). The calm vehicle must not trip the guard; a moving one still does."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = """
    state.armed = true
    state.flying = true
    state.throttle = 0.35
    state.srate = {0.2, 0.2, 0.2}
    state.gyro_len = 0.02
    for _ = 1, 25 * 5 do update() end
    state.srate = {0.2, 8.0, 0.2}  -- above AMRF_OSC = 5 for 2 s, body rate 2 deg/s
    state.gyro_len = 0.035
    for _ = 1, 50 do update() end
    local gp_calm = state.logs[#state.logs].vals[4]
    state.srate = {0.2, 12.0, 0.2}  -- the calm tail raised the learned level a little: a clear oscillation with the vehicle moving (29 deg/s)
    state.gyro_len = 0.5
    for _ = 1, 50 do update() end
    local gp_moving = state.logs[#state.logs].vals[4]
    print(string.format('{"calm":%.3f,"moving":%.3f}', gp_calm, gp_moving))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["calm"] == pytest.approx(1.0)
    assert out["moving"] <= 0.81


GUARD_PREFIX = """
    state.armed = true
    state.flying = true
    state.throttle = 0.35
    state.srate = {0.2, 0.2, 0.2}
    state.gyro_len = 0.02
    for _ = 1, 25 * 5 do update() end  -- 5 s of calm flight: the level of normal flight is learned
    local function gains() return state.logs[#state.logs].vals[3] + state.logs[#state.logs].vals[4] + state.logs[#state.logs].vals[5] end
"""


def test_lua_guard_ignores_a_flip_and_a_sustained_turn():
    """A flip and a long turn have a high steady body rate and a high slew rate, and no oscillation: the guard looks at the AC part."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + """
    local before = gains()
    -- flip: 0.2 s ramp to 6.3 rad/s (360 deg/s), 0.6 s of steady spin, 0.2 s ramp back; the slew rate is high all the time
    state.srate = {25.0, 0.2, 0.2}
    for i = 1, 5 do state.gyro_dc = 6.3 * i / 5; update() end
    for _ = 1, 15 do update() end
    for i = 4, 0, -1 do state.gyro_dc = 6.3 * i / 5; update() end
    state.srate = {0.2, 0.2, 0.2}
    state.gyro_dc = 0
    for _ = 1, 25 * 4 do update() end
    local flip = gains()
    -- sustained turn: 57 deg/s for 6 s (1 s ramp) with a slew rate above AMRF_OSC
    state.srate = {0.2, 0.2, 8.0}
    for i = 1, 25 do state.gyro_dc = 1.0 * i / 25; update() end
    for _ = 1, 25 * 6 do update() end
    local turn = gains()
    print(string.format('{"before":%.3f,"flip":%.3f,"turn":%.3f}', before, flip, turn))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["before"] == pytest.approx(3.0)
    assert out["flip"] == pytest.approx(3.0)
    assert out["turn"] == pytest.approx(3.0)


def test_lua_guard_trips_on_a_gyro_oscillation_with_a_low_slew_rate():
    """A loop gain error of 12 dB can oscillate above the 12.5 Hz that the script samples, with a slew rate under the limit: the gyro shows it."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + """
    local before = gains()
    state.gyro_len = 0.15  -- 8.6 deg/s on one axis, the slew rate stays 0.2
    for _ = 1, 25 * 5 do update() end
    print(string.format('{"before":%.3f,"after":%.3f,"gr":%.3f}', before, gains(), state.logs[#state.logs].vals[3]))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["before"] == pytest.approx(3.0)
    assert out["gr"] <= 0.81


def test_lua_guard_does_not_cut_when_a_gust_moves_the_vehicle():
    """The first-flight tune in the gusts of bench/flights.py: 12 deg/s RMS at 1 to 3 Hz with a slew rate of 0.5 to 2. The gyro count once
    took this for an oscillation: it cut the gains to 0.25, and 38 of 96 random vehicles fell or lost control."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + """
    state.gyro_len = 0
    state.srate = {2.0, 1.0, 0.5}
    for i = 1, 25 * 20 do
        local t = i / 25
        state.gyro_dc = 0.2 * math.sin(2 * math.pi * 2.0 * t) + 0.2 * math.sin(2 * math.pi * 1.3 * t + 1) + 0.1 * math.sin(2 * math.pi * 3.1 * t)
        update()
    end
    print(string.format('{"gains":%.3f,"n":%d}', gains(), #state.amrg))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["gains"] == pytest.approx(3.0) and out["n"] == 0


@pytest.mark.parametrize("slew, cut", [(5.5, False), (25.0, True)])
def test_lua_guard_learns_the_slew_level_after_a_takeoff_into_wind(slew, cut):
    """No calm moment after the takeoff: the level of the slew rate stayed 0, and controller noise just above AMRF_OSC cut the gains
    (6 of 100 first flights in SITL). The level learns AMRF_OSC at most in such air: a real oscillation still trips."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = """
    state.armed = true
    state.flying = true
    state.throttle = 0.35
    state.gyro_len = 0
    state.srate = {5.5, 0.2, 0.2}
    for i = 1, 25 * 20 do
        if i == 250 then state.srate = {%.1f, 0.2, 0.2} end
        state.gyro_dc = 0.3 * math.sin(2 * math.pi * 2.0 * i / 25)
        update()
    end
    print(string.format('{"gr":%%.3f}', state.logs[#state.logs].vals[3]))
    """ % slew
    out = _run_lua(p.script, scenario, init=init)
    assert (out["gr"] < 1.0) == cut


def test_lua_guard_has_a_lower_limit_for_a_helicopter():
    """At its critical gain, the yaw of heli500 oscillates at 4 Hz: a slew rate of 5 needs 62 to 86 deg/s RMS."""
    osc = lambda name: predict.predict(spec.load_spec(EXAMPLES / f"{name}.toml"), iters=60).script.split("osc = ")[1].split(",")[0]
    assert osc("heli500") == "2" and osc("quad10") == "5"


@pytest.mark.parametrize("wind_first, slew", [(False, 7.0), (True, 14.0)])
def test_lua_guard_does_not_learn_a_slow_oscillation(wind_first, slew):
    """A real oscillation of 3 Hz at 40 deg/s RMS once became the level of normal flight: no cut. After quiet flight, motion teaches
    nothing. Without quiet flight, the level follows the noise in both directions and stays low."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = """
    state.armed = true
    state.flying = true
    state.throttle = 0.35
    state.gyro_len = 0
    local function fly(seconds, slew, hz, size)
        state.srate = {slew, 0.2, 0.2}
        for i = 1, 25 * seconds do
            state.gyro_dc = size * math.sin(2 * math.pi * hz * i / 25)
            update()
        end
    end
    if %s then fly(3, 6, 2, 0.3); fly(20, 0.8, 2, 0.3) else fly(10, 1.5, 2, 0) end
    local before = state.logs[#state.logs].vals[3]
    fly(20, %.1f, 3, 1.0)
    print(string.format('{"before":%%.3f,"gr":%%.3f}', before, state.logs[#state.logs].vals[3]))
    """ % (str(wind_first).lower(), slew)
    out = _run_lua(p.script, scenario, init=init)
    assert out["before"] == pytest.approx(1.0) and out["gr"] <= 0.65


def test_lua_guard_gyro_count_ignores_vibration_in_wind():
    """No quiet flight, so no level of the vibration: 5 deg/s RMS of propeller vibration in a gust cut the yaw gains of a correct 200 g quad."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = """
    state.armed = true
    state.flying = true
    state.throttle = 0.35
    state.srate = {0.4, 0.4, 0.4}
    state.gyro_len = 0.075  -- 4.3 deg/s RMS with a change of sign on every update
    for i = 1, 25 * 30 do
        state.gyro_dc = 0.25 * math.sin(2 * math.pi * 0.3 * i / 25)
        update()
    end
    print(string.format('{"n":%d}', #state.amrg))
    """
    assert _run_lua(p.script, scenario, init=init)["n"] == 0


def test_lua_guard_does_not_take_a_large_slow_oscillation_for_a_turn():
    """A yaw limit cycle of 1.2 Hz and +-170 deg/s has a 1 Hz low-pass of 110 deg/s: it is no turn, and the guard must cut."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + """
    state.srate = {25.0, 0.2, 0.2}
    state.gyro_len = 0
    for i = 1, 25 * 4 do
        state.gyro_dc = 3.0 * math.sin(2 * math.pi * 1.2 * i / 25)
        update()
    end
    print(string.format('{"gr":%.3f}', state.logs[#state.logs].vals[3]))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["gr"] <= 0.81


STICKS_MOVE = """
    local function moving_sticks(ticks)  -- the pilot moves the stick back and forth: 0.5 of the travel every 6 updates
        for i = 1, ticks do
            state.stick = ((i // 6) % 2 == 0) and 0.5 or -0.5
            update()
        end
        state.stick = 0
    end
"""


def test_lua_guard_gyro_count_waits_for_the_pilot_sticks():
    """The vehicle follows a pilot who moves the sticks: a high AC body rate is no oscillation until half a second after the last input."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + STICKS_MOVE + """
    state.gyro_len = 0.15
    moving_sticks(37)  -- 1.5 s of input
    local sticks = gains()
    for _ = 1, 12 do update() end  -- the hold after the input (0.5 s)
    local hold = gains()
    for _ = 1, 25 * 5 do update() end
    print(string.format('{"sticks":%.3f,"hold":%.3f,"after":%.3f}', sticks, hold, gains()))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["sticks"] == pytest.approx(3.0)
    assert out["hold"] == pytest.approx(3.0)
    assert out["after"] < 3.0


def test_lua_guard_counts_without_rc_input_and_with_a_held_stick():
    """No receiver (a GCS-only flight, RC failsafe): norm_input_dz() returns -1, and there is no pilot. A held stick (forward flight) is no input."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + """
    local before = gains()
    state.rc_valid = false
    state.stick = -1
    state.gyro_len = 0.15
    for _ = 1, 25 * 5 do update() end
    local no_rc = gains()
    state.rc_valid = true
    state.stick = 0.5  -- held
    for _ = 1, 25 * 5 do update() end
    print(string.format('{"before":%.3f,"no_rc":%.3f,"held":%.3f}', before, no_rc, gains()))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["no_rc"] < out["before"] - 0.2
    assert out["held"] < out["no_rc"]


def test_lua_guard_pilot_who_fights_an_oscillation_does_not_hold_off_the_guard():
    """A pilot who moves the stick back and forth for 5 s while the vehicle oscillates: the count goes on after STICK_CAP."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + STICKS_MOVE + """
    local before = gains()
    state.gyro_len = 0.15
    moving_sticks(25 * 5)
    print(string.format('{"before":%.3f,"after":%.3f}', before, gains()))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["after"] < out["before"] - 0.15


def test_lua_guard_fast_trips_a_severe_oscillation_in_a_spin():
    """A spin of 170 deg/s with a divergent oscillation on top (about 100 deg/s AC): the steady part does not dominate, the fast trip stays on."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + """
    state.srate = {40.0, 0.2, 0.2}
    state.gyro_dc = 3.0
    state.gyro_len = 2.0
    for _ = 1, 25 do update() end  -- 1 s
    print(string.format('{"gr":%.3f}', state.logs[#state.logs].vals[3]))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["gr"] <= 0.81


def test_lua_cg_trim_bounds_throttle_factors_below_one_and_keeps_mass_unbiased():
    """H-1: CG trim throttle saturation must not bias hover throttle or lambda upward."""
    p = predict.predict(spec.load_spec(EXAMPLES / "tquad.toml"), iters=60)
    u_min = p.vehicle.min.hover
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = f"""
    local orig_sum = 0
    for _, v in ipairs(state.loaded_factors.th) do orig_sum = orig_sum + v end
    state.armed = true
    state.flying = true
    state.pitch_cmd = 0.35
    for _ = 1, 200 do
        local cur_sum = 0
        for _, v in ipairs(state.loaded_factors.th) do cur_sum = cur_sum + v end
        -- ArduPilot raises collective throttle inversely when mixer throttle factors shrink
        state.throttle = {u_min:.6f} * (orig_sum / cur_sum)
        update()
    end
    local max_th, cur_sum = 0, 0
    for _, v in ipairs(state.loaded_factors.th) do
        if v > max_th then max_th = v end
        cur_sum = cur_sum + v
    end
    local lam = state.logs[#state.logs].vals[1]
    local hov = state.logs[#state.logs].vals[2]
    local cgp = state.logs[#state.logs].vals[7]
    local mot_hov = state.params["MOT_THST_HOVER"]
    print(string.format('{{"max_th":%.6f,"scale":%.4f,"lam":%.4f,"hov":%.4f,"mot_hov":%.4f,"cgp":%.5f,"ops":%d}}',
        max_th, cur_sum / orig_sum, lam, hov, mot_hov, cgp, #state.mixer_ops))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert abs(out["cgp"]) > 0.01
    assert out["max_th"] <= 1.0 + 1e-6
    assert out["scale"] < 0.99  # saturation occurred
    assert out["hov"] == pytest.approx(u_min, abs=0.01)
    assert out["mot_hov"] == pytest.approx(min(max(u_min / max(out["scale"], 0.5), 0.125), 0.6875), abs=0.015)
    assert out["lam"] < 0.05  # unbiased: remains at minimum mass
    assert out["ops"] >= 6


def test_lua_cg_trim_adds_only_roll_and_pitch_to_unequal_throttle_factors():
    """A CG offset is held by a steady pitch command: throttle factor T + c * P, not T * (1 + c * P). With unequal
    throttle factors (tquad: 0.75, 0.75, 1, 0.5) the product adds a yaw torque, and the trim fights the yaw loop."""
    p = predict.predict(spec.load_spec(EXAMPLES / "tquad.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = f"""
    local before = {{}}
    for i, v in ipairs(state.loaded_factors.th) do before[i] = v end
    state.armed, state.flying, state.pitch_cmd, state.throttle = true, true, 0.05, {p.vehicle.min.hover:.6f}
    for _ = 1, 200 do update() end
    print('{{"before":[' .. table.concat(before, ",") .. '],"after":[' .. table.concat(state.loaded_factors.th, ",") .. ']}}')
    """
    out = _run_lua(p.script, scenario, init=init)
    f = p.vehicle.factors
    after, columns = np.array(out["after"]), np.column_stack([out["before"], f[:, 0], f[:, 1]])
    assert np.abs(after - np.array(out["before"])).max() > 0.01  # the trim moved
    fit = np.linalg.lstsq(columns, after, rcond=None)[0]
    assert np.abs(columns @ fit - after).max() < 1e-4  # only throttle, roll and pitch: no yaw


def test_lua_quadplane_nil_airspeed_emits_notice_once_and_resets_on_disarm():
    """N-3.2: Variable-mass QuadPlane notifies pilot once when airspeed is nil and resets notice on disarm."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quadplane.toml"), iters=60)
    init = "state.fw_type = 3\n" + _seed_params(p, plane=True)
    scenario = """
    local n0 = #state.texts
    state.armed = true
    state.flying = true
    state.rel_d = -10.0
    state.in_vtol = true
    state.airspeed = nil
    for _ = 1, 20 do update() end
    local n1 = #state.texts - n0
    local msg1 = state.texts[#state.texts] or ""
    -- Disarm and re-arm: notice must fire once again in the next flight
    state.armed = false
    state.flying = false
    update()
    state.armed = true
    state.flying = true
    for _ = 1, 10 do update() end
    local n2 = #state.texts - n0
    print(string.format('{"n1":%d,"n2":%d,"msg":%q}', n1, n2, msg1))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["n1"] == 1
    assert out["n2"] == 2
    assert "mass adaptation paused" in out["msg"]


def test_lua_mixer_initializes_before_param_table_collision():
    """L-1: A KEY=73 param:add_table conflict must not prevent Motors_dynamic mixer initialization."""
    p = predict.predict(spec.load_spec(EXAMPLES / "tquad.toml"), iters=60)
    init = "state.fw_type = 2\nstate.add_table_ok = false\n" + _seed_params(p, plane=False)
    driver = (
        HARNESS
        + "\n"
        + init
        + "\nlocal ok, err = pcall(function()\n"
        + p.script
        + '\nend)\nprint(string.format(\'{"ok":%s,"ops":%d,"motors":%d}\', tostring(ok), #state.mixer_ops, state.mixer_motors))\n'
    )
    out = _lua(driver)
    assert out["ok"] is False  # param:add_table failed as simulated
    assert out["motors"] == 4 and out["ops"] >= 6  # Motors_dynamic add_motor/load_factors/init already ran


def test_lua_tailsitter_speed_schedule_mass_ratio_and_no_airspeed_warning():
    """L-4: Tailsitter DATA.speed interpolation, mass_ratio sqrt scaling, and no_airspeed warning."""
    p = predict.predict(spec.load_spec(EXAMPLES / "wing45.toml"), iters=120)
    init = "state.fw_type = 3\n" + _seed_params(p, plane=True)
    scenario = f"""
    state.armed = true
    state.flying = true
    state.rel_d = -10.0
    state.in_vtol = true
    -- Hover at min mass
    state.throttle = {p.vehicle.min.hover:.6f}
    state.airspeed = 0.0
    for _ = 1, 80 do update() end
    local rll_hover = state.params["Q_A_RAT_RLL_P"]
    -- Forward flight at 16 m/s (min mass -> high roll P)
    state.airspeed = 16.0
    for _ = 1, 150 do update() end
    local rll_min_fast = state.params["Q_A_RAT_RLL_P"]
    -- Now simulate missing airspeed sensor -> emits warning once and decays to hover gains
    state.airspeed = nil
    for _ = 1, 10 do update() end
    local warn_txt = state.texts[#state.texts] or ""
    -- Re-arm at max mass (lambda = 1) and test same 16 m/s -> sqrt(mass_ratio) shifts lookup to lower effective speed
    state.armed = false
    state.flying = false
    update()
    state.armed = true
    state.flying = true
    state.throttle = {p.vehicle.max.hover:.6f}
    state.airspeed = 16.0
    for _ = 1, 150 do update() end
    local rll_max_fast = state.params["Q_A_RAT_RLL_P"]
    print(string.format('{{"rh":%.5f,"rmin":%.5f,"rmax":%.5f,"warn":%q}}', rll_hover, rll_min_fast, rll_max_fast, warn_txt))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["rmin"] > out["rh"] * 1.15
    assert out["rmin"] != pytest.approx(out["rmax"], rel=1e-2)
    assert "no airspeed estimate" in out["warn"]


def test_lua_tailsitter_cruise_guard_counts_through_throttle_dips():
    """Tailsitter in QHOVER at cruise: an updraft can take the throttle demand to zero while the VTOL rate controller still
    flies. A pitch oscillation there must trip the guard; a Q assist that drops out for less than VTOL_EXIT keeps the count."""
    p = predict.predict(spec.load_spec(EXAMPLES / "wing45.toml"), iters=60)
    init = "state.fw_type = 3\n" + _seed_params(p, plane=True)
    scenario = """
    state.armed = true
    state.flying = true
    state.rel_d = -20.0
    state.in_vtol = true
    state.throttle = 0.5
    state.airspeed = 18.0
    state.srate = {0.03, 0.03, 0.03}
    state.gyro_len, state.gyro_pitch = 0.02, 0
    for _ = 1, 25 * 20 do update() end  -- climb, hover and 15 s of cruise
    local function gust(seconds, dip_every, dip_len)
        local gp = nil
        for i = 1, math.floor(25 * seconds) do
            state.srate = {0.05, (i % 6 < 4) and 7.0 or 3.0, 0.05}  -- above AMRF_OSC = 5 in 2 of 3 samples
            state.gyro_pitch = 1.4
            state.throttle = (i % dip_every < dip_len) and 0.0 or 0.45
            update()
            if gp == nil and state.logs[#state.logs].vals[4] < 1 then gp = i / 25 end
        end
        return gp or -1
    end
    local t_dip = gust(7.0, 40, 5)  -- throttle demand at zero for 0.2 s every 1.6 s
    -- a new flight, then a throttle demand at zero for the whole gust (longer than VTOL_EXIT)
    state.armed = false
    state.flying = false
    update()
    state.armed = true
    state.flying = true
    state.throttle = 0.5
    state.srate = {0.03, 0.03, 0.03}
    state.gyro_len, state.gyro_pitch = 0.02, 0
    for _ = 1, 25 * 20 do update() end
    local t_zero = gust(7.0, 40, 40)
    -- Q assist in FBWA: the VTOL rate controller stops for 0.4 s, under VTOL_EXIT
    state.armed = false
    state.flying = false
    update()
    state.armed = true
    state.flying = true
    state.in_vtol = false
    state.in_assist = true
    state.throttle = 0.5
    state.srate = {0.03, 0.03, 0.03}
    state.gyro_len, state.gyro_pitch = 0.02, 0
    for _ = 1, 25 * 10 do update() end
    local gp_assist = nil
    for i = 1, 25 * 7 do
        state.in_assist = not (i >= 20 and i < 30)
        state.srate = {0.05, 7.0, 0.05}
        state.gyro_pitch = 1.4
        update()
        if gp_assist == nil and state.logs[#state.logs].vals[4] < 1 then gp_assist = i / 25 end
    end
    print(string.format('{"t_dip":%.2f,"t_zero":%.2f,"t_assist":%.2f}', t_dip, t_zero, gp_assist or -1))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert 0 < out["t_dip"] < 5.0  # 2 of 3 samples above the limit: the leaky timer gains dt / 3 a sample, 4.5 s to OSC_HOLD
    assert 0 < out["t_zero"] < 5.0
    assert 0 < out["t_assist"] < 2.5


def test_lua_feel_dial_takeoff_boost_and_amrf_enable_toggle():
    """L-4: Feel dial (RCx_OPTION=300), calibrated takeoff boost, and mid-flight AMRF_ENABLE=0 toggle."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    script = p.script.replace("takeoff = 1,", "takeoff = 1.4,")
    init = "state.fw_type = 2\nstate.dial_norm = 1.0\n" + _seed_params(p, plane=False)
    scenario = f"""
    -- Arm on ground first so the script sees lift-off (airborne: -1 -> 0 -> >0)
    state.armed = true
    state.flying = false
    update()
    state.flying = true
    state.throttle = {p.vehicle.max.hover:.6f}
    -- During first 2.0 s airborne: takeoff boost (1.4x) applies to roll rate P
    for _ = 1, 10 do update() end
    local p_takeoff = state.params["ATC_RAT_RLL_P"]
    -- Past TAKEOFF_TIME (2.0 s): boost turns off
    for _ = 1, 60 do update() end
    local p_nominal = state.params["ATC_RAT_RLL_P"]
    local ang_tuned = state.params["ATC_ANG_RLL_P"]
    local acc_tuned = state.params["ATC_ACC_R_MAX"]
    local tc_tuned = state.params["ATC_INPUT_TC"]
    -- Turn feel dial to gentle (-1.0 -> dial = 0)
    state.dial_norm = -1.0
    update()
    local ang_gentle = state.params["ATC_ANG_RLL_P"]
    local acc_gentle = state.params["ATC_ACC_R_MAX"]
    local tc_gentle = state.params["ATC_INPUT_TC"]
    -- Disable AMRF_ENABLE mid-flight: changing dial back must not update params
    state.params["AMRF_ENABLE"] = 0
    state.dial_norm = 1.0
    update()
    local ang_frozen = state.params["ATC_ANG_RLL_P"]
    print(string.format('{{"pt":%.5f,"pn":%.5f,"at":%.4f,"ag":%.4f,"af":%.4f,"acct":%.2f,"accg":%.2f,"tct":%.4f,"tcg":%.4f}}',
        p_takeoff, p_nominal, ang_tuned, ang_gentle, ang_frozen, acc_tuned, acc_gentle, tc_tuned, tc_gentle))
    """
    out = _run_lua(script, scenario, init=init)
    assert out["pt"] == pytest.approx(out["pn"] * 1.4, rel=1e-2)
    assert out["ag"] == pytest.approx(max(out["at"] * predict.GENTLE["angle_p"], 3.0), rel=1e-2)
    assert out["accg"] == pytest.approx(out["acct"] * predict.GENTLE["accel"], rel=1e-2)
    assert out["tcg"] == pytest.approx(out["tct"] * predict.GENTLE["input_tc"], rel=1e-2)
    assert out["af"] == pytest.approx(out["ag"], rel=1e-4)


@pytest.mark.parametrize("example, fw_type, mode", [("quad10", 2, 15), ("quadplane", 3, 22)])
def test_lua_autotune_turns_the_schedule_off_and_keeps_the_autotune_gains(example, fw_type, mode):
    """AUTOTUNE (QAUTOTUNE) mode: the script saves AMRF_ENABLE = 0 and writes no gain, so the AutoTune gains stay after the flight."""
    plane = fw_type == 3
    p = predict.predict(spec.load_spec(EXAMPLES / f"{example}.toml"), iters=60)
    ang = "Q_A_ANG_RLL_P" if plane else "ATC_ANG_RLL_P"
    init = f"state.fw_type = {fw_type}\nstate.dial_norm = 1.0\n" + _seed_params(p, plane=plane)
    scenario = f"""
    state.mode = {mode}  -- the mode switch on AUTOTUNE on the bench: the schedule stays on
    for _ = 1, 5 do update() end
    assert(state.params["AMRF_ENABLE"] == 1, "AUTOTUNE while disarmed turned the schedule off")
    state.mode = 0
    state.armed = true
    state.flying = false
    update()
    state.flying = true
    for _ = 1, 30 do update() end
    state.mode = {mode}
    update()
    state.params["{ang}"] = 9.9  -- AutoTune writes its own gains
    state.dial_norm = -1.0       -- a schedule change that the script would write
    for _ = 1, 30 do update() end
    local saved = state.saved and state.saved["AMRF_ENABLE"] or -1
    print(string.format('{{"ang":%.4f,"enable":%d,"saved":%d,"text":"%s"}}', state.params["{ang}"], state.params["AMRF_ENABLE"], saved,
        state.texts[#state.texts]))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["ang"] == pytest.approx(9.9)
    assert out["enable"] == 0 and out["saved"] == 0
    assert "AutoTune" in out["text"]


@pytest.mark.parametrize("example, fw_type, table, func_key, func", [("quad10", 2, "QUIK", "QUIK_RC_FUNC", 300), ("quadplane", 3, "QUIK", "QUIK_RC_FUNC", 301),
                                                                    ("quadplane", 3, "QWIK", None, 181)])
def test_lua_quicktune_switch_turns_the_schedule_off(example, fw_type, table, func_key, func):
    """QuickTune (the applet QUIK_ or the built-in QWIK_ of ArduPlane) writes the rate gains while its switch is at tune or save,
    and a save stores them: the script saves AMRF_ENABLE = 0 and writes nothing. A table that another script adds after ours
    loads is found later. Switch low, or QuickTune disabled, leaves the schedule on."""
    plane = fw_type == 3
    p = predict.predict(spec.load_spec(EXAMPLES / f"{example}.toml"), iters=60)
    ang = "Q_A_ANG_RLL_P" if plane else "ATC_ANG_RLL_P"
    init = f"state.fw_type = {fw_type}\nstate.dial_norm = 1.0\n" + _seed_params(p, plane=plane)
    rc_line = f'state.params["{func_key}"] = {func}' if func_key else ""
    scenario = f"""
    state.armed = true
    state.flying = false
    update()
    state.flying = true
    for _ = 1, 30 do update() end
    state.params["{table}_ENABLE"] = 1  -- the table appears after the load
    {rc_line}
    state.aux = {{[{func}] = 0}}
    for _ = 1, 120 do update() end
    assert(state.params["AMRF_ENABLE"] == 1, "switch low turned the schedule off")
    state.params["{table}_ENABLE"] = 0
    state.aux[{func}] = 1
    for _ = 1, 30 do update() end
    assert(state.params["AMRF_ENABLE"] == 1, "QuickTune disabled turned the schedule off")
    state.params["{table}_ENABLE"] = 1
    update()
    state.params["{ang}"] = 9.9  -- QuickTune writes its own gains
    state.dial_norm = -1.0       -- a schedule change that the script would write
    for _ = 1, 30 do update() end
    local saved = state.saved and state.saved["AMRF_ENABLE"] or -1
    print(string.format('{{"ang":%.4f,"enable":%d,"saved":%d,"text":"%s"}}', state.params["{ang}"], state.params["AMRF_ENABLE"], saved,
        state.texts[#state.texts]))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["ang"] == pytest.approx(9.9)
    assert out["enable"] == 0 and out["saved"] == 0
    assert "QuickTune" in out["text"]


def test_fixed_mass_quadplane_enables_hover_learn():
    d = example("quadplane")
    d["mass"]["max_kg"] = d["mass"]["min_kg"]
    v = physics.analyze(spec.parse_spec(d))
    fx = export.fixed(v)
    assert fx["MOT_HOVER_LEARN"] == 2


@pytest.mark.parametrize(("hz", "rate", "cut"), [(0.5, 0.8, False), (2.0, 0.8, True), (3.5, 0.25, True)], ids=["banks", "2 Hz", "small 3.5 Hz"])
def test_lua_guard_does_not_take_commanded_banks_in_cruise_for_an_oscillation(hz, rate, cut):
    """The roll of a motors-only tailsitter in cruise is slow, and its output is at the limit in each bank: the firmware slew rate stays
    above AMRF_OSC for seconds. SITL cruise: the guard cut the gains of correct tandem and wing45 vehicles in 3 of 5 flights."""
    p = predict.predict(spec.load_spec(EXAMPLES / "wing45.toml"), iters=60)
    out = _run_lua(p.script, f"""
    state.armed, state.flying, state.rel_d, state.in_vtol, state.throttle, state.airspeed = true, true, -20.0, true, 0.5, 18.0
    state.srate = {{0.03, 0.03, 0.03}}
    state.gyro_len = 0.02
    for _ = 1, 25 * 20 do update() end
    state.srate = {{20.0, 0.05, 0.05}}
    state.gyro_len = 0
    for i = 1, 25 * 8 do
        state.gyro_dc = {rate} * math.sin(2 * math.pi * {hz} * i / 25)
        update()
    end
    print(string.format('{{"gr":%.3f}}', state.logs[#state.logs].vals[3]))
    """, init="state.fw_type = 3\n" + _seed_params(p, plane=True))
    assert (out["gr"] < 1) == cut


def test_lua_guard_of_a_quadplane_in_wind_still_counts_a_slow_oscillation():
    """A QuadPlane that hovers in 5 m/s of wind has an airspeed. Its roll does not use the propeller torque, so the hover rule applies:
    a 2 Hz oscillation of 20 deg/s with a high slew rate is an oscillation."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quadplane.toml"), iters=60)
    out = _run_lua(p.script, """
    state.armed, state.flying, state.rel_d, state.in_vtol, state.throttle, state.airspeed = true, true, -20.0, true, 0.5, 5.0
    state.srate = {0.03, 0.03, 0.03}
    state.gyro_len = 0.02
    for _ = 1, 25 * 20 do update() end
    state.srate = {20.0, 0.05, 0.05}
    state.gyro_len = 0
    for i = 1, 25 * 8 do
        state.gyro_dc = 0.35 * math.sin(2 * math.pi * 2.0 * i / 25)
        update()
    end
    print(string.format('{"gr":%.3f}', state.logs[#state.logs].vals[3]))
    """, init="state.fw_type = 3\n" + _seed_params(p, plane=True))
    assert out["gr"] < 1


def test_lua_plane_without_gps_keeps_the_guard_through_throttle_dips():
    """No GPS (no relative altitude): a throttle demand at zero in flight must not reset liftoff and the guard."""
    p = predict.predict(spec.load_spec(EXAMPLES / "wing45.toml"), iters=60)
    init = "state.fw_type = 3\nstate.rel_d = nil\n" + _seed_params(p, plane=True)
    scenario = """
    state.armed = true
    state.flying = true
    state.in_vtol = true
    state.throttle = 0.5
    state.airspeed = 18.0
    state.srate = {0.03, 0.03, 0.03}
    state.gyro_len, state.gyro_pitch = 0.02, 0
    for _ = 1, 25 * 20 do update() end
    local gp = -1
    for i = 1, 25 * 7 do
        state.srate = {0.05, (i % 6 < 4) and 7.0 or 3.0, 0.05}
        state.gyro_pitch = 1.4
        state.throttle = (i % 40 < 5) and 0.0 or 0.45
        update()
        if gp < 0 and state.logs[#state.logs].vals[4] < 1 then gp = i / 25 end
    end
    print(string.format('{"gp":%.3f}', gp))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["gp"] > 0


def test_lua_guard_cut_scales_the_angle_p_below_the_tuner_floor():
    """The guard moves the whole loop down: the angle P floor of the tuner (3.0) applies to the nominal value, not to the cut one."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = """
    state.armed = true
    state.flying = true
    state.throttle = 0.40
    state.srate = {0.2, 0.2, 0.2}
    for _ = 1, 90 do update() end
    local ang0 = state.params["ATC_ANG_RLL_P"]
    local rate0 = state.params["ATC_RAT_RLL_P"]
    state.gyro_len = 0.3
    for i = 1, 25 * 30 do
        state.srate = {(i % 4 == 0) and 1.0 or 25.0, 0.2, 0.2}
        update()
    end
    local g = state.logs[#state.logs].vals[3]
    print(string.format('{"g":%.4f,"ang0":%.4f,"ang1":%.4f,"rate0":%.5f,"rate1":%.5f}', g, ang0,
        state.params["ATC_ANG_RLL_P"], rate0, state.params["ATC_RAT_RLL_P"]))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["g"] == pytest.approx(0.25)
    assert out["rate1"] == pytest.approx(out["rate0"] * out["g"], rel=1e-2)
    assert out["ang1"] == pytest.approx(out["ang0"] * out["g"], rel=1e-2)
    assert out["ang1"] < 3.0


GUARD_STEPS = GUARD_PREFIX + """
    local function gr() return state.logs[#state.logs].vals[3] end
    local function amrg()
        local rows = {}
        for _, l in ipairs(state.amrg) do
            rows[#rows + 1] = string.format('["%s","%s",%.3f]', l.vals[1], l.vals[2], l.vals[3])
        end
        return "[" .. table.concat(rows, ",") .. "]"
    end
    local function ring(seconds) state.gyro_len = 0.15; for _ = 1, 25 * seconds do update() end end
    local function calm(seconds) state.gyro_len = 0.02; for _ = 1, 25 * seconds do update() end end
"""


def test_lua_guard_cuts_in_graded_steps():
    """The first trip of an axis cuts to 0.80, the second to 0.65, then the steps of 0.7 go on to the floor."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_STEPS + """
    local seen = {}
    state.gyro_len = 0.15
    for _ = 1, 25 * 12 do
        update()
        if seen[#seen] ~= gr() then seen[#seen + 1] = gr() end
    end
    local parts = {}
    for i, v in ipairs(seen) do parts[i] = string.format("%.3f", v) end
    print('{"seen":[' .. table.concat(parts, ",") .. ']}')
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["seen"][:3] == pytest.approx([1.0, 0.80, 0.65], abs=1e-3)
    assert out["seen"][3] == pytest.approx(0.455, abs=1e-3)
    assert min(out["seen"]) >= 0.25 - 1e-6


def test_lua_guard_cut_stays_after_30_s_of_calm_and_the_next_trip_cuts_further():
    """No recovery in flight: a cut stays until the disarm, whatever the calm time after it."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_STEPS + """
    ring(2.2)
    local cut = gr()
    calm(30)
    local after = gr()
    ring(2.2)
    print(string.format('{"cut":%.3f,"after":%.3f,"second":%.3f,"amrg":%s}', cut, after, gr(), amrg()))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["cut"] == pytest.approx(0.80, abs=1e-3)
    assert out["after"] == pytest.approx(0.80, abs=1e-3)
    assert out["second"] == pytest.approx(0.65, abs=1e-3)
    assert [r[1] for r in out["amrg"]] == ["ac", "ac"]


def test_lua_guard_fast_trip_cuts_first_to_0_65_and_a_slew_trip_to_0_80():
    """A severe oscillation (fast trip) skips the 0.80 step. A slew or gyro trip keeps it."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + """
    state.srate = {40.0, 25.0, 0.2}
    state.gyro_len = 1.2  -- roll: severe, fast path
    for _ = 1, 25 * 1 do update() end
    local first, why1, second = state.amrg[1].vals[3], state.amrg[1].vals[2], state.amrg[2] and state.amrg[2].vals[3] or 0
    print(string.format('{"first":%.3f,"why":"%s","second":%.3f}', first, why1, second))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["why"] == "fast" and out["first"] == pytest.approx(0.65, abs=1e-3)
    assert out["second"] == pytest.approx(0.455, abs=1e-3)


def test_lua_guard_writes_amrg_with_the_axis_the_reason_and_the_factor():
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + """
    local function amrg()
        local rows = {}
        for _, l in ipairs(state.amrg) do
            rows[#rows + 1] = string.format('["%s","%s",%.3f]', l.vals[1], l.vals[2], l.vals[3])
        end
        return "[" .. table.concat(rows, ",") .. "]"
    end
    -- slew path: a high slew rate on roll with the vehicle moving
    state.srate = {25.0, 0.2, 0.2}
    state.gyro_len = 0.3
    for _ = 1, 25 * 2 do update() end
    local slew = amrg()
    -- fast path, on roll again (the gyro oscillates on that axis)
    state.srate = {40.0, 0.2, 0.2}
    state.gyro_len = 1.2
    for _ = 1, 25 * 1 do update() end
    print('{"slew":' .. slew .. ',"all":' .. amrg() .. '}')
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["slew"][0][:2] == ["RLL", "slew"] and out["slew"][0][2] == pytest.approx(0.80, abs=1e-3)
    assert any(r[1] == "fast" for r in out["all"])


def test_lua_script_keeps_below_the_local_variable_limit():
    """The firmware compiles a Lua chunk with at most 100 local variables ("too many local variables (limit is 100)"):
    the script also has DATA and the names that the generator adds. The test counts the locals at the top level of the template."""
    import re

    text = (Path(lua.__file__).parent / "lua" / "ardumorph.lua").read_text(encoding="utf-8")
    count = 0
    for line in text.splitlines():
        if re.match(r"local function \w+", line):
            count += 1
        elif m := re.match(r"local ([\w, ]+?)\s*(=|$)", line):
            count += len([name for name in m.group(1).split(",") if name.strip()])
    assert count <= 92, count



def test_lua_guard_gyro_count_respects_amrf_osc():
    """docs/method.md tells the user to raise AMRF_OSC before a SYSID chirp: the gyro count must not trip on a chirp of 8.6 deg/s."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + """
    state.params["AMRF_OSC"] = 20
    state.gyro_len = 0.15
    for _ = 1, 25 * 6 do update() end
    print(string.format('{"gr":%.3f}', state.logs[#state.logs].vals[3]))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["gr"] == pytest.approx(1.0)


def test_lua_guard_gyro_count_needs_an_oscillation_not_a_smooth_turn():
    """Smooth S-turns at 1 Hz (no stick step above 0.05, no slew rate) give 14 deg/s AC for several seconds: no oscillation."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + """
    state.gyro_len = 0
    for i = 1, 25 * 8 do
        state.gyro_dc = 0.5 * math.sin(2 * math.pi * 1.0 * i / 25)
        update()
    end
    print(string.format('{"gr":%.3f}', state.logs[#state.logs].vals[3]))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["gr"] == pytest.approx(1.0)


def test_lua_guard_learns_the_gyro_level_of_a_vehicle_with_4_5_deg_s_of_hover_vibration():
    """The level started only under the 3 deg/s floor: a vehicle with 4.5 deg/s RMS of hover vibration never got a level and tripped."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = """
    state.armed = true
    state.flying = true
    state.throttle = 0.35
    state.srate = {0.2, 0.2, 0.2}
    state.gyro_len = 0.082  -- 4.5 deg/s RMS on one axis (the 1 Hz high-pass keeps 97%), a change of sign on every update
    for _ = 1, 25 * 12 do update() end
    print(string.format('{"gr":%.3f}', state.logs[#state.logs].vals[3]))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["gr"] == pytest.approx(1.0)


def test_lua_guard_fast_trips_a_violent_oscillation_at_1_5_hz():
    """A 1.5 Hz oscillation at 120 deg/s has diff/raw = 0.14 at 25 Hz: the fast trip must not need diff/raw above 0.3."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = """
    state.armed = true
    state.flying = true
    state.throttle = 0.35
    state.srate = {0.2, 0.2, 0.2}
    state.gyro_len = 0.02
    for _ = 1, 30 do update() end  -- 1.2 s airborne: past OSC_WARMUP, before OSC_DELAY
    state.srate = {40.0, 0.2, 0.2}
    state.gyro_len = 0
    for i = 1, 40 do  -- 1.6 s: the third sign change comes at 1 s, and OSC_DELAY is not over
        state.gyro_dc = 2.09 * math.sin(2 * math.pi * 1.5 * i / 25)
        update()
    end
    local g = state.logs[#state.logs].vals[3]
    local why = state.amrg[1] and state.amrg[1].vals[2] or "none"
    print(string.format('{"gr":%.3f,"why":"%s"}', g, why))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["gr"] <= 0.81 and out["why"] == "fast"


def test_lua_guard_learns_the_gyro_level_after_stick_moves_during_lift_off():
    """The power is 0 while the pilot moves the sticks: the first calm update gave the level a tiny start value, and the 4.5 deg/s
    hover vibration then never became the level (power above 3 x level) and tripped the gyro count."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = STICKS_MOVE + """
    state.armed = true
    state.flying = true
    state.throttle = 0.35
    state.srate = {0.2, 0.2, 0.2}
    state.gyro_len = 0.02  -- quiet while the pilot lifts off
    moving_sticks(35)  -- 1.4 s of input after lift-off
    for _ = 1, 14 do update() end  -- the stick returns to 0 (an input) at update 36: calm from update 49
    state.gyro_len = 0.082  -- hover vibration of 4.5 deg/s RMS (a change of sign on every update) from the first calm update on
    for _ = 1, 25 * 12 do update() end
    print(string.format('{"gr":%.3f,"n":%d}', state.logs[#state.logs].vals[3], #state.amrg))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["gr"] == pytest.approx(1.0) and out["n"] == 0


def test_lua_guard_fast_trip_ignores_a_flip_with_a_slew_rate_far_above_the_limit():
    """The fast trip needs 5 x the limit (25): the flip test with 25.0 never ran it. A roll flip with 50 on all axes must not trip any axis."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + """
    state.srate = {50.0, 50.0, 50.0}
    for i = 1, 5 do state.gyro_dc = 6.3 * i / 5; update() end
    for _ = 1, 15 do update() end
    for i = 4, 0, -1 do state.gyro_dc = 6.3 * i / 5; update() end
    for _ = 1, 12 do update() end
    state.srate = {0.2, 0.2, 0.2}
    for _ = 1, 25 * 3 do update() end
    local v = state.logs[#state.logs].vals
    print(string.format('{"g":[%.3f,%.3f,%.3f]}', v[3], v[4], v[5]))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["g"] == pytest.approx([1.0, 1.0, 1.0])


def _guard_gains_after(scenario_body: str) -> list:
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = GUARD_PREFIX + scenario_body + """
    local v = state.logs[#state.logs].vals
    print(string.format('{"g":[%.3f,%.3f,%.3f]}', v[3], v[4], v[5]))
    """
    return _run_lua(p.script, scenario, init=init)["g"]


def test_lua_guard_fast_trip_ignores_a_flip_with_a_short_steady_spin():
    """A flip with a 0.4 s steady spin and a slew rate of 50 (10 x the limit) has the one sign change of the ramp down: no oscillation."""
    g = _guard_gains_after("""
    state.srate = {50.0, 50.0, 50.0}
    for i = 1, 5 do state.gyro_dc = 6.3 * i / 5; update() end
    for _ = 1, 10 do update() end
    for i = 4, 0, -1 do state.gyro_dc = 6.3 * i / 5; update() end
    for _ = 1, 12 do update() end
    state.srate = {0.2, 0.2, 0.2}
    for _ = 1, 25 * 3 do update() end
    """)
    assert g == pytest.approx([1.0, 1.0, 1.0])


@pytest.mark.parametrize("rate, updates", [(3.49, 15), (5.24, 8), (5.24, 15), (10.5, 15)])
def test_lua_guard_fast_trip_ignores_one_hard_stick_reversal(rate, updates):
    """A reversal of 200 to 600 deg/s changes the sign of the AC rate two times: at the reversal and at the stop. It is no oscillation."""
    g = _guard_gains_after(f"""
    state.srate = {{50.0, 50.0, 50.0}}
    state.gyro_dc = {rate}
    for _ = 1, {updates} do update() end
    state.gyro_dc = -{rate}
    for _ = 1, {updates} do update() end
    state.gyro_dc = 0
    for _ = 1, 12 do update() end
    state.srate = {{0.2, 0.2, 0.2}}
    for _ = 1, 25 * 3 do update() end
    """)
    assert g == pytest.approx([1.0, 1.0, 1.0])


def test_lua_guard_fast_trip_forgets_an_old_sign_of_the_rate():
    """Roll moves of 30 deg/s, then 5 s of calm, then one move of 300 deg/s. The sign of the AC rate from before the calm must not
    count as the start of an oscillation."""
    g = _guard_gains_after("""
    for _, rate in ipairs({0.52, -0.52, 0}) do state.gyro_dc = rate; for _ = 1, 5 do update() end end
    for _ = 1, 25 * 5 do update() end
    state.srate = {50.0, 50.0, 50.0}
    for _, rate in ipairs({-5.24, 5.24}) do state.gyro_dc = rate; for _ = 1, 10 do update() end end
    state.gyro_dc = 0
    for _ = 1, 12 do update() end
    state.srate = {0.2, 0.2, 0.2}
    for _ = 1, 25 * 3 do update() end
    """)
    assert g == pytest.approx([1.0, 1.0, 1.0])


@pytest.mark.parametrize("before", ["nudge", "vibration"])
@pytest.mark.parametrize("move", ["reversal", "flip"])
def test_lua_guard_fast_trip_ignores_small_rates_before_a_hard_move(before, move):
    """A 15 deg/s nudge or a hover vibration of 5.8 deg/s RMS (8 Hz) changes the sign of the AC rate too. With the two sign changes of
    a stick reversal or a flip after it, that made three. The fast trip is for 45 deg/s RMS: small rates do not count."""
    g = _guard_gains_after(f"""
    local n = 0
    local function disarm_and_arm() state.armed = false; update(); state.armed = true end
    local function fly(rate, updates)
        for _ = 1, updates do
            n = n + 1
            state.gyro_dc = rate + ("{before}" == "vibration" and 0.143 * math.sin(2 * math.pi * 8 * n / 25) or 0)
            update()
        end
    end
    state.gyro_len = 0
    disarm_and_arm()  -- the level of normal flight is learned again, with the vibration
    fly(0, 125)
    if "{before}" == "nudge" then fly(0.26, 5); fly(0, 6) end
    state.srate = {{28.0, 0.2, 0.2}}
    if "{move}" == "reversal" then fly(4.36, 8); fly(-4.36, 8) else fly(5.24, 7) end
    fly(0, 12)
    state.srate = {{0.2, 0.2, 0.2}}
    fly(0, 25 * 3)
    """)
    assert g == pytest.approx([1.0, 1.0, 1.0])


def test_lua_guard_fast_trips_a_violent_oscillation_at_1_hz():
    """A 1 Hz oscillation at 120 deg/s with a slew rate of 40 has three sign changes within the window. Before OSC_DELAY only the fast
    path can trip."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    out = _run_lua(p.script, """
    state.armed, state.flying, state.throttle = true, true, 0.35
    state.srate = {0.2, 0.2, 0.2}
    state.gyro_len = 0
    for _ = 1, 15 do update() end
    state.srate = {40.0, 0.2, 0.2}
    for i = 1, 58 do  -- 2.3 s
        state.gyro_dc = 2.09 * math.sin(2 * math.pi * 1.0 * i / 25)
        update()
    end
    print(string.format('{"gr":%.3f,"why":"%s"}', state.logs[#state.logs].vals[3], state.amrg[1] and state.amrg[1].vals[2] or "none"))
    """, init="state.fw_type = 2\n" + _seed_params(p, plane=False))
    assert out["why"] == "fast" and out["gr"] <= 0.65


@pytest.mark.parametrize("name", ["quad10", "x8_coax", "quadplane", "wing45", "tandem"])
def test_the_script_loads_in_the_memory_that_the_tune_asks_for(name):
    """ArduPlane SITL needs 124 to 132 KB for the script of wing45. Before, the tune asked for 100 KB: "Lua: Insufficent memory loading", so
    the vehicle flew without the gain schedule and without the guard. With 100 KB for x8_coax, 8 of 27 SITL flights lost the script after
    10 s: "Lua: not enough mem". The heap must have 20 % more than the largest use here."""
    p = predict.predict(spec.load_spec(EXAMPLES / f"{name}.toml"), iters=60)
    runtime = lupa.lua53.LuaRuntime()
    kb = runtime.eval("function(text) collectgarbage() collectgarbage('stop') local before = collectgarbage('count') "
                      "assert(load(text)) return collectgarbage('count') - before end")(p.script)
    assert 1.2 * 1024 * kb < p.values["SCR_HEAP_SIZE"]


def test_lua_writes_all_gains_again_after_it_was_off():
    """With one mass, the script writes a gain only when its own value changes. After QuickTune (AMRF_ENABLE = 0) the gains of QuickTune stayed
    when the user set AMRF_ENABLE to 1. The same applies after a landing. At its start, the script tells that it is off or has no guard."""
    d = example("quad10")
    d["mass"] = {k: v for k, v in d["mass"].items() if k != "max_kg"}
    p = predict.predict(spec.parse_spec(d), iters=20)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    out = _run_lua(p.script, """
    state.armed, state.flying = true, true
    for _ = 1, 50 do update() end
    local want = state.params["ATC_RAT_RLL_P"]
    state.params["AMRF_ENABLE"] = 0
    update()
    state.params["ATC_RAT_RLL_P"] = 2.5 * want
    state.params["AMRF_ENABLE"] = 1
    for _ = 1, 3 do update() end
    local again = state.params["ATC_RAT_RLL_P"]
    state.params["ATC_RAT_RLL_P"] = 2.5 * want
    state.armed, state.flying = false, false
    for _ = 1, 3 do update() end
    print(string.format('{"want":%.5f,"again":%.5f,"landed":%.5f}', want, again, state.params["ATC_RAT_RLL_P"]))
    """, init=init)
    assert out["again"] == pytest.approx(out["want"], rel=1e-3) and out["landed"] == pytest.approx(out["want"], rel=1e-3)


def test_lua_plane_on_a_high_pad_is_not_flying():
    """get_relative_position_D_home never gives nil: without a home it gives the barometer altitude. A height above 1 m alone counted as a flight, so
    a QuadPlane that stood armed on a roof went to the minimum-mass gains before the take-off."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quadplane.toml"), iters=60)
    out = _run_lua(p.script, """
    state.armed, state.flying, state.in_vtol, state.throttle, state.airspeed, state.rel_d = true, false, true, 0.08, 0.0, -1.5
    for _ = 1, 100 do update() end
    local ground = state.logs[#state.logs].vals[1]
    state.flying, state.throttle = true, 0.28
    for _ = 1, 25 do update() end
    state.flying = false  -- a short drop of the flag in flight
    for _ = 1, 75 do update() end
    print(string.format('{"ground":%.4f,"air":%.4f}', ground, state.logs[#state.logs].vals[1]))
    """, init="state.fw_type = 3\n" + _seed_params(p, plane=True))
    assert out["ground"] == 1.0 and out["air"] < 0.85


def test_lua_guard_level_does_not_start_from_a_spike_at_the_lift_off():
    """The first value of the slew-rate level was any value: 25 from one correction at 1 s made the limit 75, and a violent oscillation got no cut."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    out = _run_lua(p.script, """
    state.armed, state.flying = true, false
    update()
    state.flying, state.throttle, state.srate = true, 0.35, {25, 0.2, 0.2}
    for _ = 1, 27 do update() end
    state.srate = {40, 0.2, 0.2}
    for i = 1, 25 * 8 do
        state.gyro_dc = 1.2 * math.sin(2 * math.pi * 4 * i / 25)
        update()
    end
    print(string.format('{"gr":%.3f}', state.logs[#state.logs].vals[3]))
    """, init="state.fw_type = 2\n" + _seed_params(p, plane=False))
    assert out["gr"] < 1


@pytest.mark.parametrize("steady", [12, 28, 32, 40])
def test_lua_guard_learns_a_high_steady_slew_rate(steady):
    """The level had a cap at its start, and it learns only below 3 times itself: with a steady slew rate of 32 it stayed at 10, and a gust cut the roll to 0.32."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=40)
    out = _run_lua(p.script, """
    state.armed, state.flying = true, false
    update()
    state.flying, state.throttle, state.gyro_len, state.srate = true, 0.35, 0.02, {%g, 0.2, 0.2}
    for _ = 1, 25 * 30 do update() end
    local level = state.logs[#state.logs].vals[10]
    for i = 1, 25 * 10 do
        local t = 2 * math.pi * i / 25
        state.gyro_dc = 0.2 * math.sin(2.0 * t) + 0.2 * math.sin(1.3 * t + 1) + 0.1 * math.sin(3.1 * t)
        update()
    end
    print(string.format('{"gust":%%.3f,"level":%%.2f}', state.logs[#state.logs].vals[3], level))
    """ % steady, init="state.fw_type = 2\n" + _seed_params(p, plane=False))
    assert out["gust"] == 1 and out["level"] == pytest.approx(steady, rel=0.02)


def test_lua_a_landing_with_the_script_off_still_ends_the_flight():
    """AutoTune sets AMRF_ENABLE = 0 in the air. The landing then did not clear the CG trim of the mixer: the next flight started with it."""
    d = example("quad10")
    v = physics.analyze(spec.parse_spec(d))
    d.pop("frame")
    d["motors"] = [{"position_m": [round(float(x), 4) for x in r.position], "spin": "ccw" if r.spin > 0 else "cw"} for r in v.spec.rotors]
    p = predict.predict(spec.parse_spec(d), iters=20)
    out = _run_lua(p.script, """
    state.armed, state.flying = true, false
    update()
    state.flying, state.throttle, state.roll_cmd = true, 0.4, 0.1
    for _ = 1, 25 * 20 do update() end
    local function spread() local t = state.loaded_factors.th; return math.max(table.unpack(t)) - math.min(table.unpack(t)) end
    local flight = spread()
    state.params["AMRF_ENABLE"] = 0
    update()
    state.armed, state.flying = false, false
    update()
    print(string.format('{"flight":%.4f,"landed":%.4f}', flight, spread()))
    """, init="state.fw_type = 2\n" + _seed_params(p, plane=False))
    assert out["flight"] > 0.05 and out["landed"] < 0.01


@pytest.mark.parametrize("change", ["state.rc_valid = false", "state.params['QUIK_ENABLE'] = 1; state.params['QUIK_RC_FUNC'] = 300; state.aux = {[300] = 0}"])
def test_lua_feel_dial_needs_rc_input_and_a_switch_of_its_own(change):
    """Without RC input the channel reads low, and the switch of QuickTune (option 300 too) is low in normal flight: both were the most gentle feel."""
    p = predict.predict(spec.load_spec(EXAMPLES / "quad10.toml"), iters=60)
    out = _run_lua(p.script, f"""
    state.armed, state.flying, state.throttle = true, true, 0.4
    for _ = 1, 120 do update() end
    local tuned = state.params["ATC_ANG_RLL_P"]
    {change}
    for _ = 1, 60 do update() end
    state.dial_norm = -1.0
    for _ = 1, 5 do update() end
    print(string.format('{{"tuned":%.4f,"after":%.4f}}', tuned, state.params["ATC_ANG_RLL_P"]))
    """, init="state.fw_type = 2\nstate.dial_norm = 1.0\n" + _seed_params(p, plane=False))
    assert out["after"] == pytest.approx(out["tuned"], rel=1e-3)
