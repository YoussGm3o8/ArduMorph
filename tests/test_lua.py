"""Headless Lua 5.3 runtime tests for ardumorph.lua (B1, B2, B3, H3, H4, H6.5, H7, M4, M5, L1)."""

import json
import shutil
import subprocess
import tomllib
from pathlib import Path

import pytest

from ardumorph import export, lua, params, physics, predict, spec

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"
LUA_BIN = shutil.which("lua5.3") or shutil.which("lua")

HARNESS = r"""
local state = {
    params = {},
    texts = {},
    logs = {},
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
    gyro_len = 0.02,
    srate = {0.5, 0.5, 0.5},
    fw_type = 2,
    in_vtol = true,
    in_assist = false,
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
    add_table = function(_, _, _, _) return true end,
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
vehicle = {get_likely_flying = function() return state.flying end}
FWVersion = {type = function() return state.fw_type end}
rc = {find_channel_for_option = function() return nil end}
gcs = {send_text = function(_, sev, text) state.texts[#state.texts + 1] = text end}
logger = {
    write = function(_, name, cols, fmt, ...)
        state.logs[#state.logs + 1] = {name = name, cols = cols, vals = {...}}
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
    get_gyro = function() local v = Vector3f(); v:x(state.gyro_len); return v end,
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


def _run_lua(script: str, scenario: str, init: str = "") -> dict:
    assert LUA_BIN is not None, "lua5.3 is required to run Lua runtime tests"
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
    proc = subprocess.run([LUA_BIN, "-e", driver], capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"Lua error:\n{proc.stderr}\n{proc.stdout}"
    return json.loads(proc.stdout.strip().splitlines()[-1])


@pytest.mark.skipif(LUA_BIN is None, reason="lua5.3 not installed")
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


@pytest.mark.skipif(LUA_BIN is None, reason="lua5.3 not installed")
def test_lua_freezes_hover_and_lambda_in_quadplane_fw_cruise_and_resets_guard_blanking():
    p = predict.predict(spec.load_spec(EXAMPLES / "quadplane.toml"), iters=60)
    init = "state.fw_type = 3\n" + _seed_params(p, plane=True)
    scenario = """
    state.armed = true
    state.flying = true
    state.rel_d = -15.0
    -- Hover at low mass in 5 m/s wind (relaxed non-tailsitter wind gate allows mass adaptation)
    state.in_vtol = true
    state.throttle = 0.28
    state.airspeed = 5.0
    for _ = 1, 100 do update() end
    local lam_hover = state.logs[#state.logs].vals[1]
    local hov_hover = state.logs[#state.logs].vals[2]
    -- Transition to fixed-wing cruise: VTOL motors off, airspeed 22 m/s
    state.in_vtol = false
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
    print(string.format('{"lam_h":%.4f,"hov_h":%.4f,"lam_c":%.4f,"hov_c":%.4f,"spd_c":%.2f,"gr_b":%.3f}',
        lam_hover, hov_hover, lam_cruise, hov_cruise, spd_cruise, gr_back))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["lam_h"] < 0.85  # adapted despite 5 m/s headwind
    assert out["spd_c"] > 15.0
    assert out["lam_c"] == pytest.approx(out["lam_h"], abs=1e-3)
    assert out["hov_c"] == pytest.approx(out["hov_h"], abs=1e-3)
    assert out["gr_b"] == pytest.approx(1.0)  # fresh post-cruise OSC_DELAY blanking prevented false trip


@pytest.mark.skipif(LUA_BIN is None, reason="lua5.3 not installed")
def test_lua_plane_no_gps_liftoff_fallback():
    p = predict.predict(spec.load_spec(EXAMPLES / "quadplane.toml"), iters=60)
    init = "state.fw_type = 3\nstate.rel_d = nil\n" + _seed_params(p, plane=True)
    scenario = """
    state.armed = true
    state.flying = true
    state.in_vtol = true
    state.throttle = 0.30
    state.airspeed = 0.0
    for _ = 1, 100 do update() end
    local lam = state.logs[#state.logs].vals[1]
    print(string.format('{"lam":%.4f}', lam))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["lam"] < 0.85


@pytest.mark.skipif(LUA_BIN is None, reason="lua5.3 not installed")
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


@pytest.mark.skipif(LUA_BIN is None, reason="lua5.3 not installed")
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
    -- Severe oscillation (> 3x limit and > 30 deg/s RMS) for 0.6 s must fast-trip before OSC_DELAY
    state.srate = {40.0, 0.2, 0.2}
    state.gyro_len = 0.9
    for _ = 1, 15 do update() end
    local gr = state.logs[#state.logs].vals[3]
    print(string.format('{"gr":%.3f}', gr))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert out["gr"] <= 0.71


@pytest.mark.skipif(LUA_BIN is None, reason="lua5.3 not installed")
def test_lua_cg_trim_bounds_throttle_factors_below_one():
    p = predict.predict(spec.load_spec(EXAMPLES / "tquad.toml"), iters=60)
    init = "state.fw_type = 2\n" + _seed_params(p, plane=False)
    scenario = """
    state.armed = true
    state.flying = true
    state.throttle = 0.40
    state.pitch_cmd = 0.35
    for _ = 1, 150 do update() end
    local max_th = 0
    for _, v in ipairs(state.loaded_factors.th) do
        if v > max_th then max_th = v end
    end
    local cgp = state.logs[#state.logs].vals[7]
    print(string.format('{"max_th":%.6f,"cgp":%.5f,"ops":%d}', max_th, cgp, #state.mixer_ops))
    """
    out = _run_lua(p.script, scenario, init=init)
    assert abs(out["cgp"]) > 0.01
    assert out["max_th"] <= 1.0 + 1e-6
    assert out["ops"] >= 6


def test_fixed_mass_quadplane_enables_hover_learn():
    d = tomllib.loads((EXAMPLES / "quadplane.toml").read_text(encoding="utf-8"))
    d["mass"]["max_kg"] = d["mass"]["min_kg"]
    v = physics.analyze(spec.parse_spec(d))
    fx = export.fixed(v)
    assert fx["MOT_HOVER_LEARN"] == 2
