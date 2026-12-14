"""Headless Lua 5.3 runtime tests for ardumorph.lua (B2, B3, H6.5, M4, L1)."""

import json
import shutil
import subprocess
import tomllib
from pathlib import Path

import pytest

from ardumorph import export, lua, physics, predict, spec

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"
LUA_BIN = shutil.which("lua5.3") or shutil.which("lua")

HARNESS = r"""
local state = {
    params = {},
    texts = {},
    logs = {},
    loaded_factors = {},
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

function Parameter(name)
    return {
        get = function() return state.params[name] end,
        set = function(_, val) state.params[name] = val end,
    }
end

function motor_factor_table()
    local t = {r = {}, p = {}, y = {}, th = {}}
    function t:roll(i, v) self.r[i + 1] = v end
    function t:pitch(i, v) self.p[i + 1] = v end
    function t:yaw(i, v) self.y[i + 1] = v end
    function t:throttle(i, v) self.th[i + 1] = v end
    return t
end

Motors_dynamic = {
    add_motor = function() end,
    load_factors = function(_, t) state.loaded_factors = t end,
    init = function() return true end,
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
quadplane = {
    in_vtol_mode = function() return state.in_vtol end,
    in_assisted_flight = function() return state.in_assist end,
}
"""


def _run_lua(script: str, scenario: str, init: str = "") -> dict:
    assert LUA_BIN is not None, "lua5.3 is required to run Lua runtime tests"
    driver = (
        HARNESS
        + "\n"
        + init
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
    # Q_A_INPUT_TC is intentionally absent (nil) before Q_ENABLE=1 reboot.
    scenario = """
    for _ = 1, 5 do update() end
    print(string.format('{"texts": %d, "warn": %q}', #state.texts, state.texts[#state.texts] or ""))
    """
    out = _run_lua(script, scenario, init="state.fw_type = 3")
    assert "reboot required" in out["warn"]


@pytest.mark.skipif(LUA_BIN is None, reason="lua5.3 not installed")
def test_lua_freezes_hover_and_lambda_in_quadplane_fw_cruise():
    p = predict.predict(spec.load_spec(EXAMPLES / "quadplane.toml"), iters=60)
    script = p.script
    init = 'state.fw_type = 3; state.params["Q_A_INPUT_TC"] = 0.15'
    scenario = """
    state.armed = true
    state.flying = true
    state.rel_d = -15.0
    -- First hover at high mass so hover stays near u_max and lambda near 1.0
    state.in_vtol = true
    state.throttle = 0.60
    state.airspeed = 0.0
    for _ = 1, 50 do update() end
    local lam_hover = state.logs[#state.logs].vals[1]
    local hov_hover = state.logs[#state.logs].vals[2]
    -- Now transition to fixed-wing cruise: VTOL motors off, airspeed 22 m/s
    state.in_vtol = false
    state.throttle = 0.0
    state.airspeed = 22.0
    for _ = 1, 150 do update() end
    local lam_cruise = state.logs[#state.logs].vals[1]
    local hov_cruise = state.logs[#state.logs].vals[2]
    local spd_cruise = state.logs[#state.logs].vals[9]
    print(string.format('{"lam_h":%.4f,"hov_h":%.4f,"lam_c":%.4f,"hov_c":%.4f,"spd_c":%.2f}',
        lam_hover, hov_hover, lam_cruise, hov_cruise, spd_cruise))
    """
    out = _run_lua(script, scenario, init=init)
    assert out["spd_c"] > 15.0
    assert out["lam_c"] == pytest.approx(out["lam_h"], abs=1e-3)
    assert out["hov_c"] == pytest.approx(out["hov_h"], abs=1e-3)


@pytest.mark.skipif(LUA_BIN is None, reason="lua5.3 not installed")
def test_lua_guard_scales_ff_and_resets_on_disarm():
    v = physics.analyze(spec.load_spec(EXAMPLES / "heli500.toml"))
    p = predict.predict(v.spec, iters=60)
    script = p.script
    init = 'state.fw_type = 2; state.params["ATC_INPUT_TC"] = 0.15'
    scenario = """
    state.armed = true
    state.flying = true
    state.throttle = 0.40
    state.srate = {0.2, 0.2, 0.2}
    for _ = 1, 90 do update() end
    local ff_before = state.params["ATC_RAT_RLL_FF"]
    local p_before = state.params["ATC_RAT_RLL_P"]
    -- Inject strong roll oscillation for 2.0 s (> OSC_HOLD = 1.5 s)
    state.srate = {25.0, 0.2, 0.2}
    state.gyro_len = 0.5
    for _ = 1, 50 do update() end
    local ff_after = state.params["ATC_RAT_RLL_FF"]
    local p_after = state.params["ATC_RAT_RLL_P"]
    -- Disarm and verify reset
    state.armed = false
    state.flying = false
    update()
    local ff_reset = state.params["ATC_RAT_RLL_FF"]
    print(string.format('{"ff0":%.5f,"ff1":%.5f,"p0":%.5f,"p1":%.5f,"ffr":%.5f}',
        ff_before, ff_after, p_before, p_after, ff_reset))
    """
    out = _run_lua(script, scenario, init=init)
    assert out["ff1"] == pytest.approx(out["ff0"] * 0.7, rel=1e-2)
    assert out["p1"] == pytest.approx(out["p0"] * 0.7, rel=1e-2)
    assert out["ffr"] == pytest.approx(out["ff0"], rel=1e-2)


@pytest.mark.skipif(LUA_BIN is None, reason="lua5.3 not installed")
def test_lua_cg_trim_preserves_total_throttle_sum_on_asymmetric_frame():
    p = predict.predict(spec.load_spec(EXAMPLES / "tquad.toml"), iters=60)
    script = p.script
    init = 'state.fw_type = 2; state.params["FRAME_CLASS"] = 17; state.params["ATC_INPUT_TC"] = 0.15'
    scenario = """
    local orig_sum = 0
    for _, v in ipairs(state.loaded_factors.th) do orig_sum = orig_sum + v end
    state.armed = true
    state.flying = true
    state.throttle = 0.40
    state.pitch_cmd = 0.25
    for _ = 1, 120 do update() end
    local new_sum = 0
    for _, v in ipairs(state.loaded_factors.th) do new_sum = new_sum + v end
    local cgp = state.logs[#state.logs].vals[7]
    print(string.format('{"orig":%.6f,"new":%.6f,"cgp":%.5f}', orig_sum, new_sum, cgp))
    """
    out = _run_lua(script, scenario, init=init)
    assert abs(out["cgp"]) > 0.01
    assert out["new"] == pytest.approx(out["orig"], rel=1e-4)


def test_fixed_mass_quadplane_enables_hover_learn():
    d = tomllib.loads((EXAMPLES / "quadplane.toml").read_text(encoding="utf-8"))
    d["mass"]["max_kg"] = d["mass"]["min_kg"]
    v = physics.analyze(spec.parse_spec(d))
    fx = export.fixed(v)
    assert fx["MOT_HOVER_LEARN"] == 2
