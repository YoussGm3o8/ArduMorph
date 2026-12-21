"""ATC_RAT_x_SMAX: the firmware slew limiter law and the SMAX of the tune."""

import math

import numpy as np
import pytest
from conftest import example

from ardumorph import export, slew, tune
from ardumorph.predict import predict
from ardumorph.spec import parse_spec

AXES = ("RLL", "PIT", "YAW")


def test_slew_rate_of_a_sine_follows_the_firmware_law():
    dt, f, amp = 1 / 400, 5.0, 0.2
    u = amp * np.sin(2 * math.pi * f * np.arange(int(4 / dt)) * dt)[None]
    got = slew.slew_rate(u, dt)[0, -400:].mean()
    want = 2 * math.pi * f * amp / math.sqrt(1 + (f / 25) ** 2)  # peak of the 25 Hz low-passed derivative
    assert got == pytest.approx(want, rel=0.1)
    assert slew.slew_rate(np.ones((1, 800)), dt).max() == 0.0


def test_slew_rate_holds_a_peak_for_300_ms_then_decays():
    dt = 1 / 400
    u = np.zeros((1, 1600))
    u[0, 400:] = np.cumsum(np.r_[np.ones(20), np.zeros(1180)]) * dt  # one ramp of 0.05 s
    s = slew.slew_rate(u, dt)[0]
    peak = s.max()
    assert peak > 0 and s[400 + 20 + 80] > 0.5 * peak  # still held 0.2 s after the ramp
    assert s[-1] < 0.2 * peak  # decayed after 3 s


@pytest.fixture(scope="module")
def quad():
    return predict(parse_spec(example("quad5")))


def test_the_tune_exports_smax_above_the_slew_of_hard_flying(quad):
    values, v = quad.values, quad.vehicle
    plants = tune.Plant.cat([tune.axis_plants(v, c) for c in (v.min, v.max)])
    rate = slew.hard_flying(plants, np.concatenate([quad.tuned["min"], quad.tuned["max"]]), v.dt)
    worst = np.maximum(rate[:3], rate[3:])
    for axis, x in zip(AXES, worst):
        smax = values[f"ATC_RAT_{axis}_SMAX"]
        assert slew.SMAX_RANGE[0] <= smax <= slew.SMAX_RANGE[1]
        assert smax >= min(slew.SMAX_MARGIN * x, slew.SMAX_RANGE[1]) * 0.999


def test_smax_is_exceeded_by_a_loop_with_too_much_gain(quad):
    v = quad.vehicle
    plants = tune.Plant.cat([tune.axis_plants(v, c) for c in (v.min, v.max)])
    params = np.concatenate([quad.tuned["min"], quad.tuned["max"]])
    params[:, :3] *= 6  # far above the gain margin
    rate = slew.hard_flying(plants, params, v.dt)
    smax = np.array([quad.values[f"ATC_RAT_{a}_SMAX"] for a in AXES])
    assert np.all(rate[:3] > smax) and np.all(rate[3:] > smax)


def test_the_parameter_file_of_a_quadplane_names_smax_with_q_a():
    p = predict(parse_spec(example("wing45")))
    names = export.firmware_values(p.vehicle, p.values)
    assert all(names[f"Q_A_RAT_{a}_SMAX"] > 0 for a in AXES)
    assert not any(n.startswith("ATC_") for n in names)
