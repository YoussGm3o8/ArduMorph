"""The position and altitude loops around the tune."""

import numpy as np
from conftest import example

from ardumorph import outer, params, physics, tune
from ardumorph.predict import predict
from ardumorph.spec import parse_spec


def test_the_firmware_gains_fit_a_usual_vehicle_and_the_report_tells_so():
    p = predict(parse_spec(example("quad10")), iters=60)
    assert not [n for n in p.values if n.startswith("PSC_NE")]
    assert "## Position and altitude loops" in p.report and "The firmware gains fit this vehicle" in p.report


def test_slow_motors_get_lower_horizontal_speed_gains():
    v = physics.analyze(parse_spec(example("hexa15")))
    slow = lambda c: physics.replace(c, tau_m=0.35)
    v = physics.replace(v, min=slow(v.min), max=slow(v.max))
    values = {"ATC_RAT_RLL_P": 0.1, "ATC_RAT_PIT_P": 0.1, "ATC_INPUT_TC": 0.15, "PSC_D_ACC_P": 0.03, "PSC_D_ACC_I": 0.06}
    changed, margins = outer.gains(v, values, values)
    before = outer.margins(v, v.min, values)["horizontal speed"]
    assert before[1] < tune.GM_LIMIT <= margins["horizontal speed"][1]
    assert 0.35 * 2 <= changed["PSC_NE_VEL_P"] < 2 and changed["PSC_NE_VEL_I"] == changed["PSC_NE_VEL_P"] / 2
    params.check(changed)


def test_the_margins_of_a_known_loop():
    # P / s with a delay: the phase margin is 90 deg less the delay at the crossover, the gain margin is pi / 2 / (P delay)
    s = 1j * outer.W
    pm, gm = outer._margins(2.0 / s * np.exp(-0.1 * s))
    assert abs(pm - (90 - np.degrees(0.2))) < 0.5 and abs(gm - 20 * np.log10(np.pi / 2 / 0.2)) < 0.1
