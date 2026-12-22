"""The position and altitude loops around the tune."""

import numpy as np
from conftest import example

from ardumorph import outer
from ardumorph.predict import predict
from ardumorph.spec import parse_spec


def test_the_firmware_gains_fit_a_usual_vehicle_and_the_report_tells_so():
    p = predict(parse_spec(example("quad10")), iters=60)
    assert not [n for n in p.values if n.startswith("PSC_NE")]
    assert "## Position and altitude loops" in p.report and "The firmware gains fit this vehicle" in p.report


def test_the_report_names_a_loop_with_a_low_margin():
    d = example("hexa15")
    d["motor"]["tau_s"] = 0.25
    p = predict(parse_spec(d), iters=60)
    assert not [n for n in p.values if n.startswith("PSC_NE")]  # lower speed gains alone gave the position loop 9 deg
    assert "dB: horizontal speed" in p.report and "Look for a slow oscillation" in p.report


def test_the_margins_of_a_known_loop():
    # P / s with a delay: the phase margin is 90 deg less the delay at the crossover, the gain margin is pi / 2 / (P delay)
    s = 1j * outer.W
    pm, gm = outer._margins(2.0 / s * np.exp(-0.1 * s))
    assert abs(pm - (90 - np.degrees(0.2))) < 0.5 and abs(gm - 20 * np.log10(np.pi / 2 / 0.2)) < 0.1
