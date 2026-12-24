"""Findings of the review of 2026-12-24 on vehicles with a wing: the pusher of a QuadPlane, the stall speed, the slew limit and the roll limit."""

import numpy as np
import pytest
from conftest import example

from ardumorph import aero, airfoil, cruise, slew
from ardumorph.physics import analyze
from ardumorph.predict import predict
from ardumorph.spec import SpecError, parse_spec


def test_the_pusher_of_a_quadplane_has_the_torque_of_its_own_thrust():
    """The thrust came from cruise_motor_thrust_n and the torque from a lift motor: a small pusher took 2.6 times its power. The efficiency of a propeller
    does not change with its size, so a weaker pusher must not need more power for the same drag."""
    d = example("quadplane")

    def power(thrust):
        d["vtol"]["cruise_motor_thrust_n"] = thrust
        v = analyze(parse_spec(d))
        return cruise._wing_power(v, v.min, 12.0)

    assert power(8.0) == pytest.approx(power(25.0), rel=0.05)


def test_a_cruise_airspeed_at_the_stall_is_an_error():
    """AIRSPEED_MIN has a cap of 0.85 x cruise: with a cruise at the stall speed it came out below the stall."""
    d = example("plane")
    v_stall = aero.stall_speed(parse_spec(d), analyze(parse_spec(d)).max.mass)
    d["aero"] = {k: v for k, v in d["aero"].items() if not k.startswith("airspeed_")} | {"cruise_ms": round(1.02 * v_stall, 1)}
    with pytest.raises(SpecError, match="stall speed"):
        predict(parse_spec(d), iters=5)


def test_the_slew_limit_is_for_the_highest_gains_of_the_schedule():
    """ATC_RAT_x_SMAX is one value for all airspeeds. It came from the hover gains, and the gains at an airspeed can be 2.2 times higher."""
    v = analyze(parse_spec(example("wing45")))
    gains = np.tile([0.1, 0.1, 0.002, 40.0, 40.0, 6.0], (3, 1))
    hover, fast = slew.smax(v, gains, gains), slew.smax(v, gains, gains, np.array([1.0, 2.0, 1.0]))
    assert fast["ATC_RAT_PIT_SMAX"] == pytest.approx(2 * hover["ATC_RAT_PIT_SMAX"], rel=0.01) and fast["ATC_RAT_RLL_SMAX"] == hover["ATC_RAT_RLL_SMAX"]


def test_a_tailsitter_that_leans_far_for_the_cruise_has_a_roll_limit():
    """Q_A_ANGLE_MAX is the cruise tilt, up to 80 deg. Without Q_TAILSIT_RLL_MX, a full roll stick in the hover also asked for 80 deg."""
    values = predict(parse_spec(example("tandem")), iters=5).values
    assert values["ATC_ANGLE_MAX"] > 45 and values["Q_TAILSIT_RLL_MX"] == 45


def test_a_rotor_of_another_size_has_its_own_drag():
    d = example("quad10")
    v = analyze(parse_spec(d))
    half = aero.rotor_drag(v.spec, v.prop, 3.0, 10.0, 0.2, 0.5 * v.spec.prop_diameter)
    assert half != aero.rotor_drag(v.spec, v.prop, 3.0, 10.0, 0.2)


def test_an_airfoil_that_is_not_naca_has_an_outline():
    assert np.allclose(airfoil.outline("Clark Y"), airfoil.outline("0012"))
