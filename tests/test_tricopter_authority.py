"""Vectored yaw of a tricopter tiltrotor: no arm for a rotor on the centreline."""

from conftest import example

from ardumorph import physics
from ardumorph.spec import SpecError, parse_spec


def test_a_rotor_on_the_centreline_has_no_vectored_yaw_arm():
    d = example("tricopter_tiltrotor")
    d["vtol"]["tilt_mask"] = 8  # only the rear rotor on the centreline tilts: it makes no yaw moment
    try:
        v = physics.analyze(parse_spec(d))
    except SpecError:
        return
    assert v.min.ka[2] < 0.01
