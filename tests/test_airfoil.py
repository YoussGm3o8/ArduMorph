"""The airfoil of a wing: the zero-lift angle, the largest lift and the pitching moment (ardumorph/data/airfoils.json)."""

import copy
import math
import tomllib
from pathlib import Path

import numpy as np
import pytest

from ardumorph import aero, airfoil, fixedwing
from ardumorph.physics import analyze
from ardumorph.predict import predict
from ardumorph.spec import SpecError, parse_spec

EXAMPLES = Path(__file__).parent.parent / "examples"


def plane(**fields):
    d = tomllib.loads((EXAMPLES / "plane.toml").read_text(encoding="utf-8"))
    d["wings"][0] |= fields
    return d


def test_a_wing_without_an_airfoil_does_not_change():
    alpha = np.radians(np.linspace(-180, 180, 721))
    a, b = aero.coefficients(alpha, 6.0, 0.03), aero.coefficients(alpha, 6.0, 0.03, None, 0.0, aero.STALL)
    assert np.array_equal(a[0], b[0]) and np.array_equal(a[1], b[1])
    wing = parse_spec(plane()).wings[0]
    assert (wing.zero_lift, wing.stall) == (0.0, aero.STALL)


def test_a_named_airfoil_gives_the_xfoil_values_at_the_cruise_reynolds_number():
    """XFOIL at a Reynolds number of 200,000: zero lift at -4.2 deg, CL max 1.42, cm -0.105. A wing has 0.9 of the CL max of its
    airfoil and AR / (AR + 2) of its moment."""
    d = plane(airfoil="NACA4412")
    chord = d["wings"][0]["area_m2"] / d["wings"][0]["span_m"]
    d["aero"]["cruise_ms"] = 200_000 * 1.46e-5 / chord
    wing = parse_spec(d).wings[0]
    aspect = wing.span**2 / wing.area
    assert math.degrees(wing.zero_lift) == pytest.approx(-4.17, abs=0.05)
    cl, _ = aero.coefficients(np.radians(np.linspace(-10, 40, 2001)), aspect, 0.03, None, wing.zero_lift, wing.stall)
    assert cl.max() == pytest.approx(0.9 * 1.42, rel=0.01)
    assert wing.cm0 == pytest.approx(-0.105 * aspect / (aspect + 2), abs=0.002)
    assert aero.coefficients(np.array([wing.zero_lift]), aspect, 0.03, None, wing.zero_lift, wing.stall)[0] == pytest.approx(0.0, abs=1e-4)


def test_the_values_of_a_polar_give_the_same_wing_as_the_name():
    named = parse_spec(plane(airfoil="naca 4412")).wings[0]
    v, cl_max, _ = airfoil.at("NACA4412", parse_spec(plane()).cruise * named.area / named.span / 1.46e-5)
    typed = parse_spec(plane(zero_lift_deg=v, cl_max=cl_max, cm0=named.cm0)).wings[0]
    assert (typed.zero_lift, typed.stall, typed.cm0) == pytest.approx((named.zero_lift, named.stall, named.cm0))
    own = parse_spec(plane(airfoil="NACA4412", cm0=0.01, zero_lift_deg=-3.0)).wings[0]  # a value of the user wins
    assert own.cm0 == 0.01 and math.degrees(own.zero_lift) == pytest.approx(-3.0)


def test_a_cambered_wing_stalls_later_and_flies_level_at_a_lower_angle():
    flat, cambered = (analyze(parse_spec(x)) for x in (plane(), plane(airfoil="NACA4412")))
    ratio = aero.stall_speed(cambered.spec, 1.0) / aero.stall_speed(flat.spec, 1.0)
    assert 0.80 < ratio < 0.92
    v = np.array([15.0, 0.0, 0.0])
    lift = [-aero.wings_loads(x.spec, np.zeros(3), v, np.zeros(3))[0][2] for x in (flat, cambered)]
    assert lift[1] > lift[0] + 5.0  # N, more lift at the same attitude


def test_a_plane_with_a_cambered_wing_gets_a_tune_that_passes():
    flat, cambered = plane(), plane(airfoil="NACA4412")
    for d in (flat, cambered):
        del d["aero"]["airspeed_min_ms"]  # from the stall speed
    flat, prediction = predict(parse_spec(flat), iters=20), predict(parse_spec(cambered), iters=20)
    assert prediction.values["AIRSPEED_MIN"] <= flat.values["AIRSPEED_MIN"]
    assert fixedwing._airspeed_bounds(prediction.vehicle)[0] >= 1.1 * aero.stall_speed(prediction.vehicle.spec, prediction.vehicle.max.mass)


def test_the_gazebo_export_has_the_airfoil():
    """a0 of the LiftDrag plugin adds to the angle of the wing: without the zero-lift angle, the Gazebo plane flew nose high."""
    from ardumorph import gazebo_export

    def first(d):
        wing = parse_spec(d).wings[0]
        xml = gazebo_export._wing_lift_drag_xml(wing, wing.area, wing.span**2 / wing.area, wing.dihedral, np.zeros(3))
        return [float(xml.split(f"<{k}>")[1].split("<")[0]) for k in ("a0", "alpha_stall")]

    flat, cambered = first(plane()), first(plane(airfoil="NACA4412"))
    zero_lift = parse_spec(plane(airfoil="NACA4412")).wings[0].zero_lift
    assert flat == pytest.approx([math.radians(2.0), aero.STALL]) and cambered[0] == pytest.approx(math.radians(2.0) - zero_lift)
    assert cambered[1] > flat[1]


@pytest.mark.parametrize(("fields", "message"), [({"airfoil": "NACA9999"}, "NACA4412"), ({"cl_max": 0.2}, "cl_max"),
                                                 ({"zero_lift_deg": 30.0}, "zero_lift_deg"), ({"airfoil": 4412}, "airfoil")])
def test_a_wrong_airfoil_gives_an_error_that_tells_what_to_do(fields, message):
    with pytest.raises(SpecError, match=message):
        parse_spec(copy.deepcopy(plane(**fields)))
