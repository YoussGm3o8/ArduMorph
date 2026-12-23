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
from ardumorph.spec import SpecError, TuneError, parse_spec

EXAMPLES = Path(__file__).parent.parent / "examples"


def plane(**fields):
    d = tomllib.loads((EXAMPLES / "plane.toml").read_text(encoding="utf-8"))
    d["wings"][0] |= fields
    return d


def thin_airfoil(name):
    """Zero-lift angle (deg) and moment about the quarter chord from the camber line (Glauert), without viscosity."""
    theta = np.linspace(0, np.pi, 4001)
    slope = airfoil.camber_line(airfoil.find(name), (1 - np.cos(theta)) / 2)[1]
    a = [2 / np.pi * np.trapezoid(slope * np.cos(k * theta), theta) for k in (1, 2)]
    return -math.degrees(np.trapezoid(slope * (np.cos(theta) - 1), theta) / np.pi), np.pi / 4 * (a[1] - a[0])


@pytest.mark.parametrize(("name", "zero_lift", "moment"), [("0012", 0.0, 0.0), ("2412", -2.08, -0.053), ("4412", -4.15, -0.106), ("23012", -1.09, -0.013)])
def test_the_shape_is_the_naca_shape(name, zero_lift, moment):
    """The textbook values of thin airfoil theory need the correct camber line; the section has the thickness of its number."""
    assert thin_airfoil(name) == pytest.approx((zero_lift, moment), abs=0.01)
    foil = airfoil.find(name)
    x, z = airfoil.section(foil, 200).T
    assert x[0] == pytest.approx(1.0, abs=2e-3) and x[199] == pytest.approx(0.0, abs=1e-3) and z[:200].sum() > z[199:].sum()
    top, bottom = (np.interp(np.linspace(0.05, 0.95, 91), *s.T) for s in (np.column_stack([x, z])[199::-1], np.column_stack([x, z])[199:]))
    assert (top - bottom).max() == pytest.approx(foil.thickness, rel=0.02)


@pytest.mark.parametrize("name", ["0009", "2412", "2415", "4415", "6409", "1408", "23012", "24015", "43012", "23112"])
def test_the_table_agrees_with_theory_at_a_high_reynolds_number(name):
    """XFOIL with a thin boundary layer is near thin airfoil theory. The table must also be right between its points."""
    zero_lift, cl_max, moment = airfoil.at(airfoil.find(name), 1e6)
    theory = thin_airfoil(name)
    assert zero_lift == pytest.approx(theory[0], abs=0.6) and moment == pytest.approx(theory[1], abs=0.02)
    assert 0.8 < cl_max < 2.0
    assert airfoil.at(airfoil.find(name), 1e5)[1] < cl_max + 0.05  # less lift at a low Reynolds number


@pytest.mark.parametrize(("name", "same"), [("NACA 4412", "4412"), ("naca-23012", "23012"), (2412, "2412")])
def test_an_airfoil_has_one_name(name, same):
    assert airfoil.find(name) == airfoil.find(same) and airfoil.find(name).name == "NACA" + same


def test_the_gazebo_wing_has_the_section_of_its_airfoil():
    from ardumorph import look

    line = np.column_stack([np.zeros(5), np.linspace(-0.5, 0.5, 5), np.zeros(5)])  # to the left, as gazebo_export
    for name in (None, "NACA4412", "NACA23012"):
        points = look.wing(line, np.array([1.0, 0, 0]), 0.2, name).reshape(-1, 3)
        want = 0.2 * (airfoil.outline(name, 15) * (-1, 1) + (0.25, 0))
        middle = points[np.abs(points[:, 1]) < 1e-9][:, [0, 2]]
        assert max(np.linalg.norm(middle - q, axis=1).min() for q in want) < 1e-9 and len(np.unique(middle.round(6), axis=0)) == len(want)


def test_the_check_reply_has_the_section_of_each_wing():
    from ardumorph import app

    wings = app.check(plane(airfoil="4412"))["wings"]
    assert [w["airfoil"] for w in wings] == ["NACA4412", None, None]
    assert wings[0]["zero_lift_deg"] < -3 and np.allclose(wings[0]["outline"], airfoil.outline("NACA4412"), atol=1e-4)
    assert [w["own"] for w in wings] == [False] * 3
    for polar in ({"zero_lift_deg": -3.0}, {"cl_max": 1.35}, {"cm0": -0.05}):
        assert [w["own"] for w in app.check(plane(**polar))["wings"]] == [True, False, False], polar


def test_a_refused_tailsitter_with_camber_names_the_airfoil(monkeypatch):
    """The motors hold the moment of the airfoil: the pitch is unstable in cruise. No motor or propeller corrects that."""
    monkeypatch.setattr("ardumorph.predict.UPSET_CHECK", False)  # the margins only
    d = tomllib.loads((EXAMPLES / "wing45.toml").read_text(encoding="utf-8"))
    d["wing"]["airfoil"] = "NACA4412"
    with pytest.raises(TuneError, match="airfoil of a wing.*NACA 0012, NACA 1412 or NACA 23112"):
        predict(parse_spec(d), iters=2)


@pytest.mark.parametrize(("name", "failed", "named"), [
    ("NACA2412", "pitch at 18.0 m/s, minimum mass", True), ("NACA2412", "pitch at through the stall, between 8.5 m/s and 9.0 m/s, minimum mass", True),
    ("NACA2412", "pitch at hover, minimum mass", False), ("NACA2412", "yaw at 18.0 m/s, minimum mass", False),
    ("NACA23112", "pitch at 18.0 m/s, minimum mass", False), ("NACA0012", "pitch at 18.0 m/s, minimum mass", False)])
def test_the_airfoil_is_named_only_for_the_pitch_at_an_airspeed(name, failed, named):
    from ardumorph.predict import _camber

    assert _camber(parse_spec(plane(airfoil=name)), [failed]) is named


def test_a_wing_without_an_airfoil_does_not_change():
    alpha = np.radians(np.linspace(-180, 180, 721))
    a, b = aero.coefficients(alpha, 6.0, 0.03), aero.coefficients(alpha, 6.0, 0.03, None, 0.0, aero.STALL)
    assert np.array_equal(a[0], b[0]) and np.array_equal(a[1], b[1])
    wing = parse_spec(plane()).wings[0]
    assert (wing.zero_lift, wing.stall) == (0.0, aero.STALL)


@pytest.mark.parametrize(("name", "speed"), [("plane", 9.544141), ("tandem", 10.224659), ("wing45", 12.205582), ("quadplane", 10.219434)])
def test_the_stall_speed_of_a_wing_without_an_airfoil_does_not_change(name, speed):
    vehicle = analyze(parse_spec(tomllib.loads((EXAMPLES / f"{name}.toml").read_text(encoding="utf-8"))))
    assert aero.stall_speed(vehicle.spec, vehicle.max.mass) == pytest.approx(speed, abs=1e-5)


@pytest.mark.parametrize("aspect", [2.0, 6.0, 15.0])
@pytest.mark.parametrize("cl_max", [0.6, 0.8, 1.1, 1.4, 1.8])
def test_the_stall_angle_comes_from_the_attached_flow(cl_max, aspect):
    """The flat plate has a lift coefficient of 1.0 at 45 deg. The search took it for the largest lift, so a cl_max below 1.11 gave a stall at 0 deg."""
    stall = aero.stall_angle(aspect, 0.0, cl_max)
    assert math.radians(4.0) < stall <= math.radians(35.0)
    if stall < math.radians(34.0):
        wing = type("Wing", (), {"span": aspect, "area": aspect, "zero_lift": 0.0, "stall": stall})
        assert aero.wing_cl_max(wing) == pytest.approx(0.9 * cl_max, rel=0.02)


def test_a_cambered_tailsitter_flies_level_below_zero_angle_of_attack():
    from ardumorph import transition

    d = tomllib.loads((EXAMPLES / "wing45.toml").read_text(encoding="utf-8"))
    (d["wings"][0] if "wings" in d else d["wing"]).update(airfoil="NACA4412", cm0=0.0)
    vehicle = analyze(parse_spec(d))
    pitch = transition._cruise_trim_pitch(vehicle, 22.0)
    assert -5.0 < math.degrees(vehicle.spec.incidence + pitch) < -0.5


def test_a_named_airfoil_gives_the_xfoil_values_at_the_cruise_reynolds_number():
    """XFOIL at a Reynolds number of 200,000: zero lift at -4.2 deg, CL max 1.39, cm -0.105 (mad-calc-2: -4.17, 1.42, -0.105). A wing has 0.9 of the CL max of its
    airfoil and AR / (AR + 2) of its moment."""
    d = plane(airfoil="NACA4412")
    chord = d["wings"][0]["area_m2"] / d["wings"][0]["span_m"]
    d["aero"]["cruise_ms"] = 200_000 * 1.46e-5 / chord
    wing = parse_spec(d).wings[0]
    aspect = wing.span**2 / wing.area
    assert math.degrees(wing.zero_lift) == pytest.approx(-4.17, abs=0.05)
    cl, _ = aero.coefficients(np.radians(np.linspace(-10, 40, 2001)), aspect, 0.03, None, wing.zero_lift, wing.stall)
    assert cl.max() == pytest.approx(0.9 * 1.39, rel=0.02)
    assert wing.cm0 == pytest.approx(-0.105 * aspect / (aspect + 2), abs=0.002)
    assert aero.coefficients(np.array([wing.zero_lift]), aspect, 0.03, None, wing.zero_lift, wing.stall)[0] == pytest.approx(0.0, abs=1e-4)


def test_the_values_of_a_polar_give_the_same_wing_as_the_name():
    named = parse_spec(plane(airfoil="naca 4412")).wings[0]
    v, cl_max, _ = airfoil.at(airfoil.find("4412"), parse_spec(plane()).cruise * named.area / named.span / 1.46e-5)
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


@pytest.mark.parametrize(("fields", "message"), [({"airfoil": "NACA9999"}, "NACA 2412"), ({"airfoil": "Clark Y"}, "zero_lift_deg"), ({"cl_max": 0.2}, "cl_max"),
                                                 ({"zero_lift_deg": 30.0}, "zero_lift_deg"), ({"airfoil": 12}, "airfoil")])
def test_a_wrong_airfoil_gives_an_error_that_tells_what_to_do(fields, message):
    with pytest.raises(SpecError, match=message):
        parse_spec(copy.deepcopy(plane(**fields)))
