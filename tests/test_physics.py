"""Layer 1 checks against closed-form cases (paper Phase 1: error < 2 %)."""

import copy
import math
import tomllib
from pathlib import Path

import numpy as np
import pytest
from conftest import example

from ardumorph import physics
from ardumorph.physics import G, analyze, effectiveness, mass_properties
from ardumorph.spec import SpecError, load_spec, parse_spec

EXAMPLES = sorted(Path(__file__).parent.parent.glob("examples/*.toml"))


def layout(positions, spins, **frame):
    """A vehicle with point-mass rotors only, so inertia has a closed form."""
    d = dict(
        prop=dict(diameter_in=10, pitch_in=4.5, blades=2, mass_kg=0.01),
        motor=dict(kv=920, resistance_ohm=0.12, no_load_current_a=0.5, mass_kg=0.09, stator_diameter_mm=22),
        battery=dict(cells=4, mass_kg=0.4, position_m=[0, 0, 0], size_m=[1e-6] * 3),
        mass=dict(min_kg=0.4 + 0.1 * len(positions) + 0.2, max_kg=1.5, arm_kg=0.0, body_size_m=[1e-6] * 3,
                  payload_position_m=[0, 0, 0], payload_size_m=[1e-6] * 3),
        motors=[dict(position_m=list(p), spin=s) for p, s in zip(positions, spins)],
    )
    if frame:
        d["frame"] = frame
    return parse_spec(d)


def ring(n, radius, start_deg=0.0):
    ang = np.radians(start_deg + 360 / n * np.arange(n))
    return [(radius * math.cos(a), radius * math.sin(a), 0.0) for a in ang]


GEOMETRIES = {
    "quad_x": (ring(4, 0.25, 45), ["ccw", "cw", "ccw", "cw"]),
    "quad_plus": (ring(4, 0.25), ["cw", "ccw", "cw", "ccw"]),
    "hexa": (ring(6, 0.3, 30), ["cw", "ccw"] * 3),
    "octa": (ring(8, 0.4, 22.5), ["cw", "ccw"] * 4),
    "deadcat": ([(0.12, 0.2, 0), (-0.18, 0.15, 0), (-0.18, -0.15, 0), (0.12, -0.2, 0)], ["ccw", "cw", "ccw", "cw"]),
    "x8_coax": (ring(4, 0.3, 45) + [(x, y, 0.08) for x, y, _ in ring(4, 0.3, 45)],
                ["ccw", "cw", "ccw", "cw", "cw", "ccw", "cw", "ccw"]),
}


@pytest.mark.parametrize("name", GEOMETRIES)
def test_mixer_makes_pure_axis_moments(name):
    spec = layout(*GEOMETRIES[name])
    v = analyze(spec)
    b = effectiveness(spec, v.prop, v.min.cg, v.derate)
    wrench = b @ v.factors  # column j = moment and force from the factor pattern of axis j
    scale = np.abs(np.diag(wrench))
    off_diagonal = np.abs(wrench - np.diag(np.diag(wrench))) / scale[None, :]
    assert off_diagonal.max() < 0.02
    assert np.abs(v.factors[:, :3]).max() == pytest.approx(0.5)
    assert v.factors[:, 3].max() == pytest.approx(1.0)
    # hover thrust equals weight
    lift = b[3] @ v.prop.thrust(v.min.hover * v.factors[:, 3])
    assert lift == pytest.approx(v.min.mass * G, rel=0.02)


@pytest.mark.parametrize("name", ["quad_x", "quad_plus", "hexa", "octa"])
def test_inertia_of_point_mass_ring(name):
    positions, spins = GEOMETRIES[name]
    spec = layout(positions, spins)
    _, cg, inertia = mass_properties(spec, 0.0)
    n, r, m = len(positions), np.hypot(*positions[0][:2]), 0.1
    assert np.allclose(cg, 0, atol=1e-9)
    assert np.diag(inertia) == pytest.approx([n * m * r * r / 2, n * m * r * r / 2, n * m * r * r], rel=0.02)


def test_standard_frame_order_is_checked():
    positions, spins = GEOMETRIES["quad_x"]
    with pytest.raises(SpecError, match="does not match frame"):
        analyze(layout(positions, spins, **{"class": 1, "type": 1}))
    good = [(0.18, 0.18, 0), (-0.18, -0.18, 0), (0.18, -0.18, 0), (-0.18, 0.18, 0)]
    v = analyze(layout(good, ["ccw", "ccw", "cw", "cw"], **{"class": 1, "type": 1}))
    assert np.allclose(np.abs(v.factors[:, :3]), 0.5)


def test_payload_changes_mass_case():
    v = analyze(layout(*GEOMETRIES["quad_x"]))
    assert v.max.hover > v.min.hover
    assert v.max.twr < v.min.twr


def test_measured_thrust_calibrates_model():
    d = copy.deepcopy(GEOMETRIES["quad_x"])
    spec = layout(*d)
    spec.thrust_max = 9.0
    from ardumorph.physics import propulsion
    prop = propulsion(spec)
    assert prop.k_t * prop.omega(1.0) ** 2 == pytest.approx(9.0, rel=1e-3)


def test_vehicle_that_cannot_hover_is_rejected():
    spec = layout(*GEOMETRIES["quad_x"])
    spec.mass_max = 30.0
    with pytest.raises(SpecError, match="cannot lift"):
        analyze(spec)


@pytest.mark.parametrize("path", EXAMPLES, ids=lambda p: p.stem)
def test_examples_load(path):
    v = analyze(load_spec(path))
    if v.spec.rotors and v.spec.mass_max > v.spec.mass_min:
        assert 0 < v.min.hover < v.max.hover
    else:
        assert 0 < v.min.hover <= v.max.hover
    assert np.all(v.min.invariants > 0)


def test_measured_inertia():
    spec = load_spec(EXAMPLES[0])
    mass, cg, model = mass_properties(spec, 0.0)
    payload = spec.mass_max - spec.mass_min
    full = mass_properties(spec, payload)[2]
    spec.inertia = np.diag(model).copy()  # the modelled values change nothing
    np.testing.assert_allclose(mass_properties(spec, payload)[2], full, rtol=1e-9, atol=1e-12)
    spec.inertia = np.diag(model) * 1.2
    np.testing.assert_allclose(np.diag(mass_properties(spec, 0.0)[2]), np.diag(model) * 1.2)
    # the payload adds the same inertia
    np.testing.assert_allclose(mass_properties(spec, payload)[2] - full, model * 0.2, atol=1e-12)

    spec.inertia = np.diag(model) * 1000  # wrong unit
    with pytest.raises(SpecError, match="times the model value"):
        mass_properties(spec, 0.0)
    d = tomllib.loads(EXAMPLES[0].read_text(encoding="utf8"))
    d["mass"]["inertia_kgm2"] = (np.diag(model) * 1.2).tolist()
    np.testing.assert_allclose(np.diag(mass_properties(parse_spec(d), 0.0)[2]), np.diag(model) * 1.2)


def test_short_spec_and_extreme_rpm_bounds():
    from ardumorph import export, params

    # Partial motor spec: resistance given, mass omitted -> uses stator_height_mm when given, clear error when omitted
    base = {
        "frame": {"class": 1, "type": 1, "size_m": 0.5}, "mass": {"min_kg": 1.1, "max_kg": 1.5},
        "motor": {"kv": 920, "stator_diameter_mm": 22, "resistance_ohm": 0.12},
        "prop": {"diameter_in": 10, "pitch_in": 4.5}, "battery": {"cells": 4},
    }
    with pytest.raises(SpecError, match="stator_height_mm"):
        parse_spec(base)
    with_height = copy.deepcopy(base)
    with_height["motor"]["stator_height_mm"] = 16
    assert analyze(parse_spec(with_height)).min.hover > 0

    # Short spec with a heavy wing leaves positive body mass when estimating battery mass
    winged = copy.deepcopy(with_height)
    winged["mass"] = {"min_kg": 1.2, "max_kg": 1.5}
    winged["wing"] = {"span_m": 1.2, "area_m2": 0.24, "incidence_deg": 45, "position_m": [-0.03, 0, -0.03], "mass_kg": 0.45, "cruise_ms": 18}
    assert analyze(parse_spec(winged)).min.hover > 0

    # Zero arm length and zero full-throttle rotor speed give SpecError (not ZeroDivisionError)
    centred = copy.deepcopy(with_height)
    del centred["frame"]
    centred["motors"] = [{"position_m": [0, 0, z], "spin": s} for z, s in [(0, "ccw"), (0.05, "cw"), (0.1, "ccw"), (0.15, "cw")]]
    with pytest.raises(SpecError, match="centre"):
        parse_spec(centred)
    stalled = copy.deepcopy(with_height)
    stalled["motor"] |= {"resistance_ohm": 50.0, "no_load_current_a": 10.0}
    with pytest.raises(SpecError, match="battery voltage"):
        analyze(parse_spec(stalled))

    # High-RPM micro (>512 Hz) and slow heavy lifter (<10 Hz) clamp filter params inside firmware limits
    micro = {
        "frame": {"class": 1, "type": 1, "size_m": 0.08}, "mass": {"min_kg": 0.085, "max_kg": 0.095},
        "motor": {"kv": 16000, "stator_diameter_mm": 11, "stator_height_mm": 3},
        "prop": {"diameter_in": 1.6, "pitch_in": 1.2, "blades": 3}, "battery": {"cells": 3},
    }
    giant = {
        "frame": {"class": 3, "type": 1, "size_m": 3.5}, "mass": {"min_kg": 45.0, "max_kg": 65.0},
        "motor": {"kv": 30, "stator_diameter_mm": 140, "stator_height_mm": 20},
        "prop": {"diameter_in": 70.0, "pitch_in": 22.0, "blades": 2}, "battery": {"cells": 14},
    }
    for d in (micro, giant):
        v = analyze(parse_spec(d))
        params.check(export.fixed(v))
        assert 20 <= v.gyro_filter_hz <= 256


def test_a_plane_without_a_fin_gets_a_yaw_stability_warning():
    """A swept wing alone has no yaw stability in the model. SITL (the flying_wing example before its winglets): with the CG 11 mm to
    one side, the wing flew sideways, lost speed and stalled."""
    warned = lambda d: any(w.startswith("Yaw stability") for w in physics.warnings(analyze(parse_spec(d))))
    for name in ("flying_wing", "plane", "quadplane", "tiltrotor", "tricopter_tiltrotor"):
        assert not warned(example(name)), name
    d = example("flying_wing")
    d["wings"] = d["wings"][:1]
    assert warned(d)


@pytest.mark.parametrize("dihedral", [0.0, 6.0])
def test_a_swept_wing_has_its_mass_where_the_aero_model_has_its_strips(dihedral):
    """The aero model moves each strip aft by |y| tan(sweep). Before, the mass model kept the whole wing at the root: the
    flying wing CG was 38 mm too far forward, more than its static margin."""
    from ardumorph import aero

    d = example("flying_wing")
    d["wings"][0]["dihedral_deg"] = dihedral
    s = parse_spec(copy.deepcopy(d))
    d["wings"][0]["sweep_deg"] = 0.0
    flat = parse_spec(d)
    (m, cg, inertia), (_, cg0, inertia0) = mass_properties(s, 0.0), mass_properties(flat, 0.0)
    w = s.wings[0]
    strips, flat_strips = aero.wing_geom(w)[4], aero.wing_geom(flat.wings[0])[4]
    assert cg - cg0 == pytest.approx(w.mass / m * (strips.mean(axis=0) - flat_strips.mean(axis=0)), abs=1e-6)
    # the inertia change is that of the wing as point masses at its strips, and of the rest of the vehicle about the new CG
    point = lambda mass, r: mass * (r @ r * np.eye(3) - np.outer(r, r))
    rest = (m * cg0 - w.mass * flat_strips.mean(axis=0)) / (m - w.mass)  # the CG of the rest, the same in both
    change = (sum(point(w.mass / len(strips), p - cg) for p in strips) + point(m - w.mass, rest - cg)
              - sum(point(w.mass / len(strips), p - cg0) for p in flat_strips) - point(m - w.mass, rest - cg0))
    spread = w.mass * (0.5 * w.span) ** 2 / 12 * (1 + math.tan(w.sweep) ** 2)  # 6 strips on a half miss 3 % of it
    assert np.diag(inertia - inertia0) == pytest.approx(np.diag(change), abs=0.05 * spread)


def test_a_centered_wing_with_dihedral_is_symmetric_in_the_inertia():
    """Both tips of a centered wing with dihedral go up (two mirrored halves): no roll-yaw or roll-pitch product of inertia."""
    d = example("plane")
    flat = mass_properties(parse_spec(copy.deepcopy(d)), 0.0)[2]
    d["wings"][0]["dihedral_deg"] = 8.0
    _, _, j = mass_properties(parse_spec(d), 0.0)
    assert abs(j[0, 1]) < 1e-9 and abs(j[1, 2]) < 1e-9
    assert abs(j[0, 2] - flat[0, 2]) < 0.05 * abs(j).max()


def test_battery_sag_and_the_empty_pack_lower_the_thrust():
    """Full-throttle thrust falls with the internal resistance; at the empty pack (cell_v_min under the hover load) it falls
    about with the square of the voltage. The hover duty rises."""
    from ardumorph.physics import battery_resistance, pack_ends

    d = example("quad10")
    v = analyze(parse_spec(copy.deepcopy(d)))
    e = pack_ends(v, v.min)
    assert e.twr_empty < e.twr_full < v.min.twr and e.hover_duty_empty > e.hover_duty_full
    ratio = d["battery"].get("cell_v_min", 3.3) / d["battery"].get("cell_v_max", 4.2)
    assert e.twr_empty / e.twr_full == pytest.approx(ratio**2, rel=0.2)
    d["battery"]["resistance_mohm"] = 4 * 1e3 * battery_resistance(v.spec)
    stiff = pack_ends(analyze(parse_spec(d)), v.min)
    assert stiff.twr_full < e.twr_full


def test_hover_current_and_flight_time_follow_momentum_theory():
    """The hover power at the battery is above the ideal induced power (momentum theory) with a figure of merit at the battery of 0.3 to 0.6.
    A 1.1 kg 450-size quad on a 4S 5 Ah pack hovers about 18 to 30 min. More mass or a smaller pack gives less time."""
    from ardumorph.physics import RHO, battery_capacity, hover_minutes, pack_ends

    d = example("quad10")
    d["battery"]["capacity_mah"] = 5000
    v = analyze(parse_spec(copy.deepcopy(d)))
    assert battery_capacity(v.spec) == pytest.approx(5.0)
    e = pack_ends(v, v.min)
    n, area = len(v.spec.rotors), math.pi * (v.spec.prop_diameter / 2) ** 2
    ideal = n * (v.min.mass * G / n) ** 1.5 / math.sqrt(2 * RHO * area)
    power = e.hover_current_full * v.spec.cells * v.spec.cell_v_max
    assert 0.3 < ideal / power < 0.6  # propeller figure of merit 0.5 to 0.75 times motor and ESC efficiency 0.6 to 0.85
    assert e.hover_current_empty > e.hover_current_full  # the same power at a lower voltage
    assert e.full_current > 3 * e.hover_current_full and e.motor_current_max > e.full_current / n
    assert 18 < hover_minutes(v, v.min) < 30
    assert hover_minutes(v, v.max) < hover_minutes(v, v.min)
    d["battery"]["capacity_mah"] = 2500
    assert hover_minutes(analyze(parse_spec(d)), v.min) == pytest.approx(hover_minutes(v, v.min) / 2, rel=0.01)
    del d["battery"]["capacity_mah"]
    assert 3.0 < battery_capacity(analyze(parse_spec(d)).spec) < 7.0  # estimate from the pack mass (0.47 kg)


def test_the_hover_motor_heat_is_the_input_power_less_the_shaft_power():
    """Motor heat = I^2 R + I0 x back-EMF. Before, the no-load loss used the terminal voltage (back-EMF + I R), so I0 I R
    counted twice: quad10 showed 11.3 W in place of 10.5 W."""
    import numpy as np

    from ardumorph import physics

    v = physics.analyze(load_spec(Path(__file__).parent.parent / "examples" / "quad10.toml"))
    pr, n, e = v.prop, len(v.spec.rotors), physics.pack_ends(v, v.min)
    i = e.hover_current_full / (n * e.hover_duty_full)  # the motor current of each of the four equal motors
    w = np.sqrt(v.min.mass * physics.G / (n * pr.k_t))  # the rotor speed that holds the weight
    assert e.hover_loss == pytest.approx(i * i * pr.resistance + pr.no_load_current * w / pr.kv, rel=0.01)


def test_battery_chemistry_sets_the_cell_voltages_and_the_estimates():
    """A Li-ion pack of the same mass as a LiPo has several times the internal resistance and lands at a lower cell voltage,
    so the empty pack gives less thrust. Values given in the spec win over the chemistry preset."""
    from ardumorph import physics

    lipo = analyze(parse_spec(example("quad10")))
    d = example("quad10")
    for k in ("cell_v_max", "cell_v_min", "resistance_mohm", "capacity_mah"):
        d["battery"].pop(k, None)
    d["battery"]["chemistry"] = "liion"
    ion = analyze(parse_spec(d))
    assert (ion.spec.cell_v_max, ion.spec.cell_v_min) == (4.2, 2.8)
    assert 3 < physics.battery_resistance(ion.spec) / physics.battery_resistance(lipo.spec) < 5
    assert physics.battery_capacity(ion.spec) > 1.4 * physics.battery_capacity(lipo.spec)
    assert physics.pack_ends(ion, ion.max).twr_empty < physics.pack_ends(lipo, lipo.max).twr_empty
    d["battery"] |= {"chemistry": "lifepo4", "cell_v_min": 3.0}
    s = parse_spec(d)
    assert (s.cell_v_max, s.cell_v_min, s.battery_chemistry) == (3.4, 3.0, "lifepo4")  # the rested full cell, not the charge cutoff
    for bad in ("nimh", ["lipo"], 1):
        d["battery"]["chemistry"] = bad
        with pytest.raises(SpecError, match="battery.chemistry"):
            parse_spec(d)


def test_a_pack_that_cannot_carry_the_hover_current_is_warned():
    """battery.c_rating times the capacity is the continuous current of the pack. A hover above it overheats the pack."""
    from ardumorph import physics

    d = example("quad10")
    d["battery"] |= {"capacity_mah": 5000, "c_rating": 30}
    v = analyze(parse_spec(d))
    assert not any("continuous" in w for w in physics.warnings(v))
    hover = physics.pack_ends(v, v.max).hover_current_empty
    d["battery"]["c_rating"] = 0.8 * hover / 5.0
    assert any("continuous" in w for w in physics.warnings(analyze(parse_spec(d))))


def test_a_high_battery_resistance_gives_a_smooth_thrust_curve():
    """The voltage under load is the root of v = v_open - R I(v). A damped fixed point iteration 2-cycles at a high R."""
    from ardumorph import physics

    drops, last = [], None
    for mohm in range(400, 701, 50):
        d = example("quad5")
        d["battery"]["resistance_mohm"] = mohm
        v = analyze(parse_spec(d))
        twr = physics.pack_ends(v, v.min).twr_full
        if last is not None:
            drops.append(last - twr)
        last = twr
    assert all(x > 0 for x in drops) and all(a >= b for a, b in zip(drops, drops[1:]))  # falls, and flattens


def _vtail_halves(sweep):
    d = example("plane")
    tail = d["wings"][1]
    d["wings"][1:] = [dict(tail, position_m=[-0.68, y, -0.05], dihedral_deg=dh, sweep_deg=sweep, span_m=0.4, area_m2=0.06)
                      for y, dh in ((0.15, 35.0), (-0.15, -35.0))]
    d["surfaces"] = [s for s in d["surfaces"] if s["wing"] == 0]
    return d


@pytest.mark.parametrize("make", [lambda sw: (lambda d: (d["wings"][2].update(sweep_deg=sw), d)[1])(example("plane")), _vtail_halves],
                         ids=["vertical_fin", "vtail_halves"])
def test_a_swept_fin_or_offset_panel_leans_aft_from_root_to_tip_not_into_a_chevron(make):
    """Only a centered wing is two mirrored halves. A fin or an offset panel is one piece: its tip goes aft, its root forward,
    and its middle stays at position_m. Before, both ends went aft and the CG of the panel moved aft with the sweep."""
    from ardumorph import aero

    swept, flat = parse_spec(make(30.0)), parse_spec(make(0.0))
    for w, w0 in zip(swept.wings, flat.wings):
        if w.sweep == 0.0:
            continue
        pts = aero.span_points(w, np.array([-0.5, 0.0, 0.5])) - aero.span_points(w0, np.array([-0.5, 0.0, 0.5]))
        aft = pts @ -aero.wing_geom(w)[0]
        assert aft[1] == pytest.approx(0.0, abs=1e-9)  # the middle stays
        assert aft[0] * aft[2] < 0  # one end aft, the other forward: not a chevron
    (_, cg, _), (_, cg0, _) = mass_properties(swept, 0.0), mass_properties(flat, 0.0)
    assert cg == pytest.approx(cg0, abs=1e-9)


def test_the_avionics_power_shortens_the_hover_and_not_the_tune():
    """A companion computer or a camera on the flight battery: P / V on top of the current of the motors."""
    from ardumorph.physics import hover_minutes, pack_ends

    d = example("quad10")
    more = copy.deepcopy(d)
    more["battery"]["avionics_w"] = 30.0
    v0, v1 = analyze(parse_spec(d)), analyze(parse_spec(more))
    e0, e1 = pack_ends(v0, v0.min), pack_ends(v1, v1.min)
    empty = v0.spec.cells * v0.spec.cell_v_min
    assert e1.hover_current_empty - e0.hover_current_empty == pytest.approx(30.0 / empty, rel=1e-3)
    assert 30.0 / (v0.spec.cells * v0.spec.cell_v_max) <= e1.hover_current_full - e0.hover_current_full < 30.0 / empty
    assert hover_minutes(v1, v1.min) < 0.85 * hover_minutes(v0, v0.min)
    assert np.array_equal(v0.min.ka, v1.min.ka) and v0.min.hover == v1.min.hover
    more["battery"]["avionics_w"] = -1.0
    with pytest.raises(SpecError, match="battery.avionics_w"):
        parse_spec(more)


def test_the_esc_must_carry_the_current_of_its_motor():
    """The largest motor current at full throttle against the continuous rating of one ESC."""
    from ardumorph.physics import pack_ends, warnings

    d = example("quad10")
    v = analyze(parse_spec(d))
    current = pack_ends(v, v.max).motor_current_max
    esc = lambda rating: [w for w in warnings(analyze(parse_spec({**d, "esc": {"current_a": rating}}))) if "ESC" in w]
    assert esc(1.05 * current) == []
    assert f"{current:.0f} A" in esc(0.9 * current)[0]


def test_the_site_changes_the_figures_and_not_the_tune():
    """Thin air: less thrust, more current in hover. The firmware divides the thrust demand by the density ratio, so the
    tune stays that of sea level. The rotor turns faster in thin air, so a part of the loop gain is left: the warning gives it."""
    from ardumorph import app, export
    from ardumorph.physics import at_site, site_loop_gain

    d = example("quad10")
    high = {**d, "site": {"altitude_m": 2500, "temperature_c": 30}}
    base, spec = parse_spec(d), parse_spec(high)
    assert spec.site_density == pytest.approx(0.7371 * 288.15 / 303.15, abs=1e-3)  # the ISA pressure ratio at 2500 m
    v0, v1 = analyze(base), analyze(spec)
    assert v1.max.hover == v0.max.hover and np.array_equal(v1.max.ka, v0.max.ka) and v1.gyro_filter_hz == v0.gyro_filter_hz
    site = at_site(v1)
    assert spec.site_density < site.max.twr / v0.max.twr < 0.9
    assert at_site(v0) is v0 and at_site(site) is site and np.all(site_loop_gain(v0) == 1.0)
    assert np.all((site_loop_gain(v1) > 1.05) & (site_loop_gain(v1) < 1.3))
    assert site_loop_gain(v1) == pytest.approx(site.min.ka / v0.min.ka / spec.site_correction, rel=0.02)
    assert any("Air density" in w for w in app.check(high)["warnings"]) and not any("Air density" in w for w in app.check(d)["warnings"])
    with pytest.raises(SpecError, match="in the air at 6000 m and 60 °C: the vehicle cannot lift"):
        app.check({**d, "mass": {**d["mass"], "max_kg": 1.35 * d["mass"]["max_kg"]}, "site": {"altitude_m": 6000, "temperature_c": 60}})

    low, up = ({f["label"]: float(f["value"].split("–")[0].rstrip(" minAWms/°")) for f in app.check(x)["figures"]} for x in (d, high))
    assert up["Hover time"] < 0.95 * low["Hover time"] and up["Hover current"] > 1.05 * low["Hover current"]
    assert up["Lean limit, empty pack"] < low["Lean limit, empty pack"]
    assert app.check(high)["thrust_to_weight"][1] == pytest.approx(site.max.twr)
    text = "\n".join(export._report_model(v1))
    assert "2500 m" in text and "30 °C" in text and f"{site.max.twr:.2f}" in text
    gains = "/".join(f"{20 * np.log10(g):+.1f}" for g in site_loop_gain(v1))
    assert f"the loop gain at the site is {gains} dB (roll/pitch/yaw)" in text and text.count("The values of this section") == 1


def test_the_hover_throttle_limit_is_that_of_the_firmware_before_its_density_correction():
    """MOT_THST_HOVER learns get_throttle(), and the motors get it divided by the density ratio. x8_coax at 1500 m: 0.73 at the motors,
    0.63 in the parameter. Before, the site made this vehicle an error, and the tune of sea level had no report."""
    from ardumorph import app, export
    from ardumorph.physics import at_site

    d = {**example("x8_coax"), "site": {"altitude_m": 1500}}
    v = analyze(parse_spec(d))
    case = at_site(v).max
    assert case.hover > 0.6875 > case.learned_hover == pytest.approx(case.hover * v.spec.site_correction)
    assert app.check(d)["hover"][1] == pytest.approx(case.learned_hover)
    assert export.lean_limit(case) == pytest.approx(np.degrees(np.arccos(case.learned_hover / 0.8)))
    assert v.max.learned_hover == v.max.hover  # the model of the tuner is at sea level


@pytest.mark.parametrize("site, ratio", [
    ({"altitude_m": 0, "temperature_c": -50}, 1.0),  # boards with double precision use the altitude only
    ({"altitude_m": 1500, "temperature_c": -35}, 0.8637),
    ({"altitude_m": 3000, "temperature_c": 25}, 0.7156),  # the other boards: the pressure and the ground temperature less 6.5 deg C per 1000 m
])
def test_the_density_ratio_of_the_firmware_is_not_the_true_one(site, ratio):
    """AP_Baro::_get_EAS2TAS: get_EAS2TAS_extended (most H7 boards) or get_EAS2TAS_simple. The smaller ratio gives the larger loop gain."""
    from ardumorph.physics import site_loop_gain, warnings

    v = analyze(parse_spec({**example("quad10"), "site": site}))
    assert v.spec.site_correction == pytest.approx(ratio, abs=2e-3)
    if site.get("temperature_c") < 0:  # dense air that the firmware does not see
        assert np.all(site_loop_gain(v) > 1.1) and any("Air density" in w for w in warnings(v))


def test_the_top_speed_is_for_one_density():
    """Before, the thrust was that of the site and the drag that of sea level."""
    from ardumorph import aero
    from ardumorph.physics import at_site

    v = analyze(parse_spec({**example("wing45"), "site": {"altitude_m": 3000, "temperature_c": 25}}))
    assert aero.max_level_speed(at_site(v)) == pytest.approx(aero.max_level_speed(v))


def test_the_density_correction_has_the_limits_of_the_firmware():
    """constrain_float(air_density_ratio, 0.5, 1.25): in denser air than that, a part of the extra thrust stays in the loop."""
    from ardumorph.physics import at_site, site_loop_gain

    v = analyze(parse_spec({**example("quad10"), "site": {"altitude_m": -400, "temperature_c": -50}}))
    assert v.spec.site_density > 1.3
    assert v.spec.site_correction == pytest.approx(1.039, abs=2e-3)
    assert site_loop_gain(v) == pytest.approx(at_site(v).max.ka / v.max.ka / 1.039, rel=0.02)
    assert parse_spec({**example("quad10"), "site": {"altitude_m": 6000, "temperature_c": 60}}).site_correction == 0.5


@pytest.mark.parametrize("name, plain", [("tricopter", []), ("coax", []), ("bicopter", [1, 2]), ("bicopter_tiltrotor", [1, 2]), ("tiltrotor", [2])])
def test_the_firmware_does_not_correct_a_tilt_command(name, plain):
    """AP_MotorsTailsitter::output_armed_stabilizing and Tiltrotor::vectoring send pitch and yaw to the tilt servos as they are; the lift
    of the hover is the same in thin air, so that loop gain stays. AP_MotorsTri corrects its yaw servo, AP_MotorsCoax its vanes."""
    from ardumorph.physics import site_loop_gain, warnings

    v = analyze(parse_spec({**example(name), "site": {"altitude_m": 2000}}))
    gain = site_loop_gain(v)
    for axis in range(3):
        assert gain[axis] == pytest.approx(1.0, abs=0.01) if axis in plain else gain[axis] > 1.05
    if name == "tricopter":
        text = next(w for w in warnings(v) if "Air density" in w)
        assert "yaw +1.7 dB (x 0.82)" in text and "roll" not in text


def test_the_standard_atmosphere_of_the_site():
    """ISA density ratios of published tables; the temperature of the site replaces that of the standard."""
    ratio = lambda **site: parse_spec({**example("quad10"), "site": site}).site_density
    assert ratio(altitude_m=0) == pytest.approx(1.0, abs=1e-6)
    assert ratio(altitude_m=1000) == pytest.approx(0.9075, abs=1e-3)
    assert ratio(altitude_m=3000) == pytest.approx(0.7423, abs=1e-3)
    assert ratio(temperature_c=35) == pytest.approx(288.15 / 308.15, abs=1e-4)
    with pytest.raises(SpecError, match="site.altitude_m"):
        ratio(altitude_m=9000)
    with pytest.raises(SpecError, match="rotors"):
        parse_spec({**example("heli500"), "site": {"altitude_m": 1000}})


@pytest.mark.parametrize("arm", [[177, 177, 0], [17.7, 17.7, 0], [6.97, 6.97, 0]])
def test_arms_in_millimetres_or_inches_get_a_question_about_the_unit(arm):
    """Before: a list of 18 margins and the advice to take a smaller payload."""
    d = example("quad10")
    for m, (x, y) in zip(d["motors"], ((1, 1), (-1, -1), (1, -1), (-1, 1))):
        m["position_m"] = [x * arm[0], y * arm[1], 0]
    with pytest.raises(SpecError, match=r"motors\[0\].position_m.*Is the value in metres"):
        parse_spec(d)
    d["frame"]["size_m"] = 500
    del d["motors"]
    with pytest.raises(SpecError, match="frame.size_m.*Is the value in metres"):
        parse_spec(d)


@pytest.mark.parametrize("change", [
    {"mass": {"min_kg": 1.1, "max_kg": 60}}, {"mass": {"min_kg": 0.3, "max_kg": 0.4}}, {"mass": {"min_kg": 0.55, "max_kg": 0.6}}, {"mass": {"min_kg": 1.1, "max_kg": 4.2}},
    {"mass": {"min_kg": 1.1, "max_kg": 2.1, "inertia_kgm2": [1.0, 1.0, 1.0]}}, {"frame": {"class": 2, "type": 1}, "motors": [{"position_m": [x, y, 0], "spin": "cw"} for x in (0.2, -0.2) for y in (0.2, -0.2)]},
    {"motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16, "resistance_ohm": 90.0, "no_load_current_a": 1.0}},
    {"frame": None, "motors": [{"position_m": [x, 0, 0], "spin": s} for x, s in ((0.2, "cw"), (0.1, "ccw"), (-0.1, "cw"), (-0.2, "ccw"))]},
], ids=["cannot lift", "battery heavier", "parts heavier", "hover throttle", "inertia", "motor count", "resistance", "layout"])
def test_a_refusal_tells_what_to_do_next(change):
    d = {k: v for k, v in (example("quad10") | change).items() if v is not None}
    with pytest.raises(SpecError, match=r"\. (Use|Check|Give|Correct) "):
        analyze(parse_spec(d))


def test_one_small_motor_on_a_long_arm_is_not_a_wrong_unit():
    d = example("quad10")
    del d["frame"]
    d["motors"].append({"position_m": [-0.55, 0, 0], "spin": "cw", "diameter_in": 2, "pitch_in": 1})
    parse_spec(d)


def test_a_tiny_battery_and_a_tiny_stator_get_a_warning():
    v = analyze(parse_spec(example("quad10")))
    assert not [w for w in physics.warnings(v) if "short flight" in w or "stator" in w]
    d = example("quad10")
    d["battery"]["mass_kg"] = 0.047  # 470 g
    d["motor"]["stator_diameter_mm"] = 2.2  # 22 mm
    text = " ".join(physics.warnings(analyze(parse_spec(d))))
    assert "Very short flight" in text and "47 g" in text and "2.2 mm does not fit a propeller of 10 in" in text


def test_a_weight_in_grams_gets_a_hint_about_the_unit():
    d = example("quad10")
    d["mass"].update(min_kg=1100, max_kg=2100)
    with pytest.raises(SpecError, match=r"cannot lift 1100.00 kg.*Is the weight in kilograms\?"):
        analyze(parse_spec(d))
    d["mass"].update(min_kg=5.0, max_kg=6.0)
    with pytest.raises(SpecError, match=r"cannot lift 5.00 kg \(mass.min_kg\): maximum thrust is [0-9.]+ kg\. Use less weight"):
        analyze(parse_spec(d))


FAST = {"name": "fast_quad", "frame": {"class": 1, "type": 1, "size_m": 0.24}, "mass": {"min_kg": 2.2, "max_kg": 2.2, "body_size_m": [0.08, 0.08, 0.45]},
        "battery": {"cells": 14, "mass_kg": 0.95, "size_m": [0.05, 0.045, 0.25]},
        "motor": {"kv": 1300, "mass_kg": 0.11, "stator_diameter_mm": 28, "stator_height_mm": 15}}  # a speed quad


@pytest.mark.parametrize("kv, thrust", [(875, 48.1), (400, 14.8)])
def test_a_steep_propeller_flies_with_its_measured_thrust(kv, thrust):
    """thrust: that of the static C_T 0.1493 and C_P 0.1694 of the APC 7x15E (APC table, 10,000 rpm) on this motor and pack.
    Before, a pitch above the diameter was refused, and the thrust was 0.45 to 0.49 times the model value: also refused."""
    d = FAST | {"motor": FAST["motor"] | {"kv": kv}, "prop": {"diameter_in": 7, "pitch_in": 15, "thrust_max_n": thrust}}
    spec = parse_spec(d)
    p = physics.propulsion(spec)
    assert float(p.k_t * p.omega(1.0) ** 2) == pytest.approx(thrust)
    model = physics.propulsion(physics.replace(spec, thrust_max=None))
    assert float(model.k_t * model.omega(1.0) ** 2) == pytest.approx(thrust, rel=0.06)
    analyze(spec)


def test_the_propeller_model_has_no_step_where_the_pitch_is_the_diameter():
    p, q = (physics.propulsion(parse_spec(FAST | {"prop": {"diameter_in": 7, "pitch_in": 7 * x, "thrust_max_n": 150.0}})) for x in (1.0, 1.0001))
    assert q.k_t == pytest.approx(p.k_t, rel=1e-3) and q.k_q == pytest.approx(p.k_q, rel=1e-3)


def test_more_pitch_gives_more_level_speed():
    from ardumorph import export

    speeds = []
    for pitch in (7, 11, 15):
        v = analyze(parse_spec(FAST | {"motor": FAST["motor"] | {"kv": 400}, "prop": {"diameter_in": 7, "pitch_in": pitch, "thrust_max_n": 14.8}}))
        speeds.append(export.level_speed(v, v.max, 89.0))
    assert speeds == sorted(speeds) and speeds[-1] < 100


def test_a_steep_propeller_needs_its_measured_thrust():
    d = example("quad10")
    d["prop"] = {"diameter_in": 7, "pitch_in": 15}
    with pytest.raises(SpecError, match=r"prop\.pitch_in / prop\.diameter_in = 2\.14.*prop\.thrust_max_n"):
        parse_spec(d)
    d["prop"] = {"diameter_in": 7, "pitch_in": 25, "thrust_max_n": 5.0}
    with pytest.raises(SpecError, match="outside the model range 0.25 to 3.5"):
        parse_spec(d)
    d = FAST | {"motor": FAST["motor"] | {"kv": 400}, "prop": {"diameter_in": 7, "pitch_in": 7}, "motors": [{"index": 2, "pitch_in": 15}]}
    with pytest.raises(SpecError, match=r"motors\[1\]\.pitch_in.*motors\[1\]\.thrust_max_n"):
        analyze(parse_spec(d))
    d["motors"][0]["thrust_max_n"] = 14.8
    analyze(parse_spec(d))
