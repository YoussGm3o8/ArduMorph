"""The functions of the ArduMorph app (ardumorph/app.py): JSON in and out, and errors with the names of the app."""

import json
import re
import subprocess
import sys
from pathlib import Path

import pytest
from conftest import example

from ardumorph import app, spec, tune

SHORT = {"frame": {"class": 1, "type": 1, "size_m": 0.5}, "mass": {"min_kg": 1.1, "max_kg": 2.1},
         "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 4.5}, "battery": {"cells": 4}}


def call(name, *args):
    return json.loads(app.call(name, json.dumps(args)))


def test_check_of_the_short_specification():
    r = call("check", SHORT)["result"]
    assert [m["spin"] for m in r["motors"]] == ["ccw", "ccw", "cw", "cw"]  # ArduPilot quad X order
    assert 0.1 < r["hover"][0] < r["hover"][1] < 0.6 and not r["lua_mixer"]


def test_a_missing_value_has_its_name_in_the_app():
    d = json.loads(json.dumps(SHORT))
    del d["motor"]["stator_height_mm"]
    assert call("check", d) == {"error": "Enter the stator height", "fields": ["motor.stator_height_mm"]}



def test_an_empty_helicopter_rotor_asks_for_its_values():
    """The app sends an empty [heli] table when the user picks the helicopter frame. Before, this gave KeyError: 'rotor_diameter_m'."""
    d = {"name": "h", "frame": {"class": 6, "type": 0}, "mass": {"min_kg": 1.1, "max_kg": 2.1}, "heli": {}}
    error = call("check", d)["error"]
    assert error.startswith("Enter the") and "diameter" in error.lower()


def test_the_specification_file_round_trip():
    d = example("quad10")
    assert call("read", call("write", d)["result"])["result"] == d


def test_the_first_flight_tune_meets_the_limits():
    r = app.tune(SHORT, True, iters=30)
    assert set(r["files"]) == {"ardumorph.param", "ardumorph.lua", "report.md"}
    assert min(r["phase_margin"]) >= tune.PM_LIMIT and min(r["gain_margin"]) >= tune.GM_LIMIT
    assert r["limits"] == [tune.PM_LIMIT, tune.GM_LIMIT]  # the app shows the floor of the profile


def test_the_desktop_app_protocol():
    out = subprocess.run([sys.executable, "-m", "ardumorph.app", "check"], input=json.dumps([SHORT]), capture_output=True, text=True,
                         cwd=Path(__file__).parent.parent, check=True)
    assert json.loads(out.stdout)["result"]["motors"]


def test_an_inertia_in_the_wrong_unit_is_an_error_with_its_name_in_the_app():
    d = json.loads(json.dumps(SHORT))
    d["mass"]["inertia_kgm2"] = [12540, 13245, 24842]  # kg mm², not kg m²
    assert call("check", d)["error"].startswith("The inertia is 1e+06")


def test_a_custom_layout_uses_the_scripting_mixer_and_estimates_show():
    d = json.loads(json.dumps(SHORT))
    del d["frame"]
    d["motors"] = [{"position_m": [x, y, 0], "spin": s} for x, y, s in [(0.2, 0.2, "ccw"), (-0.2, -0.2, "ccw"), (0.2, -0.2, "cw"), (-0.2, 0.2, "cw")]]
    r = call("check", d)["result"]
    assert r["lua_mixer"] and len(r["motors"]) == 4
    assert 0.005 < r["estimated"]["prop.mass_kg"] < 0.05 and 0.02 < r["estimated"]["motor.mass_kg"] < 0.2


def test_a_wing_does_not_need_torch():
    d = example("wing45")
    assert call("check", d)["result"]["wing"]


def test_a_tandem_round_trips_and_a_wing_error_names_the_wing():
    d = example("tandem")
    assert call("read", call("write", d)["result"])["result"] == d
    assert call("check", d)["result"]["wing"]
    d["wings"][1]["span_m"] = 0
    assert call("check", d) == {"error": "The wing span (wing 2) must be > 0, got 0.0", "fields": ["wings[1].span_m"]}


@pytest.mark.parametrize("change,fields", [
    ({"prop.diameter_in": 0}, ["prop.diameter_in"]), ({"mass.max_kg": 0.1}, ["mass.max_kg", "mass.min_kg"]), ({"battery.cells": 40}, ["battery.cells"]),
    ({"prop.pitch_in": 45}, ["prop.diameter_in", "prop.pitch_in"]), ({"mass.min_kg": 1100, "mass.max_kg": 2100}, ["mass.min_kg"]),
    ({"mass.max_kg": 20}, ["mass.max_kg"]), ({"prop.blades": 0}, ["prop.blades"]), ({"motor.kv": 92000}, ["motor.kv"]), ({"battery.mass_kg": 470}, ["battery.mass_kg", "mass.min_kg"]),
    ({"mass.min_kg": None}, ["mass.min_kg"]), ({"frame.class": 99}, [])])
def test_an_error_tells_which_fields_it_is_about(change, fields):
    """The app marks these fields. Before, it showed only the text at the top of the window."""
    d = example("quad10")
    for path, value in change.items():
        table, key = path.split(".")
        d[table][key] = value
        if value is None:
            del d[table][key]
    answer = call("check", d)
    assert answer["error"] and sorted(answer.get("fields", [])) == fields


def test_an_error_marks_the_field_that_has_the_wrong_value():
    """Each number of these examples, one at a time, with a wrong value: the reply has the path of that field."""
    skip = {"frame.class", "frame.type"}  # a list in the app, not a text field
    for name in ("quad10", "heli500", "plane", "quadplane"):
        d = example(name)
        tables = [(k + ".", v) for k, v in d.items() if isinstance(v, dict)]
        tables += [(f"{k}[{i}].", row) for k, v in d.items() if isinstance(v, list) for i, row in enumerate(v)]
        for prefix, table in tables:
            for key, old in list(table.items()):
                if isinstance(old, (int, float)) and not isinstance(old, bool) and prefix + key not in skip:
                    for wrong in (0, -1):
                        table[key] = wrong
                        answer = call("check", d)
                        assert "error" not in answer or prefix + key in answer.get("fields", []), (name, prefix + key, wrong, answer)
                    table[key] = old


def test_an_error_of_a_motor_override_is_not_about_the_main_motor():
    d = example("quad10")
    d["frame"]["size_m"] = 0.5
    d["motors"] = [{"index": 2, "pitch_in": 20}]
    assert call("check", d)["fields"] == ["motors[1].pitch_in", "motors[1].diameter_in", "motors[1].thrust_max_n"]
    d["motors"] = [{"index": 2, "resistance_ohm": 500}]
    assert call("check", d)["fields"] == ["motors[1].resistance_ohm", "motors[1].no_load_current_a"]
    d["motors"] = [{"index": 2, "kv": 92000}]
    assert call("check", d)["fields"] == ["motors[1].kv"]
    d["motors"] = [{"index": 2}, {"index": 2}]
    assert call("check", d)["fields"] == ["motors[1].index"]


def test_an_estimated_part_that_is_too_heavy_blames_the_size_that_the_user_gave():
    """Before, a stator of 220 mm marked the weight of one motor, a field that the user left blank."""
    d = example("quad10")
    d["motor"] = {"kv": 920, "stator_diameter_mm": 220, "stator_height_mm": 12}
    del d["prop"]["thrust_max_n"]  # else the thrust is the first value that does not fit
    assert call("check", d)["fields"] == ["motor.stator_diameter_mm", "motor.stator_height_mm", "mass.min_kg"]
    plane = example("plane")
    plane["mass"] = {"min_kg": 0.07}
    assert "motor" not in call("check", plane)["error"].split(" must ")[0]


def test_the_desktop_worker_serve_protocol():
    reqs = [
        json.dumps({"name": "check", "arguments": [SHORT]}),
        "{not valid json",
        json.dumps({"name": "write", "arguments": [SHORT]}),
    ]
    out = subprocess.run(
        [sys.executable, "-m", "ardumorph.app", "--serve"],
        input="\n".join(reqs) + "\n",
        capture_output=True,
        text=True,
        cwd=Path(__file__).parent.parent,
        check=True,
    )
    lines = [json.loads(line) for line in out.stdout.splitlines() if line.strip()]
    assert len(lines) == 3
    assert len(lines[0]["result"]["motors"]) == 4
    assert "z" in lines[0]["result"]["motors"][0] and len(lines[0]["result"]["motors"][0]["axis"]) == 3
    assert "error" in lines[1]
    assert "min_kg" in lines[2]["result"]


def test_motor_numbers_and_test_letters_match_firmware():
    """H-7: app.check() must return exact ArduPilot MOT_N numbers and Mission Planner Motor Test letters."""
    quad = call("check", SHORT)["result"]["motors"]
    assert [m["number"] for m in quad] == [1, 2, 3, 4]
    assert [m["test_letter"] for m in quad] == ["A", "C", "D", "B"]  # M1=FR(A), M4=RR(B), M2=RL(C), M3=FL(D)

    tri = example("tricopter")
    tri_m = call("check", tri)["result"]["motors"]
    assert [m["number"] for m in tri_m] == [1, 2, 4]  # AP_MotorsTri skips MOT_3 (tail servo)
    assert [m["test_letter"] for m in tri_m] == ["A", "D", "B"]  # C is the yaw servo
    assert [[m["test_letter"] for m in call("check", example(n))["result"]["motors"]] for n in ("bicopter", "single", "coax")] == [["A", "C"], ["E"], ["E", "F"]]

    # N-3.4: Y6A (5, 0) coaxial arms put upper rotors before lower rotors (M5=A, M1=B, M6=C, M4=D, M2=E, M3=F)
    y6a = {**SHORT, "frame": {"class": 5, "type": 0, "size_m": 0.65}}
    y6a_m = call("check", y6a)["result"]["motors"]
    assert [m["number"] for m in y6a_m] == [1, 2, 3, 4, 5, 6]
    assert [m["test_letter"] for m in y6a_m] == ["B", "E", "F", "D", "A", "C"]





def test_the_cross_margins_leave_out_the_hover_gains_at_airspeed(monkeypatch):
    """The "hover gains at" checks are for the hover_limit warning and can fail by design: they are not cross margins."""
    from ardumorph import predict as pred

    real = pred.predict

    def with_bad_hover_check(*a, **k):
        p = real(*a, **k)
        p.checks["hover gains at 9.0 m/s, minimum mass"] = ([1.0, 1.0, 1.0], [0.5, 0.5, 0.5])
        return p

    monkeypatch.setattr(pred, "predict", with_bad_hover_check)
    r = app.tune(SHORT, True, iters=30)
    assert min(r.get("cross_phase_margin", [90.0])) > 1.0


def test_a_tune_that_fails_the_disturbance_check_says_so(monkeypatch):
    """The app gets the disturbance check of a tailsitter; when no rung of WING_LADDER passes it shows a warning."""
    from types import SimpleNamespace

    from ardumorph import predict as pred
    from ardumorph import upset

    real = pred.predict
    failed = SimpleNamespace(ok=False, worst=4.0, dash=3.0, alt_min=30.0)

    def with_failed_check(*a, **k):
        p = real(*a, **k)
        p.upset = failed
        return p

    monkeypatch.setattr(pred, "predict", with_failed_check)
    r = app.tune(SHORT, True, iters=30)
    assert r["disturbance"] == {"ok": False, "error": 4.0, "limit": upset.LIMIT, "dash": 3.0, "dash_limit": upset.DASH_LIMIT, "ground": False}
    failed.ok = True
    assert app.tune(SHORT, True, iters=30)["disturbance"]["ok"] is True


def test_the_tune_gives_the_app_the_gains_and_a_step_response():
    r = app.tune(SHORT, True, iters=30)
    roll = r["gains"][0]["axes"][0]
    assert r["gains"][0]["label"] == "Hover" and roll["axis"] == "Roll" and roll["P"] > 0 and roll["angle_P"] > 0
    assert roll["names"]["P"] == "ATC_RAT_RLL_P" and roll["names"]["angle_P"] == "ATC_ANG_RLL_P"
    resp = r["response"]
    assert len(resp["t"]) == len(resp["axes"]["Pitch"]["angle"]) == len(resp["axes"]["Pitch"]["target"])
    # the tuned roll follows the shaped 20 deg step: near the top of the step by 0.8 s, back near zero at the end
    at = lambda t: min(range(len(resp["t"])), key=lambda k: abs(resp["t"][k] - t))
    assert resp["axes"]["Roll"]["angle"][at(0.8)] > 0.9 and abs(resp["axes"]["Roll"]["angle"][-1]) < 0.6


def test_the_cross_margins_need_a_payload_range():
    # with no payload the gains of one mass at the other are the same case: no "from 1.1 to 1.1 kg" row in the app
    fixed = SHORT | {"mass": {"min_kg": 1.1, "max_kg": 1.1}}
    r = app.tune(fixed, True, iters=30)
    assert "cross_phase_margin" not in r and "stall_phase_margin" not in r


def test_the_margin_rows_keep_payload_and_stall_checks_apart():
    names = ["hover, minimum mass", "9.3 m/s, minimum mass", "maximum-mass gains at minimum mass",
             "9.3 m/s, minimum mass gains at maximum mass", "hover gains at 9.3 m/s, minimum mass",
             "through the stall, between 5.2 m/s and 8.5 m/s, minimum mass", "between 8.5 m/s and 9.3 m/s, minimum mass"]
    cases, cross, stall = app._margin_groups(names, True)
    assert cases == ["hover, minimum mass", "9.3 m/s, minimum mass", "between 8.5 m/s and 9.3 m/s, minimum mass"]
    assert cross == ["maximum-mass gains at minimum mass", "9.3 m/s, minimum mass gains at maximum mass"]
    assert stall == ["through the stall, between 5.2 m/s and 8.5 m/s, minimum mass"]
    assert app._margin_groups(names, False)[1] == [] and app._margin_groups(names, False)[2] == stall


def test_a_plane_gets_its_fixed_wing_gains_and_no_step_response():
    r = app.tune(example("plane"), True, iters=30)
    assert r["response"] is None
    (point,) = r["gains"]
    assert point["label"].endswith(" m/s") and [a["axis"] for a in point["axes"]] == ["Roll", "Pitch"]
    assert all(a["P"] > 0 and a["angle_P"] > 0 for a in point["axes"])
    assert point["axes"][0]["names"]["P"] == "RLL_RATE_P"


def test_the_step_response_flies_the_exported_feedforward():
    # a first-flight helicopter exports a scaled rate FF; the plot must use that FF, not the FF of the plant model
    from ardumorph.predict import predict
    p = predict(spec.load_spec(Path(__file__).parents[1] / "examples" / "heli500.toml"), None, 30, True)
    before = app._response(p)["axes"]["Roll"]["angle"]
    p.values["ATC_RAT_RLL_FF"] *= 2
    after = app._response(p)["axes"]["Roll"]["angle"]
    rise = slice(1, 30)  # the first quarter of the plot: more feedforward, a faster rise
    assert sum(after[rise]) > 1.05 * sum(before[rise])


def test_the_tailsitter_motor_mask_skips_the_tricopter_tail_servo():
    from ardumorph import export
    assert export.plane_setup(3, 45.0, 400.0, 7)["Q_TAILSIT_MOTMX"] == 0b1011
    assert export.plane_setup(4, 45.0)["Q_TAILSIT_MOTMX"] == 0b1111


def test_the_gain_names_of_a_tailsitter_are_the_arduplane_names_and_the_lua_points_have_none():
    from ardumorph.export import firmware_values
    from ardumorph.predict import predict
    p = predict(spec.load_spec(Path(__file__).parents[1] / "examples" / "wing45.toml"), None, 30, True)
    gains = app._gains(p)
    hover, cruise = gains[0]["axes"][0], gains[-1]["axes"][0]
    exported = firmware_values(p.vehicle, p.values)  # the names in ardumorph.param
    assert hover["names"]["P"] == "Q_A_RAT_RLL_P" and all(name in exported for name in hover["names"].values() if name)
    assert cruise["names"] is None


def test_the_app_upload_writes_the_files_and_reports_a_firmware_error(monkeypatch):
    from ardumorph import upload

    seen = {}

    def fake(out_dir, device, log=print, backup_dir=None, dry_run=False, vehicle_id=None):
        from pathlib import Path

        seen["files"] = sorted(p.name for p in Path(out_dir).iterdir())
        seen["param"] = (Path(out_dir) / "ardumorph.param").read_text(encoding="utf-8")
        if device == "bad":
            raise RuntimeError("the vehicle is armed: disarm before the upload")
        return {"set": 1, "script": "/APM/scripts/ardumorph.lua"}

    monkeypatch.setattr(upload, "upload", fake)
    files = {"ardumorph.param": "ATC_RAT_RLL_P,0.1\n", "ardumorph.lua": "-- x", "report.md": "# r"}
    assert call("upload", files, "COM3") == {"result": {"set": 1, "script": "/APM/scripts/ardumorph.lua"}}
    assert seen == {"files": ["ardumorph.lua", "ardumorph.param", "report.md"], "param": "ATC_RAT_RLL_P,0.1\n"}
    assert call("upload", files, "bad") == {"error": "The vehicle is armed: disarm before the upload"}


def test_the_motor_catalog_gives_usable_sourced_motors():
    """Each catalog motor has a manufacturer source and enough data for the model: resistance, no-load current and mass,
    or the stator size to estimate them. With quad10 propellers each one gives a valid specification."""
    motors = call("motors")["result"]
    assert len(motors) >= 40
    for m in motors:
        assert m["source"].startswith("https://") and m["kv"] > 0
        d = json.loads(json.dumps(SHORT))
        d["motor"] = {k: m[k] for k in ("kv", "stator_diameter_mm", "stator_height_mm", "resistance_ohm", "no_load_current_a", "mass_kg") if k in m}
        spec.parse_spec(d)  # no missing field


def test_the_propeller_and_battery_catalogs_give_valid_tables():
    """Each catalog entry has a source and the values the app writes: a battery table that the spec accepts (chemistry,
    cells in the firmware voltage range), and a propeller with a mass near the estimate (a shop pack mass is dropped)."""
    props, packs = call("parts", "props")["result"], call("parts", "batteries")["result"]
    assert len(props) > 100 and len(packs) > 100
    for p in props:
        assert p["source"].startswith("https://")
        assert "mass_kg" not in p or 1 / 3 < p["mass_kg"] / spec.prop_mass(p["diameter_in"], p["blades"]) < 3
        spec.parse_spec(dict(SHORT, prop={k: v for k, v in p.items() if k not in ("name", "source", "library")}))  # in the model range
    for b in packs:
        assert b["source"].startswith("https://")
        d = json.loads(json.dumps(SHORT))
        d["battery"] = {k: v for k, v in b.items() if k not in ("name", "source", "library")}
        spec.parse_spec(d)  # chemistry, cells in the firmware voltage range, positive values
    assert "error" in call("parts", "motors")


def test_check_gives_the_placed_rotors_of_a_bicopter_and_unit_axes():
    """The app draws the rotors that the model flies: the bicopter height and the unit thrust axis."""
    rotors = spec.parse_spec(example("bicopter")).rotors
    got = app.check(example("bicopter"))["motors"]
    assert [m["z"] for m in got] == [float(r.position[2]) for r in rotors] and got[0]["z"] != 0.0
    d = example("quad5")
    d["motors"][0]["axis"] = [0.0, 0.2, -1.0]
    axis = app.check(d)["motors"][0]["axis"]
    assert abs(sum(a * a for a in axis) - 1.0) < 1e-9


def test_check_gives_the_pre_build_figures_without_a_tune():
    """Hover time, currents, lean limit, motor heat and airspeeds were only in the report of a tune. The app shows them as the
    parts change."""
    from ardumorph import physics

    figures = {f["label"]: f for f in call("check", SHORT)["result"]["figures"]}
    assert list(figures) == ["Hover time", "Hover current", "Full throttle current", "Lean limit, empty pack", "Motor heat in hover", "Level speed", "Range", "Longest flight", "Climb, full throttle"]
    v = physics.analyze(spec.parse_spec(SHORT))
    ends = physics.pack_ends(v, v.max)
    assert figures["Full throttle current"]["value"] == f"{ends.full_current:.0f} A"
    assert figures["Lean limit, empty pack"]["value"] == f"{ends.lean_empty:.0f}°"
    assert figures["Hover time"]["value"].endswith(" min") and all(f["note"] for f in figures.values())
    plane = [f["label"] for f in call("check", example("plane"))["result"]["figures"]]
    assert plane == ["Stall speed"]  # no motor data: no top speed
    assert [f["label"] for f in call("check", example("quadplane"))["result"]["figures"]][-2:] == ["Stall speed", "Top speed"]
    assert call("check", example("heli500"))["result"]["figures"] == []


def test_the_app_analyzes_a_log(monkeypatch):
    """The Log tab gets the results of `ardumorph analyze`. JSON has no infinity: a gain margin with no crossing becomes null."""
    import math

    from ardumorph import logs

    monkeypatch.setattr(logs, "summary", lambda path: {"guard": [], "dmod": {"roll": 1.0}, "surfaces": [], "axes": [
        {"axis": "roll", "tracking": {"rate_error_rms_deg_s": 2.0}, "pm": 51.0, "gm": math.inf}, {"axis": "yaw"}], "path": path, "noise": {"source": "", "unsure": "the log has no steady hover"}})
    r = call("analyze", None, "flight.bin")["result"]
    assert r["noise_text"] == ["Gyro noise: cannot tell, the log has no steady hover"]
    assert r["path"] == "flight.bin" and r["axes"][0]["pm"] == 51.0 and r["axes"][0]["gm"] is None and "pm" not in r["axes"][1]


def test_the_app_can_compare_the_tune_with_the_vehicle_before_the_upload(monkeypatch):
    """dry_run goes to the uploader: the changes come back and nothing is set."""
    from ardumorph import upload

    seen = {}
    monkeypatch.setattr(upload, "upload", lambda folder, device, **kw: seen.update(kw) or {"set": 0, "changes": [["A", 2.0, 1.0], ["B", None, 1.0]]})
    r = call("upload", {"ardumorph.param": "A,1\n"}, "COM3", True)["result"]
    assert seen["dry_run"] is True and r["changes"] == [["A", 2.0, 1.0], ["B", None, 1.0]]
    call("upload", {"ardumorph.param": "A,1\n"}, "COM3")
    assert seen["dry_run"] is False


def test_each_motor_of_the_data_file_is_in_the_catalog_with_a_stator_size():
    """112 of 285 motors had no published stator size and were not in the app: Velox V2207, MAD M6C12, MAD V62."""
    data = json.loads((Path(app.__file__).parent / "data" / "motors.json").read_text(encoding="utf-8"))
    motors = {m["name"]: m for m in app.motors()}
    assert len(motors) == len(data) == 285 and all("stator_diameter_mm" in m and "stator_height_mm" in m for m in motors.values())
    size = lambda name: (motors[name]["stator_diameter_mm"], motors[name]["stator_height_mm"])
    assert size("T-Motor Velox V2207 V3 1950KV") == (22, 7)
    assert size("MAD POLAR XC5000 380KV") == (42, 19)  # the size that Team BlackSheep states
    assert size("MAD M6C12 IPE 150KV") == (64, 12) and size("MAD M10 IPE V1.0 90KV") == (108, 10)  # MAD publishes these two
    assert size("MAD M20 IPE 80KV") == (108, 20)  # the case of the M10 and the M30, the height of the name
    assert all("kv" in m for m in motors.values())
    assert all(m.get("cells_min", 0) > 14 for m in motors.values() if m["kv"] <= 10)  # 400 V motors: the app warns


def test_the_stator_of_a_mad_motor_fits_in_its_case():
    """The bell and the magnets add 2 to 16 mm of radius, and the end parts 10 to 70 mm of length."""
    checked = 0
    for m in app.motors():
        if m["name"].startswith("MAD") and (size := re.search(r"Outer size D: ?([\d.]+) ?[xX] ?([\d.]+)", m["notes"])):
            wide, long = float(size[1]), float(size[2])
            assert 3 < wide - m["stator_diameter_mm"] < 32 and wide < 1.3 * m["stator_diameter_mm"], m["name"]
            assert 10 < long - m["stator_height_mm"] < 71, m["name"]
            assert "mass_kg" not in m or 3.2 < 1e6 * m["mass_kg"] / (m["stator_diameter_mm"] ** 2 * m["stator_height_mm"]) < 14, m["name"]
            checked += 1
    assert checked > 150


def test_values_that_json_does_not_have_reach_the_app():
    """nan and inf are valid TOML and not valid JSON; a date was a TypeError."""
    out = json.loads(app.call("read", json.dumps(["date = 2026-05-01\n[mass]\nmin_kg = nan\nmax_kg = 2.0"])), parse_constant=lambda x: pytest.fail(x))
    assert out["result"] == {"date": "2026-05-01", "mass": {"min_kg": None, "max_kg": 2.0}}
