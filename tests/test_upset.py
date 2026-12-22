"""The large-disturbance check of a tailsitter tune (ardumorph/upset.py) and its use in predict."""

import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from ardumorph import predict, spec, upset

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


def _hwing(tmp_path):
    """wing45 at one mass (1.7 kg) with the wing at 50 deg and 10 x 4.5 in propellers: the tailsitter of the updraft report (18 m/s cruise).
    That flight had a pitch of 5.5 in and zero thrust at 1.1 times the pitch speed: about the same speed as 4.5 in at the measured 1.28."""
    text = (EXAMPLES / "wing45.toml").read_text()
    text = text.replace('name = "wing45"', 'name = "hwing"').replace("min_kg = 1.6", "min_kg = 1.7").replace("max_kg = 2.1", "max_kg = 1.7")
    text = text.replace("incidence_deg = 45", "incidence_deg = 50")
    text = text.replace("pitch_in = 5.5", "pitch_in = 4.5")
    path = tmp_path / "hwing.toml"
    path.write_text(text)
    return spec.load_spec(path)


@pytest.fixture(scope="module")
def hwing_base(tmp_path_factory):
    """predict of hwing with no rate P floor and no check, tuned once for the tests of this file (about 5 s each)."""
    old, predict.UPSET_CHECK = predict.UPSET_CHECK, False
    try:
        return predict.predict(_hwing(tmp_path_factory.mktemp("hwing")))
    finally:
        predict.UPSET_CHECK = old


def test_fly_all_branches_like_single_flights(hwing_base):
    p = hwing_base
    scen = [("updraft", 4.0), ("hovergust", 6.0)]
    both = upset.fly_all(p.vehicle, p.values, upset.schedule(p), scen)
    for (name, g), r in zip(scen, both):
        one = upset.fly(p.vehicle, p.values, upset.schedule(p), name, g)
        assert r.score(7) == pytest.approx(one.score(7), rel=1e-9, abs=1e-9)
    assert both[0].airspeed > 15.0  # the updraft hits the vehicle at cruise
    monkeypatch = pytest.MonkeyPatch()
    monkeypatch.setattr(upset, "WORKERS", 2)
    try:  # the worker processes give the same numbers as one serial fly_all
        split = upset._fly_groups(p.vehicle, p.values, upset.schedule(p), scen)
        assert upset._pool is not None  # not the serial fallback
    finally:
        if upset._pool is not None:
            upset._pool.shutdown()
        monkeypatch.setattr(upset, "_pool", None)
        monkeypatch.undo()
    for r, s in zip(both, split):
        assert s.score(7) == r.score(7)


def test_the_pitot_reads_the_schedule_airspeed_at_each_trim(hwing_base):
    """The schedule points are on the airspeed along the wing chord (SpeedPoint.sensor): the model pitot must read the same."""
    p = hwing_base
    inc = p.vehicle.spec.incidence
    chord = np.array([np.cos(inc), 0.0, -np.sin(inc)])
    compared = 0
    for sp in p.speed[1:]:
        trim = sp.trims[0]
        air = SimpleNamespace(quat=upset._quat(0.0, trim.pitch, 0.0), vel=np.array([sp.airspeed, 0.0, 0.0]), wind=np.zeros(3))
        # the SITL pitot reads the full speed up to 20 deg off the chord, SpeedPoint.sensor the chord component
        if abs(trim.pitch + inc) <= upset.PITOT_AOA:
            assert upset._pitot(air, chord) == pytest.approx(sp.sensor, rel=0.07)
            compared += 1
    assert compared >= 2  # cruise and the points near it
    hover_gust = SimpleNamespace(quat=upset._quat(0.0, 0.0, 0.0), vel=np.zeros(3), wind=np.array([0.0, 6.0, 0.0]))
    assert upset._pitot(hover_gust, chord) == pytest.approx(0.0, abs=1e-9)  # a side gust in hover is across the chord


@pytest.mark.upset
def test_the_check_finds_the_updraft_limit_cycle_and_the_tuner_removes_it(tmp_path, monkeypatch, hwing_base):
    """SITL (ArduPlane 4.7.3, hwing at 18 m/s): the tune with no limits holds a pitch limit cycle in a weak updraft (1.5 m/s:
    9.8 deg RMS error, 113 deg/s RMS pitch rate) and, with Q_A_THR_MIX_MAX 0.5, in a strong one (4 m/s: a 45 deg swing). The
    rate P floor and Q_A_THR_MIX_MAX 0.9 hold both at 1.7-2.3 deg."""
    s = _hwing(tmp_path)
    scen = [("updraft", 1.5), ("updraft", 4.0), ("dash", 0.0)]
    base = hwing_base  # no floor, no check
    assert base.values["ATC_THR_MIX_MAX"] == predict.THR_MIX_MAX
    c = upset.check(base, scen)
    assert not c.ok and c.rows[0][2]["pitch_err_rms"] > upset.LIMIT

    monkeypatch.setattr(predict, "UPSET_CHECK", True)
    p = predict.predict(s)
    assert p.upset is not None and p.upset.ok and p.rate_p_floor is not None and p.rate_p_floor > 1.0
    assert "## Large disturbances" in p.report
    pitch = lambda q: q.speed[-1].params[0][1]  # cruise pitch: rate P, I, D, FLTD, FLTE, angle P
    assert pitch(p)[0] > 1.3 * pitch(base)[0]
    assert pitch(p)[1] / pitch(p)[0] < 0.85 * pitch(base)[1] / pitch(base)[0]  # a lower integrator corner
    assert pitch(p)[5] < pitch(base)[5]  # and a lower angle P

    # the throttle mix: at 0.5 the motors at zero throttle leave the pitch loop one-sided and a strong updraft starts the cycle
    weak_mix = upset.fly(p.vehicle, p.values | {"ATC_THR_MIX_MAX": 0.5}, upset.schedule(p), "updraft", 4.0).score(7)
    mix = upset.fly(p.vehicle, p.values, upset.schedule(p), "updraft", 4.0).score(7)
    assert mix["pitch_err_rms"] < upset.LIMIT < weak_mix["pitch_err_rms"]


def _check(worst, alt_min=40.0):
    return upset.Check([("updraft", 1.0, {"pitch_err_rms": 0, "roll_err_rms": 0, "q_rms": 0, "alt_dev": 0, "alt_min": alt_min})],
                       worst, 3.0, alt_min)


def test_the_ladder_stops_at_the_first_tune_that_passes(monkeypatch):
    calls, flown = [], []

    def once(vehicle, model, iters, first_flight, progress, floor):
        calls.append(floor)
        return SimpleNamespace(rate_p_floor=floor, report="tune", upset=None)

    def check(p):
        flown.append(p.rate_p_floor)
        return _check(worst[p.rate_p_floor], ground.get(p.rate_p_floor, 40.0))

    worst, ground = {None: 9.0, 1.6: 1.5, 2.2: 1.0}, {}
    monkeypatch.setattr(predict, "_predict_wing_once", once)
    monkeypatch.setattr(predict, "UPSET_CHECK", True)
    monkeypatch.setattr(upset, "check", check)
    p = predict._predict_wing(None, None, 10)
    assert calls == [None, 1.6] and p.rate_p_floor == 1.6
    assert "| none | 9.0 | 3.0 | 40 | fail |" in p.report and "pass (chosen)" in p.report

    # none passes: the best of those that meet the margins
    calls.clear()
    worst.update({1.6: 4.0, 2.2: 3.0})
    p = predict._predict_wing(None, None, 10)
    assert calls == list(predict.WING_LADDER) and p.rate_p_floor == 2.2 and "No rate P floor of the ladder" in p.report

    # none passes: a tune that hit the ground loses to one that did not, whatever its error
    ground[2.2] = 0.0
    assert predict._predict_wing(None, None, 10).rate_p_floor == 1.6
    ground.clear()

    # a tune that misses the margin limits is not flown, not chosen, and shows as such
    def failing(vehicle, model, iters, first_flight, progress, floor):
        p = once(vehicle, model, iters, first_flight, progress, floor)
        if floor is not None:
            e = predict.TuneError("margins")
            e.prediction = p
            raise e
        return p

    flown.clear()
    monkeypatch.setattr(predict, "_predict_wing_once", failing)
    p = predict._predict_wing(None, None, 10)
    assert p.rate_p_floor is None and flown == [None] and p.report.count("margins fail") == 2

    # every tune misses the margins, also with less bandwidth: the margin error of the first
    monkeypatch.setattr(predict, "_predict_wing_once", lambda *a, reduce=False: failing(*a[:5], 1.0))
    with pytest.raises(predict.TuneError, match="margins"):
        predict._predict_wing(None, None, 10)

    # less bandwidth only after every full tune
    calls.clear()
    monkeypatch.setattr(predict, "_predict_wing_once", lambda *a, reduce=False: (once if reduce else lambda *b: (calls.append("full"), failing(*b[:5], 1.0)))(*a))
    worst[None] = 1.0
    assert predict._predict_wing(None, None, 10).rate_p_floor is None and calls == ["full", 1.0] * 3 + [None]

    # an error with no tune (the chord airspeed check) passes through at once
    def broken(*a):
        raise predict.TuneError("chord")

    calls.clear()
    monkeypatch.setattr(predict, "_predict_wing_once", broken)
    with pytest.raises(predict.TuneError, match="chord"):
        predict._predict_wing(None, None, 10)


def test_a_flight_into_the_ground_fails_the_check():
    assert _check(1.0).ok
    assert not _check(1.0, alt_min=0.0).ok


def test_the_gyro_filter_is_stable_at_low_loop_rates_and_starts_at_the_input():
    for hz, dt in ((60.0, 1 / 100), (125.0, 1 / 200), (20.0, 1 / 400)):
        f = upset._Biquad(hz, dt)
        out = [f.apply(1.0) for _ in range(400)]
        assert abs(out[0] - 1.0) < 1e-9  # starts in steady state, like DigitalBiquadFilter::reset
        assert all(math.isfinite(y) for y in out) and abs(out[-1] - 1.0) < 1e-6


def test_with_a_payload_range_the_hard_stop_is_also_flown_at_maximum_mass(monkeypatch):
    """The heavy hard stop uses the maximum-mass gains and hover throttle, and its error counts against DASH_LIMIT."""
    point = SimpleNamespace(sensor=0.0, low={"ATC_RAT_PIT_P": 0.1}, high={"ATC_RAT_PIT_P": 0.2})
    cruise = SimpleNamespace(sensor=16.0, low={"ATC_RAT_PIT_P": 0.3}, high={"ATC_RAT_PIT_P": 0.4})
    p = SimpleNamespace(vehicle=SimpleNamespace(spec=SimpleNamespace(mass_min=1.6, mass_max=2.1), max=SimpleNamespace(hover=0.37)),
                        values={}, speed=[point, cruise])
    # as ardumorph.lua at lambda = 1: the cruise point of the heavy vehicle is at 16 * sqrt(2.1 / 1.6) m/s
    heavy_cruise = 16.0 * math.sqrt(2.1 / 1.6)
    assert upset.schedule(p, heavy=True)(heavy_cruise)["ATC_RAT_PIT_P"] == pytest.approx(0.4)
    assert upset.schedule(p, heavy=True)(16.0)["ATC_RAT_PIT_P"] < 0.4
    score = lambda pitch: SimpleNamespace(score=lambda seconds: {"pitch_err_rms": pitch, "roll_err_rms": 0.0, "alt_min": 30.0, "q_rms": 0.0, "alt_dev": 0.0})
    monkeypatch.setattr(upset, "_fly_groups", lambda vehicle, values, gains, scenarios: [score(1.0) for _ in scenarios])
    heavy = []

    def fly_all(vehicle, values, gains, scenarios, payload=0.0):
        heavy.append((gains(0.0), scenarios, payload))
        return [score(7.0)]

    monkeypatch.setattr(upset, "fly_all", fly_all)
    c = upset.check(p)
    assert heavy == [({"ATC_RAT_PIT_P": 0.2, "MOT_THST_HOVER": 0.37}, [("dash", 0.0)], pytest.approx(0.5))]
    assert c.rows[-1][0] == "dash_max" and c.dash == 7.0 and not c.ok
    assert "maximum mass" in upset.report(c, [(None, c)], None)
    p.vehicle.spec.mass_max = 1.6  # one mass: no heavy flight
    heavy.clear()
    assert upset.check(p).dash == 1.0 and heavy == []
