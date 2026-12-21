"""bench/guard.py: the measures of one flight from its log."""
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "bench"))
import guard  # noqa: E402


def pack(num, name, cols, rows):
    codes = "Q" + "f" * (len(cols) - 1)
    rs = struct.Struct("<" + codes)
    head = struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, num, 3 + rs.size, name.encode(), codes.encode(), ",".join(cols).encode())
    return head + b"".join(b"\xa3\x95" + bytes([num]) + rs.pack(*r) for r in rows)


def test_the_guard_bench_reads_the_trip_the_slew_limiter_and_the_time_to_stable(tmp_path):
    # 20 s at 400 Hz from t = 10 s: a 100 deg/s roll oscillation until t = 16 s, the guard cuts roll to 0.8 at t = 13 s
    t = 10 + np.arange(8000) / 400
    roll = np.where(t < 16, 100 * np.sin(2 * np.pi * 5 * t), 1.0)
    us = (t * 1e6).astype(int)
    log = tmp_path / "flight.bin"
    log.write_bytes(
        pack(50, "RATE", ["TimeUS", "R", "P", "Y"], [(int(u), float(r), 0.0, 0.0) for u, r in zip(us, roll)])
        + pack(51, "AMRF", ["TimeUS", "GR", "GP", "GY"], [(int(u), 0.8 if x >= 13 else 1.0, 1.0, 1.0) for u, x in zip(us[::40], t[::40])])
        + pack(52, "PIDR", ["TimeUS", "Dmod"], [(int(u), 0.5 if 11 <= x < 12 else 1.0) for u, x in zip(us[::4], t[::4])]))
    row = guard.measure(log, ["ArduMorph: RLL osc, factor 0.80, land and disarm"], 10.0, False)
    assert row["trips"] == 1 and not row["crashed"]
    assert row["guard_min"] == pytest.approx(0.8) and row["first_trip_s"] == pytest.approx(3.0, abs=0.11)
    assert row["dmod_min"] == pytest.approx(0.5)
    assert row["guard_final"] == pytest.approx(0.8) and row["recoveries"] == 0
    assert row["rate_peak_deg_s"] == pytest.approx(100, abs=0.5)
    assert row["stable_s"] == pytest.approx(6.0, abs=0.05)  # the oscillation ends at 16 s


def test_the_stable_limit_follows_the_vibration_of_the_plant_before_the_injection(tmp_path):
    # A rough plant vibrates at 15 deg/s RMS before and after a short oscillation: it is stable when the oscillation ends.
    t = 5 + np.arange(10000) / 400  # 5 s before the injection at t = 10 s, 20 s after
    roll = 15 * np.sqrt(2) * np.sin(2 * np.pi * 80 * t) + np.where((t >= 10) & (t < 13), 100 * np.sin(2 * np.pi * 5 * t), 0.0)
    log = tmp_path / "rough.bin"
    log.write_bytes(pack(50, "RATE", ["TimeUS", "R", "P", "Y"], [(int(x * 1e6), float(r), 0.0, 0.0) for x, r in zip(t, roll)]))
    row = guard.measure(log, [], 10.0, False)
    assert row["rate_before_deg_s"] == pytest.approx(15, rel=0.02)
    assert row["stable_s"] == pytest.approx(3.0, abs=0.2)  # a 1 s window with a little of the oscillation is under 2 x 15


def test_the_fall_after_the_disarm_is_not_measured(tmp_path):
    # A flight ends with a disarm in the air: the plant tumbles at 200 deg/s for the last 2 s of the log.
    t = 10 + np.arange(4000) / 400
    roll = np.where(t < 18, 2.0, 200.0)
    log = tmp_path / "fall.bin"
    log.write_bytes(pack(50, "RATE", ["TimeUS", "R", "P", "Y"], [(int(x * 1e6), float(r), 0.0, 0.0) for x, r in zip(t, roll)]))
    row = guard.measure(log, [], 10.0, False, end=17.99)
    assert row["stable_s"] == 0.0 and row["rate_peak_deg_s"] == pytest.approx(2.0)


def test_a_benign_flight_is_stable_at_once_and_the_warmup_trips_are_counted(tmp_path):
    # The doublet at the start rings for 1 s at 60 deg/s. After start + 1.5 s the flight is quiet: stable_s = 0.
    t = 10 + np.arange(4000) / 400
    roll = np.where(t < 11.2, 60 * np.sin(2 * np.pi * 5 * t), 1.0)
    log = tmp_path / "benign.bin"
    log.write_bytes(pack(50, "RATE", ["TimeUS", "R", "P", "Y"], [(int(x * 1e6), float(r), 0.0, 0.0) for x, r in zip(t, roll)]))
    row = guard.measure(log, [], 10.0, False, warmup_texts=["ArduMorph: PIT osc, factor 0.80, land and disarm"])
    assert row["stable_s"] == 0.0 and row["trips"] == 0 and row["warmup_trips"] == 1


def test_less_than_one_second_of_samples_after_the_start_is_not_stable(tmp_path):
    # The flight ends 0.5 s after the start: no 1 s window exists, so nothing shows that the flight is stable.
    t = 10 + np.arange(200) / 400
    log = tmp_path / "short.bin"
    log.write_bytes(pack(50, "RATE", ["TimeUS", "R", "P", "Y"], [(int(x * 1e6), 1.0, 0.0, 0.0) for x in t]))
    assert guard.measure(log, [], 10.0, False)["stable_s"] is None


def test_a_flight_that_ends_before_a_window_after_the_settle_time_is_not_stable(tmp_path):
    # 2.0 s of quiet samples: windows exist, but none starts at or after start + SETTLE, so nothing shows that the flight is stable.
    t = 10 + np.arange(800) / 400
    log = tmp_path / "two_s.bin"
    log.write_bytes(pack(50, "RATE", ["TimeUS", "R", "P", "Y"], [(int(x * 1e6), 1.0, 0.0, 0.0) for x in t]))
    assert guard.measure(log, [], 10.0, False)["stable_s"] is None
