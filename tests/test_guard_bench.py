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
    assert row["rate_peak_deg_s"] == pytest.approx(100, abs=0.5)
    assert row["stable_s"] == pytest.approx(6.0, abs=0.05)  # the oscillation ends at 16 s
