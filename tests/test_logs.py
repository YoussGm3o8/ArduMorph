"""Log analysis checks on synthetic data from a loop with a known response."""

import struct

import numpy as np
import pytest

from ardumorph import logs

DT = 1 / 400
GAIN = 60 * DT  # loop gain per step: crossover near 60 rad/s


def true_loop(freq):
    """L(z) of the loop below: an integrator with gain and two steps of delay."""
    z = np.exp(2j * np.pi * freq * DT)
    return GAIN * z**-2 / (1 - 1 / z)


def chirp_flight(seconds=30.0, noise=0.0):
    """Rate loop pid = -rate, plant rate[k+1] = rate[k] + GAIN * out[k-1], with a 1 to 100 Hz chirp added to out.

    noise: rad/s of white gyro noise for each sample, and of a tone at 30 Hz.
    """
    t = np.arange(int(seconds / DT)) * DT
    phase = 2 * np.pi * seconds / np.log(100.0) * (np.exp(t / seconds * np.log(100.0)) - 1)  # log sweep from 1 Hz
    chirp = 0.05 * np.sin(phase)
    rate, pid, out = np.zeros_like(t), np.zeros_like(t), np.zeros_like(t)
    gyro = noise * (np.random.default_rng(0).normal(size=len(t)) + np.sin(2 * np.pi * 30 * t))
    for k in range(len(t)):
        pid[k] = -rate[k] - gyro[k]
        out[k] = pid[k] + chirp[k]
        if k + 1 < len(t):
            rate[k + 1] = rate[k] + GAIN * out[k - 1] * (k > 0)
    return logs.AxisData(t, np.zeros_like(t), rate, pid, out)


def test_open_loop_and_margins_from_a_chirp():
    freq, measured = logs.open_loop(chirp_flight(), (2.0, 100.0))
    ratio = measured / true_loop(freq)
    assert np.abs(np.abs(ratio) - 1).max() < 0.03
    assert np.abs(np.degrees(np.angle(ratio))).max() < 2.0

    dense = np.geomspace(3.0, 90.0, 4000)
    pm_true, gm_true = logs.margins(true_loop(dense))
    assert 45 < pm_true < 90 and 6 < gm_true < 30  # the loop has both crossings inside the band
    pm, gm = logs.margins(measured)
    assert pm == pytest.approx(pm_true, abs=1.0)
    assert gm == pytest.approx(gm_true, abs=0.3)


def test_gyro_noise_does_not_hide_the_margins():
    # a chirp of 0.05 with noise of 0.05 and a tone of 0.05: one spectrum of the full chirp gives 4 deg and 1.4 dB here
    pm, gm = logs.margins(logs.open_loop(chirp_flight(noise=0.05), (2.0, 100.0))[1])
    pm_true, gm_true = logs.margins(true_loop(np.geomspace(3.0, 90.0, 4000)))
    assert pm == pytest.approx(pm_true, abs=3.0)
    assert gm_true - 4 < gm < gm_true + 1  # the lowest of some noisy crossings: the error is to the safe side


def test_open_loop_with_lost_log_rows():
    full = chirp_flight()
    pm_full, gm_full = logs.margins(logs.open_loop(full, (2.0, 100.0))[1])

    def without(lost):
        keep = np.ones(len(full.t), bool)
        keep[lost] = False
        return logs.AxisData(*(x[keep] for x in (full.t, full.rate_target, full.rate, full.pid, full.out)))

    pm, gm = logs.margins(logs.open_loop(without(slice(5000, 5040)), (2.0, 100.0))[1])  # 0.1 s lost in the chirp
    assert pm == pytest.approx(pm_full, abs=1.0)
    assert gm == pytest.approx(gm_full, abs=1.0)
    with pytest.raises(ValueError, match="lost"):
        logs.open_loop(without(slice(5000, 6000)), (2.0, 100.0))


def test_open_loop_needs_a_chirp():
    t = np.arange(4000) * DT
    quiet = logs.AxisData(t, np.zeros_like(t), np.zeros_like(t), np.zeros_like(t), np.zeros_like(t))
    with pytest.raises(ValueError, match="no SYSID"):
        logs.open_loop(quiet, (1.0, 100.0))


def test_settle_time_and_tracking():
    t = np.arange(4000) * DT
    event, peak, decay = 4.0, 0.5, 0.2
    rate = np.where(t > event, peak * np.exp(-(t - event) / decay), 0.001)
    data = logs.AxisData(t, np.zeros_like(t), rate, np.zeros_like(t), np.zeros_like(t))
    expected = decay * np.log(peak / logs.RATE_BAND)  # the error leaves the 2 deg/s band here
    assert logs.settle_time(data, event) == pytest.approx(expected, abs=2 * DT)
    assert logs.settle_time(data, 2.0, after=1.0) == 0.0  # no disturbance in this window

    track = logs.tracking(logs.AxisData(t, np.full_like(t, 0.2), np.full_like(t, 0.1), 0.01 * t / DT, np.zeros_like(t)))
    assert track["rate_error_rms_deg_s"] == pytest.approx(np.degrees(0.1))
    assert track["rate_target_rms_deg_s"] == pytest.approx(np.degrees(0.2))
    assert track["command_step_rms"] == pytest.approx(0.01)


def test_axis_data_matches_nearest_pid_before_rate(tmp_path):
    """M-3: Hardware logs where PIDR is logged slightly before RATE in the same loop must align without a 1-step lag."""
    def pack(num, name, cols, rows):
        fmt = "Q" + "f" * (len(cols) - 1)
        rs = struct.Struct("<" + fmt)
        head = struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, num, 3 + rs.size, name.encode(), fmt.encode(), ",".join(cols).encode())
        return head + b"".join(b"\xa3\x95" + bytes([num]) + rs.pack(*r) for r in rows)

    n = 20
    t_rate = np.arange(1, n + 1) * 2500  # 400 Hz in us
    t_pid = t_rate - 50  # PIDR emitted 50 us before RATE in the same loop
    rate_rows = [(int(t_rate[i]), 0.0, 0.0, float(i), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0) for i in range(n)]
    pid_rows = [(int(t_pid[i]), float(i), 0.0, 0.0) for i in range(n)]
    p = tmp_path / "pid_before_rate.bin"
    p.write_bytes(
        pack(50, "RATE", ["TimeUS", "RDes", "R", "ROut", "PDes", "P", "POut", "YDes", "Y", "YOut"], rate_rows)
        + pack(51, "PIDR", ["TimeUS", "P", "I", "D"], pid_rows)
    )
    data = logs.axis_data(p, "roll")
    assert np.allclose(data.pid, data.out)



def test_axis_data_counts_the_feed_forward_as_controller_output(tmp_path):
    """The rate controller output is P + I + D + FF (+ DFF). Before, FF was left out, so the SYSID injection out - pid held the
    feed-forward of a helicopter tune and the measured heli margins were wrong."""
    def pack(num, name, cols, rows):
        rs = struct.Struct("<Q" + "f" * (len(cols) - 1))
        head = struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, num, 3 + rs.size, name.encode(), ("Q" + "f" * (len(cols) - 1)).encode(), ",".join(cols).encode())
        return head + b"".join(b"\xa3\x95" + bytes([num]) + rs.pack(*r) for r in rows)

    n = 20
    t = np.arange(1, n + 1) * 2500
    p_term, ff, dff = np.linspace(0, 0.2, n), np.linspace(0.1, 0.3, n), np.full(n, 0.01)
    rate_rows = [(int(t[i]), 0.0, 0.0, float(p_term[i] + ff[i] + dff[i]), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0) for i in range(n)]
    pid_rows = [(int(t[i]), float(p_term[i]), 0.0, 0.0, float(ff[i]), float(dff[i])) for i in range(n)]
    p = tmp_path / "ff.bin"
    p.write_bytes(pack(50, "RATE", ["TimeUS", "RDes", "R", "ROut", "PDes", "P", "POut", "YDes", "Y", "YOut"], rate_rows)
                  + pack(51, "PIDR", ["TimeUS", "P", "I", "D", "FF", "DFF"], pid_rows))
    data = logs.axis_data(p, "roll")
    assert np.allclose(data.pid, data.out, atol=1e-6)  # no injection in this log


@pytest.mark.parametrize("drop", [None, "SIDD", "SIDP"])
def test_surface_chirp_of_a_plane_gives_the_margins(tmp_path, capsys, drop):
    """A chirp on SID_AXIS 22 in forward flight: the surface command in SIDP is that of the loop before the chirp sample of the row.
    A dropped SIDD or SIDP row (a full SD card buffer) must not shift the rows after it."""
    from ardumorph import cli

    def pack(num, name, cols, codes, rows):
        rs = struct.Struct("<" + codes)
        head = struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, num, 3 + rs.size, name.encode(), codes.encode(), ",".join(cols).encode())
        return head + b"".join(b"\xa3\x95" + bytes([num]) + rs.pack(*r) for r in rows)

    flight = chirp_flight()
    us = np.arange(1, len(flight.t) + 1) * 2500
    chirp, before = flight.out - flight.pid, np.concatenate([[0.0], flight.out[:-1]])
    sidd = [(int(u), float(c), 0.0, 0.0) for u, c in zip(us, chirp)]
    sidp = [(int(u), float(x), 0.0) for u, x in zip(us, before)]
    if drop:  # one row in the middle of the chirp
        del (sidd if drop == "SIDD" else sidp)[len(us) // 3]
    p = tmp_path / "plane.bin"
    p.write_bytes(
        pack(50, "SIDS", ["TimeUS", "Ax", "FSt", "FSp"], "QBff", [(int(us[0]), 22, 2.0, 100.0)])
        + pack(51, "SIDD", ["TimeUS", "Targ", "Gx", "Gy"], "Qfff", sidd)
        + pack(52, "SIDP", ["TimeUS", "Aile", "Elev"], "Qff", sidp))
    pm, gm = logs.margins(logs.open_loop(logs.surface_data(p, "roll"), (2.0, 100.0))[1])
    pm_true, gm_true = logs.margins(true_loop(np.geomspace(3.0, 90.0, 4000)))
    assert pm == pytest.approx(pm_true, abs=1.0) and gm == pytest.approx(gm_true, abs=0.3)
    cli.main(["analyze", str(p)])
    assert f"roll surfaces: phase margin {pm:.1f} deg, gain margin {gm:.1f} dB" in capsys.readouterr().out


def test_a_chirp_that_noise_hides_is_not_measured():
    # A gust that is larger than the chirp leaves gaps in the response, and the lowest crossing of the bins that are left
    # reads the margin low (here 56 deg against 77). The SITL check reports such an axis as not measured, not as failed.
    from ardumorph import validate
    pm, gm = validate.chirp_margins(chirp_flight(noise=0.05), (2.0, 100.0))
    pm_true, _ = logs.margins(true_loop(np.geomspace(3.0, 90.0, 4000)))
    assert pm == pytest.approx(pm_true, abs=3.0) and gm > 6
    assert all(np.isnan(validate.chirp_margins(chirp_flight(noise=n), (2.0, 100.0))).all() for n in (0.2, 0.5))


@pytest.mark.parametrize("stopped", [False, True])
def test_a_mixer_chirp_is_measured_only_in_its_own_time(tmp_path, capsys, stopped):
    """Motor clipping 5 s after a SYSID roll chirp also makes out differ from pid. Before, the analysis of the chirp ran to
    the clipping too, and the 5 s without log rows between them read as lost rows: "fly the chirp again".
    TR is the whole chirp, fades included. stopped: the pilot stops a 70 s chirp after 30 s; the SIDD samples show the end."""
    from ardumorph import cli

    def pack(num, name, cols, codes, rows):
        rs = struct.Struct("<" + codes)
        head = struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, num, 3 + rs.size, name.encode(), codes.encode(), ",".join(cols).encode())
        return head + b"".join(b"\xa3\x95" + bytes([num]) + rs.pack(*r) for r in rows)

    flight = chirp_flight()
    us = np.arange(1, len(flight.t) + 1) * 2500
    clip_us = us[-1] + 5_000_000 + np.arange(1, 801) * 2500  # 2 s of clipped motors, 5 s later: before TFin + TC + TR + TFout
    t_us = np.concatenate([us, clip_us])
    pid = np.concatenate([flight.pid, np.zeros(len(clip_us))])
    out = np.concatenate([flight.out, np.full(len(clip_us), -0.1)])
    rate = np.concatenate([flight.rate, np.zeros(len(clip_us))])
    rate_rows = [(int(u), 0.0, float(np.degrees(r)), float(o), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0) for u, r, o in zip(t_us, rate, out)]
    p = tmp_path / "copter.bin"
    p.write_bytes(
        pack(50, "SIDS", ["TimeUS", "Ax", "Mag", "FSt", "FSp", "TFin", "TC", "TR", "TFout"], "QBfffffff",
             [(int(us[0]), 10, 0.05, 2.0, 100.0, 5.0, 1.0, 70.0 if stopped else 30.0, 2.0)])
        + (pack(55, "SIDD", ["TimeUS", "Targ"], "Qf", [(int(u), float(c)) for u, c in zip(us, flight.out - flight.pid)]) if stopped else b"")
        + pack(51, "RATE", ["TimeUS", "RDes", "R", "ROut", "PDes", "P", "POut", "YDes", "Y", "YOut"], "Qfffffffff", rate_rows)
        + b"".join(pack(52 + i, name, ["TimeUS", "P", "I", "D", "FF"], "Qffff",
                        [(int(u), float(x) if name == "PIDR" else 0.0, 0.0, 0.0, 0.0) for u, x in zip(t_us, pid)])
                   for i, name in enumerate(("PIDR", "PIDP", "PIDY"))))
    cli.main(["analyze", str(p)])
    pm, gm = logs.margins(logs.open_loop(flight, (2.0, 100.0))[1])
    assert f"phase margin {pm:.1f} deg, gain margin {gm:.1f} dB" in capsys.readouterr().out


@pytest.mark.parametrize("plane", [False, True])
def test_analyze_shows_the_guard_events_and_the_slew_limiter(tmp_path, capsys, plane):
    """The AMRG rows of the Lua guard (two cuts) and the lowest Dmod of the firmware slew limiter for each axis.
    plane: a QuadPlane log, where PIDR is the fixed-wing controller and PIQR the VTOL one."""
    from ardumorph import cli

    def pack(num, name, cols, codes, rows):
        rs = struct.Struct("<" + codes)
        fmt = codes.replace("16s", "N").replace("4s", "n")  # the dataflash codes of the text fields
        head = struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, num, 3 + rs.size, name.encode(), fmt.encode(), ",".join(cols).encode())
        return head + b"".join(b"\xa3\x95" + bytes([num]) + rs.pack(*r) for r in rows)

    t_us = np.arange(1, 4001) * 2500  # 10 s
    vtol = ("PIQR", "PIQP", "PIQY") if plane else ("PIDR", "PIDP", "PIDY")
    dmod = {"PIQR" if plane else "PIDR": 0.42, "PIQP" if plane else "PIDP": 1.0, "PIQY" if plane else "PIDY": 0.9}
    p = tmp_path / "guard.bin"
    p.write_bytes(
        pack(50, "AMRG", ["TimeUS", "Axis", "Why", "Fac"], "Q4s16sf",
             [(3_000_000, b"RLL", b"slew", 0.8), (21_500_000, b"PIT", b"fast", 0.65)])
        + pack(51, "RATE", ["TimeUS", "RDes", "R", "ROut", "PDes", "P", "POut", "YDes", "Y", "YOut"], "Qfffffffff",
               [(int(u), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0) for u in t_us])
        + b"".join(pack(52 + i, name, ["TimeUS", "P", "I", "D", "FF", "Dmod"], "Qfffff",
                        [(int(u), 0.0, 0.0, 0.0, 0.0, dmod[name] if 4_000_000 < u < 5_000_000 else 1.0) for u in t_us])
                   for i, name in enumerate(vtol))
        + (pack(60, "PIDR", ["TimeUS", "P", "I", "D", "FF", "Dmod"], "Qfffff", [(int(u), 0.0, 0.0, 0.0, 0.0, 0.1) for u in t_us]) if plane else b""))
    cli.main(["analyze", str(p)])
    out = capsys.readouterr().out
    assert "guard: roll cut to 0.80 at 3.0 s (slew); pitch cut to 0.65 at 21.5 s (fast)" in out
    assert "slew limiter: lowest Dmod roll 0.42, pitch 1.00, yaw 0.90" in out


@pytest.mark.parametrize("names, other", [(("PIDR", "PIDP"), None), (("PIQR", "PIQP"), "PIDY")])
def test_analyze_reports_the_axes_that_the_log_has(tmp_path, capsys, names, other):
    """A log with no yaw rate controller (a flying wing). Before, the missing yaw rows stopped the command with an error.
    other: a QuadPlane log with the fixed-wing PIDY only: these rows are not the VTOL yaw controller."""
    from ardumorph import cli

    def pack(num, name, cols, codes, rows):
        rs = struct.Struct("<" + codes)
        head = struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, num, 3 + rs.size, name.encode(), codes.encode(), ",".join(cols).encode())
        return head + b"".join(b"\xa3\x95" + bytes([num]) + rs.pack(*r) for r in rows)

    t_us = np.arange(1, 4001) * 2500
    p = tmp_path / "wing.bin"
    p.write_bytes(
        pack(51, "RATE", ["TimeUS", "RDes", "R", "ROut", "PDes", "P", "POut", "YDes", "Y", "YOut"], "Qfffffffff",
             [(int(u), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0) for u in t_us])
        + b"".join(pack(52 + i, name, ["TimeUS", "P", "I", "D", "FF", "Dmod"], "Qfffff",
                        [(int(u), 0.0, 0.0, 0.0, 0.0, 0.5 if name == names[1] else 1.0) for u in t_us])
                   for i, name in enumerate(names + ((other,) if other else ()))))
    cli.main(["analyze", str(p)])
    out = capsys.readouterr().out
    assert "slew limiter: lowest Dmod roll 1.00, pitch 0.50" in out
    assert "roll: rate_error_rms_deg_s 0" in out and "pitch: rate_error_rms_deg_s 0" in out
    assert "yaw: the log has no rate controller on this axis" in out
    with pytest.raises(ValueError, match="no RATE or P"):
        logs.axis_data(p, "yaw")


def plane_log(path, bits=True, yaw=0.0, runs=True):
    """A log of a plane without VTOL: ArduPlane writes no RATE message for it. bits: with the PID messages. yaw: Dmod of the yaw axis. runs: False in MANUAL, Dmod is 0."""
    def pack(num, name, cols, codes, rows):
        rs = struct.Struct("<" + codes)
        head = struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, num, 3 + rs.size, name.encode(), codes.replace("16s", "N").encode(), ",".join(cols).encode())
        return head + b"".join(b"\xa3\x95" + bytes([num]) + rs.pack(*r) for r in rows)

    data = pack(50, "PARM", ["TimeUS", "Name", "Value"], "Q16sf", [(1, b"Q_ENABLE", 0.0), (1, b"INS_GYRO_FILTER", 20.0)])
    t = np.arange(1, 1001) * 0.1  # 10 Hz, the default of ArduPlane
    if bits:
        for i, (name, size, error, dmod) in enumerate((("PIDR", 20.0, 5.0, 0.7), ("PIDP", 10.0, 2.0, 1.0), ("PIDY", 0.0, 0.0, yaw))):
            data += pack(52 + i, name, ["TimeUS", "Tar", "Act", "P", "I", "D", "FF", "DFF", "Dmod"], "Qffffffff",
                         [(int(1e6 * x), size * np.sin(x), size * np.sin(x) - error * np.cos(x), 0.0, 0.0, 0.0, 0.0, 0.0, runs * (dmod if k != 500 else 0.5 * dmod))
                          for k, x in enumerate(t)])
    path.write_bytes(data)
    return path


def test_analyze_reads_a_plane_that_does_not_hover(tmp_path, capsys):
    """Before, the command stopped and told the user to set LOG_BITMASK bits. No bit gives a plane without VTOL the RATE message."""
    from ardumorph import cli

    p = plane_log(tmp_path / "plane.bin")
    cli.main(["analyze", str(p)])
    out = capsys.readouterr().out
    s = logs.summary(p)
    errors = {a["axis"]: a["tracking"]["rate_error_rms_deg_s"] for a in s["axes"] if "tracking" in a}
    assert errors == {"roll": pytest.approx(5.0 / np.sqrt(2), rel=0.02), "pitch": pytest.approx(2.0 / np.sqrt(2), rel=0.02)}
    assert "LOG_BITMASK" not in out and "SID_AXIS 22 (roll) or 23 (pitch)" in out
    assert "lowest Dmod roll 0.35, pitch 0.50\n" in out  # without the yaw rate controller, which does not run: it showed 0.00
    assert "yaw: the log has no rate controller on this axis" in out


def test_analyze_shows_the_yaw_rate_controller_of_a_plane_that_uses_it(tmp_path):
    s = logs.summary(plane_log(tmp_path / "plane.bin", yaw=1.0))
    assert s["dmod"]["yaw"] == 0.5 and "tracking" in s["axes"][2]


def test_a_plane_log_of_a_manual_flight_does_not_name_the_bits(tmp_path, capsys):
    """The log has the PID messages, but no controller ran. The command said that they are missing."""
    from ardumorph import cli

    cli.main(["analyze", str(plane_log(tmp_path / "plane.bin", runs=False))])
    out = capsys.readouterr().out
    assert "LOG_BITMASK" not in out and "Dmod" not in out and "did not run in this flight, as in the MANUAL mode" in out


def test_a_plane_log_without_the_pid_messages_names_the_bits(tmp_path):
    with pytest.raises(ValueError, match="no RATE or PIDR messages; set LOG_BITMASK"):
        logs.summary(plane_log(tmp_path / "plane.bin", bits=False))


@pytest.mark.parametrize("content", [b"", b'name = "quad10"\nframe = "quad_x"\n', b"\xfe\x09\x00" * 400])
def test_a_file_that_is_not_a_dataflash_log_is_named(tmp_path, content):
    """Before, a specification and an empty file told the user to change LOG_BITMASK."""
    p = tmp_path / "file.toml"
    p.write_bytes(content)
    with pytest.raises(ValueError, match="file.toml is not a dataflash log"):
        logs.summary(p)


def test_a_log_with_no_usable_data_is_an_error(monkeypatch):
    """Before, the Log tab showed "no gain cuts" for an empty file, and the same problem three times."""
    monkeypatch.setattr(logs, "read", lambda path, types: {})

    def nothing(path, axis, window=None):
        raise ValueError("the log has no RATE messages")

    monkeypatch.setattr(logs, "axis_data", nothing)
    with pytest.raises(ValueError, match="no RATE messages"):
        logs.summary("x.bin")


def test_the_summary_keeps_the_good_axes_when_one_axis_has_a_problem(tmp_path, monkeypatch):
    """`ardumorph analyze` stops at the first problem. The app shows the other axes too."""
    zero = np.zeros(4)
    monkeypatch.setattr(logs, "read", lambda path, types: {
        "PIDR": {"t": zero, "Dmod": np.ones(4)}, "PIDP": {"t": zero, "Dmod": np.array([1, 0.4, 1, 1])}, "PIDY": {"t": zero},
        "SIDS": {"t": np.array([1.0, 2.0]), "Ax": np.array([10, 10]), "FSt": np.ones(2), "FSp": np.ones(2)}})
    monkeypatch.setattr(logs, "axis_data", lambda path, axis, window=None: axis)
    monkeypatch.setattr(logs, "tracking", lambda data: {"rate_error_rms_deg_s": 1.0})
    s = logs.summary("x.bin")
    assert s["dmod"] == {"roll": 1.0, "pitch": 0.4} and s["guard"] == s["surfaces"] == []
    assert "2 chirps on roll" in s["axes"][0]["problem"]
    assert [a["axis"] for a in s["axes"] if "tracking" in a and "problem" not in a] == ["pitch", "yaw"]


def transition_log(path, end="Transition failed, exceeded time limit", cruise=12.0, sensor=0, reached=13.2, start="Transition started airspeed 1.0"):
    """A Plane log with one transition from 20 s to 30 s: the airspeed goes up to reached. It is 25 m/s after the end, and in a flight before."""
    def pack(num, name, cols, codes, rows):
        rs = struct.Struct("<" + codes)
        fmt = codes.replace("64s", "Z").replace("16s", "N")  # the dataflash codes of the text fields
        head = struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, num, 3 + rs.size, name.encode(), fmt.encode(), ",".join(cols).encode())
        return head + b"".join(b"\xa3\x95" + bytes([num]) + rs.pack(*r) for r in rows)

    us = [int(1e5 * k) for k in range(1, 401)]
    speed = [25.0 if u < 10e6 else 0.0 if u < 20e6 else min(reached, 2.0 * (u - 20e6) / 1e6) if u <= 30e6 else 25.0 for u in us]
    names = {"AIRSPEED_MIN": 15.0, "AIRSPEED_CRUISE": cruise, "ARSPD_TYPE": float(sensor), "Q_ENABLE": 1.0}
    path.write_bytes(
        pack(50, "PARM", ["TimeUS", "Name", "Value"], "Q16sf", [(1, k.encode(), v) for k, v in names.items()])
        + pack(51, "MSG", ["TimeUS", "Message"], "Q64s", [(20_000_000, start.encode()), (30_000_000, end.encode())])
        + pack(52, "CTUN", ["TimeUS", "As"], "Qf", list(zip(us, speed)))
        + pack(53, "GPS", ["TimeUS", "Spd"], "Qf", [(u, 1.2 * v) for u, v in zip(us, speed)]))
    return path


def test_analyze_tells_why_a_transition_failed(tmp_path, capsys):
    """A tiltrotor that stopped at 13.2 m/s with AIRSPEED_MIN = 15: the firmware landed it after Q_TRANS_FAIL seconds.
    Before, the analysis said nothing about it. This log has no rate controller data: the transition alone is of use."""
    from ardumorph import cli

    p = transition_log(tmp_path / "failed.bin")
    found, = logs.summary(p)["transitions"]
    assert found["t"] == pytest.approx(20.0) and found["seconds"] == pytest.approx(10.0)
    assert found["airspeed"] == pytest.approx(13.2, abs=0.01) and found["ground_speed"] == pytest.approx(15.84, abs=0.01)
    with pytest.raises(SystemExit, match="no RATE"):  # after the transition, the command tells that the rate data is missing
        cli.main(["analyze", str(p)])
    out = capsys.readouterr().out
    assert "transition at 20.0 s: failed after 10.0 s. The airspeed reached 13.2 m/s. The transition ends only above AIRSPEED_MIN (15 m/s)." in out
    assert "AIRSPEED_CRUISE (12 m/s) is not above AIRSPEED_MIN." in out
    assert "no airspeed sensor" in out and "15.8 m/s" in out


def test_a_transition_message_names_only_the_true_causes(tmp_path):
    """With an airspeed sensor and AIRSPEED_CRUISE above AIRSPEED_MIN, only the low airspeed is left."""
    found, = logs.summary(transition_log(tmp_path / "sensor.bin", cruise=18.0, sensor=1))["transitions"]
    assert "sensor" not in found["why"] and "AIRSPEED_CRUISE" not in found["why"] and "13.2 m/s" in found["why"]


def test_a_transition_without_the_assistance_is_found(tmp_path):
    """The firmware sends "Transition started" only when Q assist is active. With Q_ASSIST_SPEED = -1 it sends "Transition airspeed wait"
    (SLT_Transition::update). Before, the analysis said nothing about such a failed transition."""
    found, = logs.summary(transition_log(tmp_path / "wait.bin", start="Transition airspeed wait"))["transitions"]
    assert found["t"] == pytest.approx(20.0) and "13.2 m/s" in found["why"]


def test_a_transition_with_sufficient_airspeed_names_the_assistance(tmp_path):
    """The firmware does not end a transition while the assistance is active, at any airspeed. Before, the text said that 17 m/s was too low
    for AIRSPEED_MIN = 15."""
    found, = logs.summary(transition_log(tmp_path / "assist.bin", cruise=18.0, sensor=1, reached=17.0))["transitions"]
    assert "only above" not in found["why"] and "lower AIRSPEED_MIN" not in found["why"]
    assert "17.0 m/s, above AIRSPEED_MIN (15 m/s)" in found["why"] and "Q_ASSIST_SPEED" in found["why"]


def test_a_good_transition_gives_no_message(tmp_path, monkeypatch):
    p = transition_log(tmp_path / "good.bin", end="Transition airspeed reached 15.1", reached=15.1)
    assert logs._transitions(p) == []


def test_the_reader_in_parts_with_sync_bytes_in_the_data(tmp_path, monkeypatch):
    """Arrays of 32 numbers (ISBD), a sync sequence in the data of a message, garbage between messages, a cut last message."""
    head = lambda number, size, name, codes, columns: struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, number, size + 3, name, codes, columns)
    x = np.random.default_rng(0).integers(-3000, 3000, (300, 3, 32)).astype("<i2")
    x[::3, 1, 5] = struct.unpack("<h", b"\xa3\x95")[0]
    x[::3, 1, 6] = 40  # the number of ISBD: these three bytes look like the start of a message
    body = b"".join(b"\xa3\x95" + bytes([40]) + struct.pack("<QHH", 1000 * i, 7, i % 32) + x[i].tobytes() + b"\0junk" * (i % 50 == 0) for i in range(300))
    data = head(40, 204, b"ISBD", b"QHHaaa", b"TimeUS,N,seqno,x,y,z") + body + b"\xa3\x95" + bytes([40]) + b"\0" * 50
    for block in (1 << 25, 1000, 211):
        monkeypatch.setattr(logs, "BLOCK", block, raising=False)
        path = tmp_path / f"{block}.bin"
        path.write_bytes(data)
        table = logs.read(path, ("ISBD",))["ISBD"]
        assert np.allclose(table["t"], np.arange(300) * 1e-3)
        assert (table["seqno"] == np.arange(300) % 32).all()
        for axis, name in enumerate("xyz"):
            assert (table[name] == x[:, axis]).all()
    assert table.get("Q") is None and "x" in table


def test_bytes_that_look_like_a_format_row_do_not_change_the_messages(tmp_path):
    """From a SITL log: raw gyro data had the bytes of an FMT row for message 41 with a wrong length, and sync bytes after it. The
    reader then lost each message that came after a message 41."""
    head = lambda number, size, name, codes, columns: struct.pack("<2sBBB4s16s64s", b"\xa3\x95", 128, number, size + 3, name, codes, columns)
    x = np.random.default_rng(0).integers(1, 200, (300, 192)).astype("u1")
    x[200, 7:12] = 0xA3, 0x95, 128, 41, 141
    x[200, 96:98] = 0xA3, 0x95
    rows = [b"\xa3\x95" + bytes([40]) + struct.pack("<QHH", 1000 * i, 7, i % 32) + x[i].tobytes()
            + b"".join(b"\xa3\x95" + bytes([number]) + struct.pack("<Qf", 1000 * i, i) for number in (41, 42)) for i in range(300)]
    path = tmp_path / "a.bin"
    path.write_bytes(head(40, 204, b"ISBD", b"QHHaaa", b"TimeUS,N,seqno,x,y,z") + head(41, 12, b"RCIN", b"Qf", b"TimeUS,C1") + head(42, 12, b"RCOU", b"Qf", b"TimeUS,C1") + b"".join(rows))
    out = logs.read(path, ("ISBD", "RCIN", "RCOU"))
    assert [len(out[name]["t"]) for name in ("ISBD", "RCIN", "RCOU")] == [300, 300, 300]


def test_a_crossing_that_noise_hides_is_not_an_infinite_margin():
    """A bin with low coherence is NaN. At the phase crossing, the gain margin was infinite: it is not measured."""
    loop = true_loop(np.geomspace(3.0, 90.0, 60))
    pm, gm = logs.margins(loop)
    at = int(np.flatnonzero((loop.imag[:-1] * loop.imag[1:] < 0) & (loop.real[1:] < 0))[0])
    for hidden in (slice(at, at + 1), slice(at - 1, at + 3)):
        x = loop.copy()
        x[hidden] = np.nan
        assert logs.margins(x)[0] == pm and np.isnan(logs.margins(x)[1])
    at = int(np.flatnonzero((np.abs(loop[:-1]) > 1) & (np.abs(loop[1:]) < 1))[0])
    x = loop.copy()
    x[at - 1:at + 2] = np.nan
    assert np.isnan(logs.margins(x)[0]) and logs.margins(x)[1] == gm
    x = loop.copy()
    x[5] = x[-1] = np.nan  # not at a crossing
    assert logs.margins(x) == (pm, gm)
