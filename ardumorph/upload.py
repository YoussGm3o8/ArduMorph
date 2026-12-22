"""Load ardumorph.param and ardumorph.lua into a flight controller over MAVLink (USB, telemetry radio or network)."""

import re
import time
from pathlib import Path

SCRIPT_START = 30.0  # s, longest wait for the start of the script after the last reboot
SCRIPT_DIRS = ("/APM/scripts", "scripts")  # ChibiOS boards (SD card), then SITL
REBOOTS = 3  # parameters such as SCR_ENABLE, INS_HNTCH_ENABLE and Q_ENABLE add more parameters after a reboot


def read_param_file(path) -> dict:
    """NAME,value lines (Mission Planner); text after # is a comment."""
    values = {}
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        line = line.split("#")[0].strip()
        if line:
            name, value = re.split(r"\s*,\s*|\s+", line)[:2]
            values[name] = float(value)
    return values


def _connect(device, baud, timeout=60.0):
    from pymavlink import mavutil

    end = time.time() + timeout
    while True:
        m = None
        try:
            m = mavutil.mavlink_connection(device, baud=baud, source_system=254)
            if _autopilot_heartbeat(m, 10.0):
                return m
        except OSError:
            pass
        if m is not None:
            m.close()  # also after an error of the link: an open serial port refuses the next try
        if time.time() > end:
            raise RuntimeError(f"no heartbeat from {device}")
        time.sleep(2)


def _autopilot_heartbeat(m, timeout) -> bool:
    """Wait for the heartbeat of the flight controller and target it. A ground station or a companion computer on the same
    link also sends heartbeats with MAV_AUTOPILOT_INVALID (8), a gimbal or a camera with GENERIC (0): only ArduPilot (3) is the target."""
    end = time.time() + timeout
    while time.time() < end:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=max(0.1, end - time.time()))
        if hb is not None and hb.autopilot == 3:
            m.target_system, m.target_component = hb.get_srcSystem(), hb.get_srcComponent()
            return True
    return False


def _ours(m, msg) -> bool:
    """The message is from the flight controller that the link targets, not from another system or component on the link."""
    return (msg.get_srcSystem(), msg.get_srcComponent()) == (m.target_system, m.target_component)


def _same(a, b) -> bool:
    return abs(a - b) <= 1e-5 * max(1.0, abs(b))  # PARAM_VALUE is a float32


def _set(m, name, value, tries=3, wait=1.5):
    """The value that the vehicle answers, or None: an unknown name gets no answer. A PARAM_VALUE with the old value (sent
    before the set and still in the buffer) or from another system is not the answer: the answer is the first value that
    matches, else the last value from the vehicle in the wait (the value that it keeps)."""
    for _ in range(tries):
        if m.motors_armed():  # the parameter list and the sets take minutes on a radio link
            raise RuntimeError("the vehicle is armed: disarm it and upload again")
        m.param_set_send(name, value)
        seen, end = None, time.time() + wait
        while time.time() < end:
            ack = m.recv_match(type="PARAM_VALUE", condition=f"PARAM_VALUE.param_id=='{name}'", blocking=True,
                               timeout=max(0.05, end - time.time()))
            if ack is None:
                break
            if _ours(m, ack):
                if _same(ack.param_value, value):
                    return ack.param_value
                seen = ack.param_value
        if seen is not None:
            return seen
    return None


def _param_values(m, timeout=60.0, quiet=3.0):
    """The parameters that the firmware has now, name -> value (PARAM_REQUEST_LIST), or None when the list is not complete.
    A radio link can lose messages: the lost entries are asked for by index. Not with a second full list: the vehicle would still
    send its old values while the upload sets the new ones."""
    names, count = {}, None  # index -> (name, value)

    def collect(wait, wanted=None):
        nonlocal count
        last = time.time()
        while time.time() < end and time.time() - last < wait:
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg is None or not _ours(m, msg) or msg.param_index >= msg.param_count:  # 65535: the answer to a set
                continue
            last, count = time.time(), msg.param_count
            names[msg.param_index] = (msg.param_id, msg.param_value)
            if len(names) >= count or (wanted and wanted <= names.keys()):
                return

    end = time.time() + timeout
    m.param_fetch_all()
    collect(quiet)
    end, silent = time.time() + timeout, 0
    while time.time() < end and silent < 3:
        lost = [i for i in range(count or 0) if i not in names][:20]  # the firmware queues 20 requests
        if not lost:
            break
        before = len(names)
        for i in lost:
            m.param_fetch_one(i)
        collect(1.0, set(lost))
        silent = 0 if len(names) > before else silent + 1
    return dict(names.values()) if count and len(names) >= count else None


def _backup(current, folder, log):
    """Write all parameters of the vehicle to folder/backup_<time>.param (Mission Planner format) and return the path."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"backup_{time.strftime('%Y%m%d_%H%M%S')}.param"
    path.write_text("".join(f"{name},{current[name]:.9g}\n" for name in sorted(current)), encoding="utf-8", newline="\n")
    log(f"backup of {len(current)} parameters: {path}")
    return str(path)


def _changes(current, values) -> list[list]:
    """[name, old, new] for each value that differs. old is None for a name that the firmware does not have yet."""
    return [[name, current.get(name), new] for name, new in values.items() if name not in current or not _same(current[name], new)]


def _battery_warning(current, values) -> list[str]:
    voltage = [n for n in ("MOT_BAT_VOLT_MAX", "Q_M_BAT_VOLT_MAX") if values.get(n, 0) > 0]
    if voltage and values.get("BATT_MONITOR", current.get("BATT_MONITOR")) == 0:
        return [f"BATT_MONITOR is 0 and the tune sets {voltage[0]}: the voltage compensation does not work without a battery monitor"]
    return []


def _reboot(m, device, baud):
    from pymavlink import mavutil

    m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
    time.sleep(1)
    m.close()
    time.sleep(3)
    return _connect(device, baud)


def _script_runs(m) -> bool:
    """True when the vehicle has AMRF_ENABLE: ardumorph.lua makes this parameter when it starts."""
    end = time.time() + SCRIPT_START
    while time.time() < end:
        m.param_fetch_one("AMRF_ENABLE")
        ack = m.recv_match(type="PARAM_VALUE", condition="PARAM_VALUE.param_id=='AMRF_ENABLE'", blocking=True, timeout=1.0)
        if ack is not None and _ours(m, ack):
            return True
    return False


def _put_script(m, text: str, log) -> str:
    """Write ardumorph.lua with MAVFTP. Returns the remote path."""
    import tempfile

    from pymavlink import mavftp

    with tempfile.NamedTemporaryFile("w", suffix=".lua", delete=False, encoding="utf-8", newline="\n") as f:
        f.write(text)
    try:
        for folder in SCRIPT_DIRS:
            ftp = mavftp.MAVFTP(m, m.target_system, m.target_component)
            ftp.cmd_mkdir([folder])
            ftp.process_ftp_reply("CreateDirectory", timeout=6)  # an existing folder gives an error: no problem
            ftp.cmd_put([f.name, f"{folder}/ardumorph.lua"])
            if ftp.process_ftp_reply("CreateFile", timeout=30).return_code == 0:
                return f"{folder}/ardumorph.lua"
            log(f"no write to {folder}, next folder")
    finally:
        Path(f.name).unlink(missing_ok=True)
    raise RuntimeError("the script was not written: put ardumorph.lua on the SD card in APM/scripts by hand")


# A parameter that the firmware must not see before others, which exist only after a reboot. Q_FRAME_CLASS 10 with
# Q_TILT_TYPE still 0 makes ArduPlane save Q_TAILSIT_ENABLE = 1 at the next boot (Tailsitter::setup), and a bicopter
# tiltrotor then stops with a config error.
WAIT = {"Q_FRAME_CLASS": ("Q_TILT_TYPE",)}


def upload(out_dir, device, baud=115200, log=print, backup_dir=None, dry_run=False) -> dict:
    """Set every parameter of out_dir/ardumorph.param, write out_dir/ardumorph.lua, and reboot. The vehicle must be disarmed.
    Before the first set, all parameters of the vehicle go to backup_dir (default out_dir) and the changes go to the log.
    dry_run: only the backup and the log, nothing is set, no script, no reboot. The result then has the name of the script and "changes": [[name, old or None, new]].
    Returns {"set": n, "script": remote path or None, "backup": path or None, "warnings": [text]}."""
    out = Path(out_dir)
    values = read_param_file(out / "ardumorph.param")
    script = out / "ardumorph.lua"
    m, backup = _connect(device, baud), None
    try:
        if m.motors_armed():
            raise RuntimeError("the vehicle is armed: disarm before the upload")
        missing, wrong = list(values), {}
        for attempt in range(REBOOTS + 1):
            # a name that the firmware does not have yet gets no answer: the list skips the 3 waits for each before the reboot.
            # Only before it: just after a reboot the list is short (ArduPlane SITL 4.7.3: 1497 of 1651, no SCR_HEAP_SIZE).
            names = None
            if attempt == 0:
                if hasattr(m, "param_fetch_all"):
                    names = _param_values(m)
                if names is not None:
                    backup, warnings = _backup(names, backup_dir or out, log), _battery_warning(names, values)
                    changes = _changes(names, values)
                    for name, old, new in changes:
                        log(f"{name}: {new:g}" if old is None else f"{name}: {old:g} -> {new:g}")
                elif dry_run:
                    raise RuntimeError("the vehicle did not send its full parameter list: try again, or use USB")
                else:
                    backup, warnings = None, ["no backup: the vehicle did not send its full parameter list"]
                for text in warnings:
                    log(f"warning: {text}")
                if dry_run:
                    m.close()
                    if script.is_file():
                        log("an upload also writes ardumorph.lua")
                    return {"set": 0, "script": script.name if script.is_file() else None, "backup": backup, "warnings": warnings, "changes": changes}
            answers = {name: _set(m, name, values[name]) if names is None or name in names else None
                       for name in missing if name not in WAIT}
            for name in WAIT.keys() & missing:  # after the others of this pass: it waits while one of its own is unset
                ready = all(answers.get(other, 0) is not None for other in WAIT[name] if other in values)
                answers[name] = _set(m, name, values[name]) if ready and (names is None or name in names) else None
            missing = [name for name, a in answers.items() if a is None]
            wrong |= {name: a for name, a in answers.items() if a is not None and not _same(a, values[name])}
            log(f"set {len(values) - len(missing)} of {len(values)} parameters")
            if not missing or attempt == REBOOTS:
                break
            log(f"{len(missing)} parameters need a reboot first ({', '.join(missing[:4])}{', ...' if len(missing) > 4 else ''})")
            m = _reboot(m, device, baud)
        if missing or wrong:
            raise RuntimeError(f"the firmware does not have {len(missing)} parameters ({', '.join(missing)}); "
                               f"{len(wrong)} have another value ({', '.join(f'{n} = {a:g}' for n, a in wrong.items())})")
        remote = None
        if script.is_file():
            remote = _put_script(m, script.read_text(encoding="utf-8"), log)
            log(f"wrote {remote}")
        m = _reboot(m, device, baud)  # the script and the reboot-only parameters start
        if remote and not _script_runs(m):
            warnings.append("ardumorph.lua did not start, so do not fly this tune. Read the messages of the vehicle in the ground station, "
                            "for example \"Insufficent memory loading\"")
            log(f"warning: {warnings[-1]}")
        else:
            log("rebooted: the vehicle is ready")
        m.close()
        return {"set": len(values), "script": remote, "backup": backup, "warnings": warnings}
    except BaseException as error:
        m.close()  # the current link (a reboot makes a new one): the serial port is free for the next try
        if backup and isinstance(error, RuntimeError):
            raise RuntimeError(f"{error}. The old parameters are in {backup}") from error
        raise
