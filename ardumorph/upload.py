"""Load ardumorph.param and ardumorph.lua into a flight controller over MAVLink (USB, telemetry radio or network)."""

import ctypes
import json
import os
import re
import time
from pathlib import Path

SCRIPT_START = 30.0  # s, longest wait for the start of the script after the last reboot
SCRIPT_DIRS = ("/APM/scripts", "scripts")  # ChibiOS boards (SD card), then SITL
NOT_FOUND = 10  # MAVFTP error code: no such file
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


def _tune_id(text: str) -> str | None:
    """The tune ID in the first line of ardumorph.param or ardumorph.lua (export.files), or None: a file of an older version or a hand-made one."""
    found = re.match(r"(?:#|--) ArduMorph tune (\w+)", text)
    return found[1] if found else None


def _check_same_tune(folder: Path, script: bytes):
    """Stop when ardumorph.lua is from another tune than ardumorph.param: it would fly the gains and the mixer of another vehicle. An undo folder
    has the old values of a vehicle and no ID in ardumorph.param."""
    tune = _tune_id((folder / "ardumorph.param").read_text(encoding="utf-8"))
    if tune and tune != _tune_id(script.decode("utf-8", "replace")):
        raise RuntimeError("ardumorph.lua and ardumorph.param in this folder are from two different tunes: export the tune again to an empty folder")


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
    return ctypes.c_float(a).value == ctypes.c_float(b).value  # PARAM_SET and PARAM_VALUE are float32


def _set(m, name, value, tries=3, wait=1.5):
    """The value that the vehicle answers, or None: an unknown name gets no answer. A PARAM_VALUE with the old value (sent
    before the set and still in the buffer) or from another system is not the answer: the answer is the first value that
    matches, else the last value from the vehicle after all tries (the value that it keeps)."""
    seen = None
    for _ in range(tries):
        if m.motors_armed():  # the parameter list and the sets take minutes on a radio link
            raise RuntimeError("the vehicle is armed: disarm it and upload again")
        m.param_set_send(name, value)
        end = time.time() + wait
        while time.time() < end:
            ack = m.recv_match(type="PARAM_VALUE", condition=f"PARAM_VALUE.param_id=='{name}'", blocking=True,
                               timeout=max(0.05, end - time.time()))
            if ack is None:
                break
            if _ours(m, ack):
                if _same(ack.param_value, value):
                    return ack.param_value
                seen = ack.param_value
    return seen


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


def _list_after_reboot(m, names):
    """The parameter list when it has all these names: just after a reboot it is short, and complete for its own count. A name can also be gone
    because its function is off since the last boot: after 30 s the last list counts."""
    end, values = time.time() + 30, None
    names = {name for name in names if not name.startswith("AMRF_")}  # these come only when the script runs
    while time.time() < end and not (values and names <= values.keys()):
        time.sleep(1)
        values = _param_values(m) or values
    if values is None:
        raise RuntimeError("the vehicle did not send its full parameter list after a restart: try again, or use USB")
    return values


def _vehicle_id(m) -> str:
    """The ID of the board in hex (AUTOPILOT_VERSION uid2 or uid), or "" when the vehicle does not tell it."""
    for _ in range(3):
        m.mav.command_long_send(m.target_system, m.target_component, 512, 0, 148, 0, 0, 0, 0, 0, 0)  # MAV_CMD_REQUEST_MESSAGE, AUTOPILOT_VERSION
        while (msg := m.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=1.5)) is not None:
            if _ours(m, msg):
                uid = bytes(getattr(msg, "uid2", []))
                return uid.hex() if any(uid) else f"{msg.uid:016x}" if msg.uid else ""
    return ""


def _known_id(m) -> str:
    """The ID of the board. Without it, a retry of a failed upload could save a mix of two tunes as the old values."""
    if vehicle := _vehicle_id(m):
        return vehicle
    raise RuntimeError("the ID of the vehicle did not arrive: try again, or use USB")


def vehicle_id(device, baud=115200) -> str:
    m = _connect(device, baud)
    try:
        return _known_id(m)
    finally:
        m.close()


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


def _saved_gains(script: str) -> dict:
    """The saved values of the parameters that this ardumorph.lua sets in RAM (mass schedule, feel dial): DATA.low and DATA.input_tc, as in
    ardumorph.param. Not the vertical gains of a script for one mass and one airspeed: it does not set them, and the firmware learns the hover throttle."""
    fixed = re.search(r"^    speed = \{\}", script, re.M)
    tables = [dict(re.findall(r"(\w+) = (-?[\d.e+-]+)", row)) for row in re.findall(r"^    (?:low|high) = \{(.*)\}", script, re.M)]
    if len(tables) != 2:
        return {}
    low, high = tables
    saved = {name: value for name, value in low.items() if high.get(name) != value or not fixed or not name.endswith(("_THST_HOVER", "_D_ACC_P", "_D_ACC_I"))}
    tc = re.search(r'^    input_tc = ([\d.e+-]+),(?s:.*?)input_tc = "(\w+)"', script, re.M)
    if tc:
        saved[tc[2]] = tc[1]
    return {name: float(value) for name, value in saved.items()}


def _write(path, text):
    """All of the text or the old file: a program that stops here does not leave a part of a file."""
    new = path.with_suffix(".new")
    new.write_text(text, encoding="utf-8", newline="\n")
    os.replace(new, path)


def _undo_info(folder, warn=lambda _text: None) -> dict | None:
    """undo.json of an undo folder, or None: {"vehicle": ID of the board, "when": time of the last try, "finished": the upload is complete,
    "absent": names that the firmware did not have, "undoes": the undo folder that this upload loads, or None, "script": the upload writes or replaces one,
    "state": {name: old value} of the parameters of ardumorph.lua that the upload changed}."""
    path = Path(folder) / "undo.json"
    try:
        info = json.loads(path.read_text(encoding="utf-8"))
        return ({key: info[key] for key in ("vehicle", "when", "finished", "absent", "undoes", "script")}
                | {"state": {name: float(info["state"][name]) for name in ("AMRF_ENABLE", "AMRF_OSC") if name in info.get("state", {})}})
    except FileNotFoundError:
        return None
    except (OSError, ValueError, KeyError, TypeError):
        warn(f"{path} is damaged: ArduMorph ignores this undo folder")
        return None


def undo_folders(folder, vehicle=None, warn=lambda _text: None) -> list:
    """(path, undo.json) of each upload to this vehicle (None: to all), the newest last."""
    found = [(path.parent, _undo_info(path.parent, warn)) for path in Path(folder).glob("undo_*/undo.json")]
    return sorted(((path, info) for path, info in found if info and (vehicle is None or info["vehicle"] == vehicle)), key=lambda x: (x[1]["when"], x[0]))


def _save_undo(current, values, script, writes, folder, vehicle, undoes, failed, kept) -> tuple:
    """Write folder/undo_<time>/: ardumorph.param with the old values of the parameters that the upload changes, the old ardumorph.lua when
    there is one, and undo.json. An upload of this folder is the undo.
    writes: this upload has a script. failed: [(path, undo.json)] of an upload that did not finish, with the old values kept. This upload continues it: they stay, and only names
    that are not there come in. Returns (path, undo.json)."""
    now = time.localtime()
    if failed:
        path, info = failed[0]
        undoes = undoes if undoes == info["undoes"] else None  # a second run of undoes does not take back two different uploads
    else:
        while (path := Path(folder) / f"undo_{time.strftime('%Y%m%d_%H%M%S', now)}").exists():
            time.sleep(0.2)  # the folder of another vehicle in the same second
            now = time.localtime()
        path.mkdir(parents=True)
        info = {"vehicle": vehicle, "absent": []}
        if script is not None:
            (path / "ardumorph.lua").write_bytes(script)
    added = {name: old for name, old, _ in _changes(current, values) if name not in kept and name not in info["absent"]}
    info["absent"] += [name for name, old in added.items() if old is None]
    _write(path / "ardumorph.param", "".join(f"{name},{old:.9g}\n" for name, old in (kept | added).items() if old is not None))
    info |= {"when": time.strftime("%Y-%m-%d %H:%M:%S", now), "finished": False, "undoes": undoes, "script": writes or script is not None or info.get("script", False)}
    _write(path / "undo.json", json.dumps(info))
    return path, info


def _battery_warning(current, values) -> list[str]:
    voltage = [n for n in ("MOT_BAT_VOLT_MAX", "Q_M_BAT_VOLT_MAX") if values.get(n, 0) > 0]
    if voltage and values.get("BATT_MONITOR", current.get("BATT_MONITOR")) == 0:
        return [f"BATT_MONITOR is 0 and the tune sets {voltage[0]}: the voltage compensation does not work without a battery monitor"]
    return []


# Parameters that change the loops of a multirotor and that a tune of ArduMorph does not write: what is left of an earlier setup -> 0
RESET = ("FSTRATE_ENABLE", "ATC_RAT_RLL_FF", "ATC_RAT_PIT_FF", "ATC_RAT_YAW_FF", "Q_A_RAT_RLL_FF", "Q_A_RAT_PIT_FF", "Q_A_RAT_YAW_FF")
CHIRP_OSC = 1000.0  # AMRF_OSC above this is that of a chirp flight (docs/flight-test.md: 1000000). A user can set a lower one for a vehicle with much vibration


def _check_firmware(current, values):
    """Stop before the first set when the tune is for another firmware: the sets that the firmware knows would stay."""
    plane, heli = "Q_ENABLE" in current, any(name.startswith("H_") for name in current)
    for_plane = "Q_ENABLE" in values or "RLL_RATE_P" in values
    for_heli = values.get("FRAME_CLASS") in (6, 11, 13) and not for_plane
    has, needs = ("ArduPlane" if plane else "ArduCopter-Heli" if heli else "ArduCopter"), ("ArduPlane" if for_plane else "ArduCopter-Heli" if for_heli else "ArduCopter")
    if ("ATC_RAT_RLL_P" in values or for_plane) and has != needs:
        raise RuntimeError(f"this tune is for {needs}, and the vehicle has {has}: install the {needs} 4.7 firmware, or connect the right vehicle")


def _leftovers(current, values) -> tuple[dict, list[str]]:
    """({name: 0} of the old parameters that the upload resets, warnings)."""
    if not {"ATC_RAT_RLL_P", "Q_A_RAT_RLL_P", "RLL_RATE_P"} & values.keys():
        return {}, []
    heli = values.get("FRAME_CLASS") in (6, 11, 13)  # its loops use the feedforward
    reset = {} if heli else {name: 0.0 for name in RESET if name not in values and current.get(name, 0) != 0}
    second = current.get("INS_HNTC2_ENABLE", 0) != 0 and "INS_HNTC2_ENABLE" not in values
    return reset, ["INS_HNTC2_ENABLE is 1: the tune does not include the delay of a second notch filter. Set it to 0, or look at the margins in the log of the first flight"] * second


def _state_changes(current, script: bytes | None, undo: dict | None) -> list[list]:
    """[[name, old, new]] of the parameters of ardumorph.lua. The flight controller keeps AMRF_ENABLE = 0 (AutoTune and QuickTune save it) and a
    high AMRF_OSC (the chirp procedure): with them, a new tune flies with no mass schedule or no oscillation guard. undo: the values that an undo brings back."""
    if script is None:
        return []
    wanted = undo
    if wanted is None:
        osc = re.search(rb"\bosc\s*=\s*([0-9.]+)", script)
        wanted = {"AMRF_ENABLE": 1.0} | ({"AMRF_OSC": float(osc[1])} if osc and current.get("AMRF_OSC", 0) >= CHIRP_OSC else {})
    return [[name, current[name], value] for name, value in wanted.items() if name in current and not _same(current[name], value)]


def _script_state(m, script: bytes, undo: dict | None, log) -> tuple[dict, list[str]]:
    """Make the changes of _state_changes when the script runs. Returns ({name: old value}, warnings)."""
    current, warnings = {}, []
    for name in ("AMRF_ENABLE", "AMRF_OSC"):
        for _ in range(3):
            m.param_fetch_one(name)
            ack = m.recv_match(type="PARAM_VALUE", condition=f"PARAM_VALUE.param_id=='{name}'", blocking=True, timeout=2.0)
            if ack is not None and _ours(m, ack):
                current[name] = ack.param_value
                break
        else:
            warnings.append(f"{name} could not be read: examine it before you fly this tune")
    changes = _state_changes(current, script, undo)
    for name, was, value in changes:
        answer = _set(m, name, value)
        if answer is None or not _same(answer, value):
            warnings.append(f"{name} could not be set to {value:g}: do not fly this tune before it has this value")
        else:
            log(f"{name}: {was:g} -> {value:g} ({'the value before the upload' if undo else 'saved by AutoTune, QuickTune or a chirp test'})")
    return {name: was for name, was, _ in changes}, warnings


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


def _old_script(m):
    """(remote path, content in bytes) of the ardumorph.lua that the vehicle has, or (None, None)."""
    from pymavlink import mavftp

    ftp = mavftp.MAVFTP(m, m.target_system, m.target_component)  # one: a new one takes a repeated answer to the last question as its own
    for folder in SCRIPT_DIRS:
        remote, got = f"{folder}/ardumorph.lua", []
        ftp.cmd_get([remote], callback=got.append)  # a BytesIO of the complete file, or None
        code = ftp.process_ftp_reply("OpenFileRO", timeout=120).return_code
        if got and got[0] is not None:
            return remote, got[0].getvalue()
        if code != NOT_FOUND:
            raise RuntimeError(f"cannot read {remote} on the vehicle (MAVFTP error {int(code)})")
    return None, None


def _remove_script(m, remote):
    from pymavlink import mavftp

    for _ in range(3):  # a lost answer: the next try finds no file
        if mavftp.MAVFTP(m, m.target_system, m.target_component).cmd_rm([remote]).return_code in (0, NOT_FOUND):
            return
    raise RuntimeError(f"{remote} was not removed: remove it from the SD card by hand")


def _put_script(m, script: bytes, log, folders=SCRIPT_DIRS) -> str:
    """Write ardumorph.lua with MAVFTP. Returns the remote path."""
    import tempfile

    from pymavlink import mavftp

    with tempfile.NamedTemporaryFile(suffix=".lua", delete=False) as f:
        f.write(script)
    try:
        for folder in folders:
            ftp = mavftp.MAVFTP(m, m.target_system, m.target_component)
            ftp.cmd_mkdir([folder])
            ftp.process_ftp_reply("CreateDirectory", timeout=6)  # an existing folder gives an error: no problem
            ftp.cmd_put([f.name, f"{folder}/ardumorph.lua"])
            if ftp.process_ftp_reply("CreateFile", timeout=120).return_code == 0:
                return f"{folder}/ardumorph.lua"
            log(f"no write to {folder}, next folder")
    finally:
        Path(f.name).unlink(missing_ok=True)
    raise RuntimeError("the script was not written: put ardumorph.lua on the SD card in APM/scripts by hand")


# A parameter that the firmware must not see before others, which exist only after a reboot. Q_FRAME_CLASS 10 with
# Q_TILT_TYPE still 0 makes ArduPlane save Q_TAILSIT_ENABLE = 1 at the next boot (Tailsitter::setup), and a bicopter
# tiltrotor then stops with a config error.
WAIT = {"Q_FRAME_CLASS": ("Q_TILT_TYPE",)}


def upload(out_dir, device, baud=115200, log=print, backup_dir=None, dry_run=False, vehicle_id=None) -> dict:
    """Set every parameter of out_dir/ardumorph.param, write out_dir/ardumorph.lua, and reboot. The vehicle must be disarmed.
    The vehicle ends with the script of out_dir, or with none: without out_dir/ardumorph.lua, an old one on the vehicle is removed.
    Before the first set, all parameters of the vehicle go to backup_dir (default out_dir) and the changes go to the log. A folder
    undo_<time> there gets the old values of the changed parameters and the old script: an upload of that folder is the undo.
    After an upload that did not finish, the next one to this vehicle continues its undo folder: the undo goes back to before the first try.
    vehicle_id: the "vehicle" of the dry run that the user approved. Another board on the same port is an error.
    dry_run: only the backup and the log, nothing is set, no script, no reboot. The result then has the name of the script and "changes": [[name, old or None, new]].
    Returns {"set": n, "script": remote path or None, "removed": remote path of the script that is removed or None, "backup": path or None,
    "undo": path or None, "warnings": [text]}."""
    out = Path(out_dir)
    values = read_param_file(out / "ardumorph.param")
    script = (out / "ardumorph.lua").read_bytes() if (out / "ardumorph.lua").is_file() else None
    if script is not None:
        _check_same_tune(out, script)
    m, backup, undo, state = _connect(device, baud), None, None, "Nothing was set"  # state: what an error leaves on the vehicle
    try:
        if m.motors_armed():
            raise RuntimeError("the vehicle is armed: disarm before the upload")
        vehicle, warnings = _known_id(m), []
        if vehicle_id not in (None, vehicle):
            raise RuntimeError("this is not the vehicle of the comparison: compare again")
        info = _undo_info(out, warnings.append)
        folder = Path(backup_dir or (out.parent if info else out))
        if info and info["vehicle"] != vehicle:
            warnings.append("this undo folder is from another vehicle: check its values")
        earlier = undo_folders(folder, vehicle, warnings.append)
        failed = [x for x in earlier[-1:] if not x[1]["finished"]]
        kept = read_param_file(failed[0][0] / "ardumorph.param") if failed else {}
        current = _param_values(m)
        if current is None:
            raise RuntimeError("the vehicle did not send its full parameter list, so an undo is not possible: try again, or use USB")
        old, old_script = None, None
        try:
            old, old_script = _old_script(m)
        except RuntimeError as error:
            if "AMRF_ENABLE" in current or script is not None or any(x[1]["script"] for x in earlier[-1:]):  # the script of the last upload can start at the next boot
                raise RuntimeError(f"{error}: try again, or use USB") from error
            warnings.append(f"{error}. If the SD card has this file, remove it")  # no script runs: a board without an SD card or MAVFTP
        if "AMRF_ENABLE" in current:  # the list shows the gains in RAM. The names in kept have no old value on the vehicle: a try before this one set them
            if old and current["AMRF_ENABLE"] >= 1:
                saved = _saved_gains(old_script.decode("utf-8", "replace"))
                current |= {name: value for name, value in saved.items() if name in current and name not in kept}
            elif dry_run:
                warnings.append("ardumorph.lua is off (AMRF_ENABLE) or gone: the old gains in this list can be from RAM. The upload first reboots to read the saved ones")
            else:
                log("reboot: RAM can have the gains of a script that is off, and the undo needs the saved gains")
                m = _reboot(m, device, baud)
                current = _list_after_reboot(m, current.keys())
        if info:  # also the values that a failed upload in between changed
            values, own = kept | values, values  # a name that the failed upload hides (its function is off) comes back after a reboot
        else:
            _check_firmware(current, values)
            reset, texts = _leftovers(current, values)
            values, warnings = values | reset, warnings + texts
        backup, changes = _backup(current, folder, log), _changes(current, values)
        if dry_run:  # an upload makes and logs these after the last reboot, when the new script runs
            changes += _state_changes(current, script, info and info["state"])
        warnings += _battery_warning(current, values)
        for name, was, new in changes:
            log(f"{name}: {new:g}" if was is None else f"{name}: {was:g} -> {new:g}")
        removed = old if script is None else None
        for text in warnings:
            log(f"warning: {text}")
        if dry_run:
            m.close()
            if script is not None:
                log("an upload also writes ardumorph.lua")
            if removed:
                log(f"an upload also removes {removed}: this folder has no ardumorph.lua")
            return {"set": 0, "script": "ardumorph.lua" if script is not None else None, "removed": removed, "backup": backup, "undo": None,
                    "warnings": warnings, "changes": changes, "vehicle": vehicle}
        if m.motors_armed():  # before the undo folder: the newest one is for the last upload that set something
            raise RuntimeError("the vehicle is armed: disarm it and upload again")
        path, last = _save_undo(current, values, old_script, script is not None, folder, vehicle, str(out.resolve()) if info else None, failed, kept)
        undo = str(path)
        log(f'to undo this upload: ardumorph upload "{undo}" {device}')
        has = f" with {'the old' if old else 'no'} ardumorph.lua" if old or script is not None else ""
        state = f"The vehicle can have new parameters{has}: do not fly it"
        missing, wrong = list(values), {}
        for attempt in range(REBOOTS + 1):
            # a name that the firmware does not have yet gets no answer: the list skips the 3 waits for each before the reboot.
            # Only before it: just after a reboot the list is short (ArduPlane SITL 4.7.3: 1497 of 1651, no SCR_HEAP_SIZE).
            names = current if attempt == 0 else None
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
        gone = [name for name in missing if info and name not in own]
        if gone:
            missing = [name for name in missing if name in own]
            warnings.append(f"the vehicle does not have {', '.join(gone)} now: the values of before the failed upload are in {failed[0][0]}")
            log(f"warning: {warnings[-1]}")
        if missing or wrong:
            raise RuntimeError(f"the firmware does not have {len(missing)} parameters ({', '.join(missing)}); "
                               f"{len(wrong)} have another value ({', '.join(f'{n} = {a:g}' for n, a in wrong.items())})")
        remote = None
        if script is not None:
            state = f"The vehicle has the new parameters{has} or an incomplete one: do not fly it"
            # only the folder of the old script: a copy in another folder would leave the old script in use
            remote = _put_script(m, script, log, (old.rsplit("/", 1)[0],) if old else SCRIPT_DIRS)
            log(f"wrote {remote}")
        elif removed:
            _remove_script(m, removed)
            log(f"removed {removed}")
        state = f"The new parameters {'and ardumorph.lua ' if remote else ''}are on the vehicle: restart it before you fly"
        try:
            _write(path / "undo.json", json.dumps(last | {"finished": True}))
        except OSError as error:
            warnings.append(f"{path / 'undo.json'} was not written ({error}): the next upload will take this one as not finished")
            log(f"warning: {warnings[-1]}")
        m = _reboot(m, device, baud)  # the script and the reboot-only parameters start
        starts = script is not None and b"AMRF_" in script and values.get("SCR_ENABLE", current.get("SCR_ENABLE")) != 0
        if starts and not _script_runs(m):
            warnings.append("ardumorph.lua did not start, so do not fly this tune. Read the messages of the vehicle in the ground station, "
                            "for example \"Insufficent memory loading\"")
            log(f"warning: {warnings[-1]}")
        else:
            if starts:
                was, state_warnings = _script_state(m, script, info and info["state"], log)
                if was:
                    try:
                        _write(path / "undo.json", json.dumps(last | {"finished": True, "state": was}))
                    except OSError as error:
                        state_warnings.append(f"an undo will not bring back {', '.join(f'{name} = {x:g}' for name, x in was.items())}: undo.json was not written ({error})")
                warnings += state_warnings
                for text in state_warnings:
                    log(f"warning: {text}")
            log("rebooted: the vehicle is ready")
        m.close()
        return {"set": len(values), "script": remote, "removed": removed, "backup": backup, "undo": undo if path.resolve() != out.resolve() else None, "warnings": warnings}
    except BaseException as error:
        m.close()  # the current link (a reboot makes a new one): the serial port is free for the next try
        notes = ". ".join(filter(None, [state, undo and f'To go back: ardumorph upload "{undo}" {device}', backup and f"The old parameters are in {backup}"]))
        if isinstance(error, Exception):  # a lost serial port is an OSError
            raise RuntimeError(f"{error}. {notes}") from error
        log(notes)  # Ctrl+C
        raise
