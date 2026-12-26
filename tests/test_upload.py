"""ardumorph upload without a vehicle: a fake MAVLink link whose new parameters appear after a reboot."""

import io
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest

from ardumorph import export, predict, spec, upload

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"
LUA = "/APM/scripts/ardumorph.lua"
REAL_ID, REAL_LIST = upload._vehicle_id, upload._param_values


class FakeFtp:
    """MAVFTP on link.card, the files of the SD card (path -> bytes). link.ftp_fails: operation -> MAVFTP error code."""

    def __init__(self, link, *_):
        self.link, self.code = link, 0
        link.ftp.append("new")

    def _do(self, operation, code):
        self.code = self.link.ftp_fails.get(operation, code)
        self.link.ftp.append(operation)
        return self.code == 0

    def cmd_get(self, args, callback):
        callback(io.BytesIO(self.link.card[args[0]]) if self._do("get", 0 if args[0] in self.link.card else 10) else None)

    def cmd_put(self, args):
        if self._do("put", 0):
            with open(args[0], "rb") as f:
                self.link.card[args[1]] = f.read()

    def cmd_mkdir(self, args):
        self._do("mkdir", 8)

    def cmd_rm(self, args):
        if self._do("rm", 0 if args[0] in self.link.card else 10):
            del self.link.card[args[0]]
        return self.process_ftp_reply("")

    def process_ftp_reply(self, _name, timeout=5):
        return SimpleNamespace(return_code=self.code)


@pytest.fixture(autouse=True)
def fake_ftp(monkeypatch):
    package = ModuleType("pymavlink")
    package.mavftp = SimpleNamespace(MAVFTP=FakeFtp)
    monkeypatch.setitem(sys.modules, "pymavlink", package)
    monkeypatch.setattr(upload, "_vehicle_id", lambda m: m.uid)


class FakeLink:
    def __init__(self, known, refused=()):
        self.card, self.ftp_fails, self.ftp, self.uid = {}, {}, [], "a1"
        self.known, self.refused, self.values, self.reboots, self.pending, self.closed = set(known), set(refused), {}, 0, None, False
        self.target_system = self.target_component = 1

    def motors_armed(self):
        return False

    def param_set_send(self, name, value):
        self.pending = (name, value)

    def recv_match(self, **_):
        name, value = self.pending
        if name not in self.known:
            return None
        self.values[name] = value if name not in self.refused else value + 1
        return _msg(param_value=self.values[name])

    def close(self):
        self.closed = True


def _setup(monkeypatch, tmp_path, link, after_reboot=()):
    (tmp_path / "ardumorph.param").write_text("ATC_RAT_RLL_P,0.1  # c\nSCR_ENABLE,1\nINS_HNTCH_FREQ,80.5\n", encoding="utf-8")
    monkeypatch.setattr(upload, "_connect", lambda *_: link)
    monkeypatch.setattr(upload, "_param_values", lambda m, *a: REAL_LIST(m, *a) if hasattr(m, "param_fetch_all") else {name: m.values.get(name, 0.0) for name in m.known})

    def reboot(m, *_):
        m.reboots += 1
        m.known |= set(after_reboot)
        return m

    monkeypatch.setattr(upload, "_reboot", reboot)


def test_parameters_that_need_a_reboot_are_set_after_it(monkeypatch, tmp_path):
    link = FakeLink({"ATC_RAT_RLL_P", "SCR_ENABLE"})
    _setup(monkeypatch, tmp_path, link, after_reboot={"INS_HNTCH_FREQ"})
    result = upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert (result["set"], result["script"]) == (3, None)
    assert link.values == {"ATC_RAT_RLL_P": 0.1, "SCR_ENABLE": 1.0, "INS_HNTCH_FREQ": 80.5}
    assert link.reboots == 2  # one for the new parameter, one at the end


def test_unknown_and_refused_parameters_stop_the_upload(monkeypatch, tmp_path):
    link = FakeLink({"ATC_RAT_RLL_P", "SCR_ENABLE"}, refused={"SCR_ENABLE"})
    _setup(monkeypatch, tmp_path, link)
    with pytest.raises(RuntimeError, match=r"does not have 1 parameters \(INS_HNTCH_FREQ\).*SCR_ENABLE = 2"):
        upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert link.reboots == upload.REBOOTS


def test_an_armed_vehicle_is_refused(monkeypatch, tmp_path):
    link = FakeLink({"ATC_RAT_RLL_P"})
    link.motors_armed = lambda: True
    _setup(monkeypatch, tmp_path, link)
    with pytest.raises(RuntimeError, match="armed"):
        upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert link.values == {}
    assert link.closed  # before, the port stayed open and the app could not connect again


def test_the_parameter_file_takes_commas_tabs_and_runs_of_spaces(tmp_path):
    p = tmp_path / "x.param"
    p.write_text("A,1\nB\t2.5\nC    3  # note\n# comment\n\nD , 4\n", encoding="utf-8")
    assert upload.read_param_file(p) == {"A": 1.0, "B": 2.5, "C": 3.0, "D": 4.0}


class ListingLink(FakeLink):
    """A link that also answers PARAM_REQUEST_LIST with the parameters that the firmware has now."""

    def __init__(self, known, current=None):
        super().__init__(known)
        self.sent, self.listing, self.current = [], [], current or {}

    def param_set_send(self, name, value):
        self.sent.append(name)
        super().param_set_send(name, value)

    def param_fetch_one(self, index):
        pass  # lost

    def param_fetch_all(self):
        names = sorted(self.known)
        self.listing = [_msg(param_id=n, param_count=len(names), param_index=i, param_value=self.current.get(n, 0.0)) for i, n in enumerate(names)]

    def recv_match(self, **kw):
        if "condition" not in kw:
            return self.listing.pop(0) if self.listing else None
        return super().recv_match(**kw)


def test_a_parameter_that_the_firmware_does_not_have_yet_is_not_sent_before_the_reboot(monkeypatch, tmp_path):
    """Before, each such parameter was sent 3 times with a 1.5 s wait: a fresh QuadPlane has about 40 (Q_*, INS_HNTCH_*),
    3 minutes without a message. The parameter list of the firmware tells which names it has now."""
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE"})
    _setup(monkeypatch, tmp_path, link, after_reboot={"INS_HNTCH_FREQ"})
    result = upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert (result["set"], result["script"]) == (3, None)
    assert link.sent.count("INS_HNTCH_FREQ") == 1  # only after the reboot
    assert link.values["INS_HNTCH_FREQ"] == 80.5


def test_the_upload_keeps_a_backup_and_logs_the_changes(monkeypatch, tmp_path):
    """The backup holds ALL parameters of the vehicle before the first set (Mission Planner format). The log shows NAME: old -> new
    for the values that differ, and NAME: new for a name that the firmware does not have yet."""
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "SERIAL1_BAUD"}, current={"ATC_RAT_RLL_P": 0.135, "SCR_ENABLE": 1.0, "SERIAL1_BAUD": 57.0})
    _setup(monkeypatch, tmp_path, link, after_reboot={"INS_HNTCH_FREQ"})
    lines = []
    upload.upload(tmp_path, "fake", log=lines.append)
    (backup,) = tmp_path.glob("backup_*.param")
    assert upload.read_param_file(backup) == {"ATC_RAT_RLL_P": 0.135, "SCR_ENABLE": 1.0, "SERIAL1_BAUD": 57.0}
    assert any(str(backup) in line for line in lines)
    assert "ATC_RAT_RLL_P: 0.135 -> 0.1" in lines
    assert "INS_HNTCH_FREQ: 80.5" in lines
    assert not any(line.startswith("SCR_ENABLE") for line in lines)  # same value: no line


def test_the_backup_goes_to_backup_dir_when_given(monkeypatch, tmp_path):
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"})
    _setup(monkeypatch, tmp_path, link)
    keep = tmp_path / "keep"
    upload.upload(tmp_path, "fake", log=lambda *_: None, backup_dir=keep)
    assert len(list(keep.glob("backup_*.param"))) == 1


def test_dry_run_writes_the_backup_and_sets_nothing(monkeypatch, tmp_path):
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"}, current={"ATC_RAT_RLL_P": 0.2})
    _setup(monkeypatch, tmp_path, link)
    lines = []
    result = upload.upload(tmp_path, "fake", log=lines.append, dry_run=True)
    assert link.sent == [] and link.reboots == 0 and link.closed
    assert result["set"] == 0 and result["script"] is None and result["backup"] is not None
    assert "ATC_RAT_RLL_P: 0.2 -> 0.1" in lines
    assert result["changes"][0] == ["ATC_RAT_RLL_P", 0.2, 0.1]


def test_a_failed_upload_names_the_backup_and_a_dry_run_names_the_script(monkeypatch, tmp_path):
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"})
    _setup(monkeypatch, tmp_path, link)
    (tmp_path / "ardumorph.lua").write_text("-- x", encoding="utf-8")
    lines = []
    assert upload.upload(tmp_path, "fake", log=lines.append, dry_run=True)["script"] == "ardumorph.lua"
    assert any("ardumorph.lua" in line for line in lines)

    def full(*_):
        raise RuntimeError("the script was not written")

    monkeypatch.setattr(upload, "_put_script", full)
    with pytest.raises(RuntimeError, match=r"the script was not written.*backup_.*\.param"):
        upload.upload(tmp_path, "fake", log=lambda *_: None)


def test_an_incomplete_list_stops_the_upload(monkeypatch, tmp_path):
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"})
    link.param_fetch_all = lambda: setattr(link, "listing", [_msg(param_id="SCR_ENABLE", param_count=9, param_index=0, param_value=1.0)])
    _setup(monkeypatch, tmp_path, link)
    with pytest.raises(RuntimeError, match="full parameter list"):
        upload.upload(tmp_path, "fake", log=lambda *_: None, backup_dir=tmp_path)
    assert link.values == {} and not list(tmp_path.glob("backup_*.param"))


@pytest.mark.parametrize("key", ["MOT_BAT_VOLT_MAX", "Q_M_BAT_VOLT_MAX"])
def test_a_missing_battery_monitor_with_voltage_compensation_warns(monkeypatch, tmp_path, key):
    link = ListingLink({key, "BATT_MONITOR"}, current={"BATT_MONITOR": 0.0})
    _setup(monkeypatch, tmp_path, link)
    (tmp_path / "ardumorph.param").write_text(f"{key},16.8\n", encoding="utf-8")
    lines = []
    upload.upload(tmp_path, "fake", log=lines.append, backup_dir=tmp_path)
    assert any("BATT_MONITOR" in line and key in line for line in lines)
    link2 = ListingLink({key, "BATT_MONITOR"}, current={"BATT_MONITOR": 4.0})
    _setup(monkeypatch, tmp_path, link2)
    (tmp_path / "ardumorph.param").write_text(f"{key},16.8\n", encoding="utf-8")
    lines = []
    upload.upload(tmp_path, "fake", log=lines.append, backup_dir=tmp_path)
    assert not any("BATT_MONITOR" in line for line in lines)


def test_the_app_keeps_the_backup_in_a_user_folder(monkeypatch, tmp_path):
    from ardumorph import app

    seen = {}
    monkeypatch.setattr(upload, "upload", lambda folder, device, **kw: seen.update(kw) or {"set": 1, "script": None, "backup": None})
    monkeypatch.setattr("pathlib.Path.home", lambda: tmp_path)
    app.upload({"ardumorph.param": "A,1\n"}, "COM3")
    assert str(seen["backup_dir"]).startswith(str(tmp_path))


def _msg(src=(1, 1), **fields):
    return type("Msg", (), {**fields, "get_srcSystem": lambda self: src[0], "get_srcComponent": lambda self: src[1]})()


class QueueLink:
    """A link that answers from a queue of messages, as a serial port with old messages still in its buffer."""

    def __init__(self, queue):
        self.queue, self.target_system, self.target_component = list(queue), 0, 0

    def param_set_send(self, name, value):
        pass

    def motors_armed(self):
        return False

    def recv_match(self, **_):
        return self.queue.pop(0) if self.queue else None


def test_a_stale_or_foreign_parameter_value_is_not_the_answer():
    """A PARAM_VALUE that was on the way before the set (the old value), or one from another system on the link, is not the
    answer to the set. Before, the first PARAM_VALUE with the name was the answer: the upload said the vehicle refused it."""
    link = QueueLink([_msg(param_id="ATC_RAT_RLL_P", param_value=0.135), _msg((2, 1), param_id="ATC_RAT_RLL_P", param_value=0.3),
                      _msg(param_id="ATC_RAT_RLL_P", param_value=0.1)])
    link.target_system, link.target_component = 1, 1
    assert upload._set(link, "ATC_RAT_RLL_P", 0.1, wait=0.2) == pytest.approx(0.1)
    refused = QueueLink([_msg(param_id="SCR_ENABLE", param_value=0.0)])
    refused.target_system, refused.target_component = 1, 1
    assert upload._set(refused, "SCR_ENABLE", 1.0, tries=1, wait=0.2) == 0.0  # the value that the vehicle keeps


def test_only_an_ardupilot_heartbeat_is_the_target():
    """A gimbal or a companion computer sends heartbeats with autopilot 0 (generic). Before, any autopilot other than 8 was the
    target, so the upload could set the parameters of the gimbal."""
    link = QueueLink([_msg((1, 154), autopilot=0), _msg((1, 1), autopilot=3)])
    assert upload._autopilot_heartbeat(link, 1.0)
    assert (link.target_system, link.target_component) == (1, 1)


def test_the_frame_class_waits_for_the_tilt_type(monkeypatch, tmp_path):
    """Q_FRAME_CLASS 10 with Q_TILT_TYPE still 0 makes ArduPlane save Q_TAILSIT_ENABLE = 1 at the next boot
    (Tailsitter::setup), and the bicopter tiltrotor then has a config error. Q_TILT_TYPE exists only after a reboot
    with Q_TILT_ENABLE = 1: the frame class must go in the same pass as the tilt type."""
    link = FakeLink({"Q_FRAME_CLASS", "Q_TILT_ENABLE"})
    (tmp_path / "ardumorph.param").write_text("Q_FRAME_CLASS,10\nQ_TILT_ENABLE,1\nQ_TILT_TYPE,3\n", encoding="utf-8")
    monkeypatch.setattr(upload, "_connect", lambda *_: link)
    frame_class_at_reboot = []

    def reboot(m, *_):
        frame_class_at_reboot.append(m.values.get("Q_FRAME_CLASS"))
        m.reboots += 1
        m.known |= {"Q_TILT_TYPE"}
        return m

    monkeypatch.setattr(upload, "_reboot", reboot)
    monkeypatch.setattr(upload, "_param_values", lambda m: dict.fromkeys(m.known, 0.0))
    upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert frame_class_at_reboot[0] is None and link.values == {"Q_FRAME_CLASS": 10.0, "Q_TILT_ENABLE": 1.0, "Q_TILT_TYPE": 3.0}


def test_a_parameter_missing_from_the_list_after_a_reboot_is_still_sent(monkeypatch, tmp_path):
    """Just after a reboot ArduPlane lists fewer parameters (1497 of 1651 in SITL 4.7.3: SCR_HEAP_SIZE was not in the
    list) and the count of the list agrees with it. The list says only which names to skip before the first reboot."""
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE"})
    _setup(monkeypatch, tmp_path, link, after_reboot={"INS_HNTCH_FREQ"})
    listed = link.param_fetch_all

    def late_list():  # INS_HNTCH_FREQ exists after the reboot, but the list does not have it yet
        listed()
        link.listing = [x for x in link.listing if x.param_id != "INS_HNTCH_FREQ"]
        for x in link.listing:
            x.param_count = len(link.listing)

    link.param_fetch_all = late_list
    assert upload.upload(tmp_path, "fake", log=lambda *_: None)["set"] == 3
    assert link.values["INS_HNTCH_FREQ"] == 80.5


def test_a_dry_run_without_a_complete_list_is_an_error(monkeypatch, tmp_path):
    """There are no changes to show: before, the command ended with no list of changes, as if nothing would change."""
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"})
    _setup(monkeypatch, tmp_path, link)
    monkeypatch.setattr(upload, "_param_values", lambda _m: None)
    with pytest.raises(RuntimeError, match="parameter list"):
        upload.upload(tmp_path, "fake", log=lambda *_: None, dry_run=True)
    assert link.values == {} and link.closed


def test_the_upload_returns_its_warnings(monkeypatch, tmp_path):
    """The app does not show the log: it needs the warnings in the result."""
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"})
    _setup(monkeypatch, tmp_path, link)
    answers = [{"ATC_RAT_RLL_P": 0.135, "SCR_ENABLE": 1.0, "INS_HNTCH_FREQ": 80.0, "BATT_MONITOR": 0.0}]
    monkeypatch.setattr(upload, "_param_values", lambda _m: answers.pop(0))
    (tmp_path / "ardumorph.param").write_text("ATC_RAT_RLL_P,0.1\nMOT_BAT_VOLT_MAX,16.8\n", encoding="utf-8")
    link.known.add("MOT_BAT_VOLT_MAX")
    result = upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert result["backup"] and [w for w in result["warnings"] if "BATT_MONITOR" in w]


def test_lost_parameters_are_asked_for_by_index(monkeypatch, tmp_path):
    """A radio link that loses 0.2 % of the messages loses about 3 of 1500 parameters. A second full list would fill the gaps, but the
    vehicle then still sends its old values while the upload sets the new ones: an old value reads as a refused parameter."""
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"}, current={"ATC_RAT_RLL_P": 0.135})
    _setup(monkeypatch, tmp_path, link)
    full, lists, asked = link.param_fetch_all, [], []

    def lossy():
        full()
        lists.append(1)
        link.names = [x.param_id for x in link.listing]
        # the answer to a set of another ground station has the index 65535: it is not an entry of the list
        link.listing = [_msg(param_id="SCR_ENABLE", param_count=3, param_index=65535, param_value=9.0)] + [x for x in link.listing if x.param_id != "ATC_RAT_RLL_P"]

    def one(index):
        asked.append(index)
        if len(asked) > 1:  # the first request is lost too
            link.listing.append(_msg(param_id=link.names[index], param_count=3, param_index=index, param_value=0.135))

    link.param_fetch_all, link.param_fetch_one = lossy, one
    result = upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert upload.read_param_file(result["backup"]) == {"ATC_RAT_RLL_P": 0.135, "SCR_ENABLE": 0.0, "INS_HNTCH_FREQ": 0.0}
    assert len(lists) == 1 and set(asked) == {0} and result["set"] == 3


def test_a_vehicle_that_arms_during_the_parameter_list_is_not_changed(monkeypatch, tmp_path):
    """The list takes up to 2 minutes on a radio link, and ArduPilot accepts a set while armed."""
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"})
    _setup(monkeypatch, tmp_path, link)
    full, armed = link.param_fetch_all, []
    link.motors_armed = lambda: bool(armed)
    link.param_fetch_all = lambda: (full(), armed.append(1))
    with pytest.raises(RuntimeError, match="armed"):
        upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert link.sent == [] and link.closed


@pytest.mark.parametrize("runs", [True, False])
def test_the_upload_tells_when_the_script_did_not_start(monkeypatch, tmp_path, runs):
    """AMRF_ENABLE exists only while ardumorph.lua runs. Before, the upload said that the vehicle was ready, also when the firmware had
    too little memory to load the script."""
    link = FakeLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"})
    _setup(monkeypatch, tmp_path, link, after_reboot={"AMRF_ENABLE"} if runs else ())
    (tmp_path / "ardumorph.lua").write_text('param:add_table(KEY, "AMRF_", 3)', encoding="utf-8")
    monkeypatch.setattr(upload, "_put_script", lambda *_: "scripts/ardumorph.lua")
    monkeypatch.setattr(upload, "SCRIPT_START", 0.2, raising=False)
    link.param_fetch_one = lambda name: setattr(link, "pending", (name, 1.0))
    lines = []
    warnings = upload.upload(tmp_path, "fake", log=lines.append)["warnings"]
    assert any("did not start" in w for w in warnings) == (not runs)
    assert any("vehicle is ready" in line for line in lines) == runs
    assert link.closed


OLD = {"ATC_RAT_RLL_P": 0.135, "SCR_ENABLE": 1.0, "INS_HNTCH_FREQ": 60.0, "SERIAL1_BAUD": 57.0}


def _undo(folder):
    (path,) = folder.glob("undo_*")
    return path


def test_the_upload_writes_an_undo_folder_before_the_first_set(monkeypatch, tmp_path):
    """Only the parameters that the upload changes: a full backup also has counters, calibration and device ids. A name that the firmware
    did not have is left out. The old script is there as it was."""
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "SERIAL1_BAUD"}, current=OLD)
    link.card = {LUA: b"-- old", "/APM/scripts/other.lua": b"-- other"}
    _setup(monkeypatch, tmp_path, link, after_reboot={"INS_HNTCH_FREQ", "AMRF_ENABLE"})
    link.param_fetch_one = lambda name: setattr(link, "pending", (name, 1.0))
    (tmp_path / "ardumorph.lua").write_text("-- new", encoding="utf-8")
    at_first_set, send = [], link.param_set_send
    link.param_set_send = lambda *a: (at_first_set or at_first_set.append(sorted(p.name for p in _undo(tmp_path).iterdir())), send(*a))
    lines = []
    result = upload.upload(tmp_path, "COM3", log=lines.append)
    undo = _undo(tmp_path)
    assert at_first_set == [["ardumorph.lua", "ardumorph.param", "undo.json"]]
    assert upload.read_param_file(undo / "ardumorph.param") == {"ATC_RAT_RLL_P": 0.135}
    assert (undo / "ardumorph.lua").read_bytes() == b"-- old"
    assert result["undo"] == str(undo) and result["removed"] is None
    assert any(f'ardumorph upload "{undo}" COM3' in line for line in lines)
    assert link.card == {LUA: b"-- new", "/APM/scripts/other.lua": b"-- other"}


def test_an_undo_gives_the_old_parameters_and_the_old_script_and_can_be_undone(monkeypatch, tmp_path):
    link = ListingLink(OLD, current=dict(OLD))
    link.values = link.current  # a set changes the list
    link.card = {"scripts/ardumorph.lua": b"-- old"}  # SITL
    _setup(monkeypatch, tmp_path, link, after_reboot={"AMRF_ENABLE"})
    link.param_fetch_one = lambda name: setattr(link, "pending", (name, 1.0))
    (tmp_path / "ardumorph.lua").write_text("-- new", encoding="utf-8")
    first = upload.upload(tmp_path, "fake", log=lambda *_: None)["undo"]
    assert link.current["ATC_RAT_RLL_P"] == 0.1 and link.card == {"scripts/ardumorph.lua": b"-- new"}
    link.current.pop("AMRF_ENABLE", None)
    second = upload.upload(first, "fake", log=lambda *_: None, backup_dir=tmp_path / "again")["undo"]
    assert {n: link.current[n] for n in OLD} == OLD and link.card == {"scripts/ardumorph.lua": b"-- old"}
    link.current.pop("AMRF_ENABLE", None)
    upload.upload(second, "fake", log=lambda *_: None, backup_dir=tmp_path / "third")
    assert link.current["ATC_RAT_RLL_P"] == 0.1 and link.card == {"scripts/ardumorph.lua": b"-- new"}


def test_a_folder_without_a_script_removes_the_old_script(monkeypatch, tmp_path):
    """The script of an earlier tune schedules the gains: with the parameters of another tune, the vehicle flies the wrong gains."""
    link = ListingLink(OLD, current=OLD)
    link.card = {LUA: b"-- old", "/APM/scripts/other.lua": b"-- other"}
    _setup(monkeypatch, tmp_path, link)
    lines = []
    dry = upload.upload(tmp_path, "fake", log=lines.append, dry_run=True)
    assert dry["removed"] == LUA and dry["undo"] is None and LUA in link.card
    assert any("removes" in line and LUA in line for line in lines)
    assert not list(tmp_path.glob("undo_*"))
    result = upload.upload(tmp_path, "fake", log=lines.append)
    assert result["script"] is None and result["removed"] == LUA
    assert link.card == {"/APM/scripts/other.lua": b"-- other"}
    assert (_undo(tmp_path) / "ardumorph.lua").read_bytes() == b"-- old"


def test_a_script_of_another_tune_sets_nothing(monkeypatch, tmp_path):
    """The app left the script of an older tune in the export folder, and the upload put the script of a quad on a plane."""
    quad, plane = (predict.predict(spec.load_spec(EXAMPLES / f"{name}.toml"), iters=5) for name in ("quad5", "plane"))
    files = [export.files(p.vehicle, p.values, p.script, p.report) for p in (quad, plane)]
    assert upload._tune_id(files[0]["ardumorph.param"]) == upload._tune_id(files[0]["ardumorph.lua"]) != upload._tune_id(files[1]["ardumorph.param"])
    link = FakeLink({"A"})
    _setup(monkeypatch, tmp_path, link)
    for name, text in (files[0] | files[1]).items():
        (tmp_path / name).write_text(text, encoding="utf-8")
    for dry_run in (True, False):
        with pytest.raises(RuntimeError, match="two different tunes"):
            upload.upload(tmp_path, "fake", log=lambda *_: None, dry_run=dry_run)
    assert not link.values and not link.ftp
    export.write_files(tmp_path, files[0])
    upload._check_same_tune(tmp_path, (tmp_path / "ardumorph.lua").read_bytes())  # one tune


def test_files_without_a_tune_id_still_upload(monkeypatch, tmp_path):
    """An undo folder and the files of an older version have no ID in ardumorph.param."""
    link = FakeLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"})
    _setup(monkeypatch, tmp_path, link)
    (tmp_path / "ardumorph.lua").write_text("-- ArduMorph tune 0a1b2c3d\n-- x", encoding="utf-8")
    assert upload.upload(tmp_path, "fake", log=lambda *_: None)["script"] == LUA


@pytest.mark.parametrize("new_script", [True, False])
def test_an_old_script_that_cannot_be_read_stops_the_upload_before_a_set(monkeypatch, tmp_path, new_script):
    link = ListingLink(set(OLD) | {"AMRF_ENABLE"}, current=OLD | {"AMRF_ENABLE": 1.0})
    link.card, link.ftp_fails = {LUA: b"-- old"}, {"get": 73}
    _setup(monkeypatch, tmp_path, link)
    if new_script:
        (tmp_path / "ardumorph.lua").write_text("-- new", encoding="utf-8")
    with pytest.raises(RuntimeError, match=r"/APM/scripts/ardumorph.lua.*[Nn]othing was set"):
        upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert link.sent == [] and link.card == {LUA: b"-- old"} and link.closed and not list(tmp_path.glob("undo_*"))


def test_a_board_without_an_sd_card_takes_a_tune_without_a_script(monkeypatch, tmp_path):
    """No script runs and the tune has none: a plane on a board with no card or no MAVFTP still gets its parameters, with a warning."""
    link = ListingLink(OLD, current=OLD)
    link.ftp_fails = {"get": 2}
    _setup(monkeypatch, tmp_path, link)
    result = upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert result["set"] == 3 and any(LUA in w for w in result["warnings"])


@pytest.mark.parametrize("card", [{}, {LUA: b"-- old"}])
def test_no_parameter_list_stops_the_upload(monkeypatch, tmp_path, card):
    """Without the list there is no undo. Before, an upload without an old script continued: after a cut and a retry, the undo folder had a mix."""
    link = FakeLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"})
    link.card = dict(card)
    _setup(monkeypatch, tmp_path, link)
    monkeypatch.setattr(upload, "_param_values", lambda *_: None)
    with pytest.raises(RuntimeError, match="full parameter list.*[Nn]othing was set"):
        upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert link.values == {} and link.card == card and not list(tmp_path.glob("undo_*"))


def _broken(*_):
    raise OSError("the port is gone")


@pytest.mark.parametrize("case,state", [
    ("set", "new parameters with the old ardumorph.lua: do not fly"),
    ("put", "new parameters with the old ardumorph.lua or an incomplete one: do not fly"),
    ("rm", "new parameters with the old ardumorph.lua: do not fly"),
    ("reboot", "new parameters and ardumorph.lua are on the vehicle: restart it"),
])
def test_an_error_after_the_first_set_tells_what_the_vehicle_has(monkeypatch, tmp_path, case, state):
    link = ListingLink(OLD, current=OLD)
    link.card = {LUA: b"-- old"}
    _setup(monkeypatch, tmp_path, link)
    if case != "rm":
        (tmp_path / "ardumorph.lua").write_text("-- new", encoding="utf-8")
    if case == "set":
        send = link.param_set_send
        link.param_set_send = lambda name, value: _broken() if link.sent else send(name, value)
    elif case == "reboot":
        monkeypatch.setattr(upload, "_reboot", _broken)
    else:
        link.ftp_fails = {case: 73}
    with pytest.raises(RuntimeError) as error:
        upload.upload(tmp_path, "COM3", log=lambda *_: None)
    assert state in str(error.value) and f'ardumorph upload "{_undo(tmp_path)}" COM3' in str(error.value)
    assert "scripts/ardumorph.lua" not in link.card  # a second script in another folder would hide that the old one still runs


def test_a_vehicle_that_arms_before_the_first_set_gets_no_undo_folder(monkeypatch, tmp_path):
    """The app undoes the newest folder: a folder of an upload that set nothing would hide the one of the last upload."""
    link = ListingLink(OLD, current=OLD)
    _setup(monkeypatch, tmp_path, link)
    armed = []
    link.motors_armed = lambda: bool(armed)
    full = link.param_fetch_all
    link.param_fetch_all = lambda: (full(), armed.append(1))
    with pytest.raises(RuntimeError, match="armed") as error:
        upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert "do not fly" not in str(error.value) and not list(tmp_path.glob("undo_*"))


def test_the_undo_has_the_saved_gains_and_not_the_gains_that_the_old_script_set_in_ram(monkeypatch, tmp_path):
    """The script starts with the maximum-mass gains in RAM, and the parameter list shows them. ardumorph.param has the minimum-mass set."""
    from ardumorph import lua, physics
    from ardumorph.spec import load_spec

    vehicle = physics.analyze(load_spec(Path(__file__).parent.parent / "examples" / "quad10.toml"))
    # the feel dial at gentle: a gain with the same value for both masses and ATC_INPUT_TC are not the saved ones either
    low = {"ATC_RAT_RLL_P": 0.12, "ATC_ACC_R_MAX": 1800.0, "MOT_THST_HOVER": 0.3}
    ram = {"ATC_RAT_RLL_P": 0.2, "ATC_ACC_R_MAX": 900.0, "ATC_INPUT_TC": 0.3, "MOT_THST_HOVER": 0.35}
    script = lua.render(vehicle, low, low | {"ATC_RAT_RLL_P": 0.2}, {"accel": 0.5, "angle_p": 0.8, "input_tc": 2.0}).encode()
    link = ListingLink(set(ram) | {"AMRF_ENABLE"}, current=ram | {"AMRF_ENABLE": 1.0})
    link.card = {LUA: script}
    _setup(monkeypatch, tmp_path, link)
    (tmp_path / "ardumorph.param").write_text("".join(f"{name},9\n" for name in ram), encoding="utf-8")
    result = upload.upload(tmp_path, "fake", log=lambda *_: None)
    saved = {"ATC_RAT_RLL_P": 0.12, "ATC_ACC_R_MAX": 1800.0, "ATC_INPUT_TC": 0.15, "MOT_THST_HOVER": 0.35}  # one mass: the firmware learns the hover throttle
    assert upload.read_param_file(_undo(tmp_path) / "ardumorph.param") == pytest.approx(saved)
    assert upload.read_param_file(result["backup"]) == pytest.approx(saved | {"AMRF_ENABLE": 1.0})
    assert (_undo(tmp_path) / "ardumorph.lua").read_bytes() == script and link.reboots == 1


@pytest.mark.parametrize("on_card", [True, False])
def test_a_script_that_was_switched_off_leaves_its_gains_in_ram_until_a_reboot(monkeypatch, tmp_path, on_card):
    """AMRF_ENABLE 0 (AutoTune and QuickTune also set it) or a script that somebody deleted: RAM keeps the last scheduled gains, or a guard cut."""
    link = ListingLink(set(OLD) | {"AMRF_ENABLE"}, current=OLD | {"ATC_RAT_RLL_P": 0.2, "AMRF_ENABLE": 0.0 if on_card else 1.0})
    link.card = {LUA: b"-- old"} if on_card else {}
    _setup(monkeypatch, tmp_path, link)
    upload.upload(tmp_path, "fake", log=lambda *_: None, backup_dir=tmp_path / "dry", dry_run=True)
    assert link.reboots == 0
    order, short = [], iter([{"ATC_RAT_RLL_P"}])  # just after a reboot the list is short, and complete for its own count

    def reboot(m, *_):
        order.append(list(m.sent))
        m.current["ATC_RAT_RLL_P"] = 0.12
        full, m.known = set(m.known) - (set() if on_card else {"AMRF_ENABLE"}), next(short, m.known)
        fetch = m.param_fetch_all
        m.param_fetch_all = lambda: (fetch(), setattr(m, "known", full))
        return m

    monkeypatch.setattr(upload, "_reboot", reboot)
    monkeypatch.setattr(upload.time, "sleep", lambda _s: None)
    upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert order[0] == [] and len(order) == 2  # before the first set, then the last one
    assert upload.read_param_file(_undo(tmp_path) / "ardumorph.param") == {"ATC_RAT_RLL_P": 0.12, "INS_HNTCH_FREQ": 60.0}


def _live(monkeypatch, tmp_path, **names):
    """A vehicle that keeps what an upload of the app sets. Returns it and run(files or folder, sets before the link breaks)."""
    from ardumorph import app

    monkeypatch.setattr("pathlib.Path.home", lambda: tmp_path)
    link = ListingLink(names, current=dict(names))
    link.values, link.card = link.current, {LUA: b"-- old"}
    monkeypatch.setattr(upload, "_connect", lambda *_: link)
    monkeypatch.setattr(upload, "_reboot", lambda m, *_: m)
    send = link.param_set_send

    def run(files, breaks=None):
        left = [breaks]

        def limited(name, value):
            if left[0] == 0:
                _broken()
            left[0] = left[0] and left[0] - 1
            send(name, value)

        link.param_set_send = limited
        if isinstance(files, dict):
            files = {"ardumorph.param": "".join(f"{name},{value}\n" for name, value in files.items()), "ardumorph.lua": f"-- {files}"}
        if breaks is None:
            return app.upload(files, "fake")
        with pytest.raises(ValueError, match="do not fly"):
            app.upload(files, "fake")

    return link, run


def test_after_any_number_of_failed_tries_the_undo_goes_back_to_before_the_first(monkeypatch, tmp_path):
    """A second try that saved the values of the first one would give a mix of two tunes. The third try is another tune, with other names."""
    from ardumorph import app

    start = {"A": 1.0, "B": 2.0, "C": 3.0, "D": 4.0}
    link, run = _live(monkeypatch, tmp_path, **start)
    run({"A": 10, "B": 20, "NEW": 5}, breaks=1)
    link.known.add("NEW")  # it came with the first try: an undo that sets it can fail when its function is off again
    link.current["NEW"] = 0.0
    run({"A": 10, "B": 20, "NEW": 5}, breaks=2)
    result = run({"A": 11, "B": 2, "C": 30})
    (undo,) = (tmp_path / "ArduMorph" / "backups").glob("undo_*")
    assert result["undo"] == str(undo) == app.undo("fake")["folder"] and upload._undo_info(undo)["finished"]
    assert upload.read_param_file(undo / "ardumorph.param") == {"A": 1.0, "B": 2.0, "C": 3.0}
    assert run(result["undo"])["undo"] is not None  # a finished folder: the undo has its own
    assert {n: link.current[n] for n in start} == start and link.card == {LUA: b"-- old"}


@pytest.mark.parametrize("wrote", [True, False])
def test_an_undo_stops_when_the_script_of_the_last_upload_cannot_be_read(monkeypatch, tmp_path, wrote):
    """The script of an upload that ended at the last reboot starts later: the undo must not leave it with the old gains. A board without
    an SD card has no MAVFTP: the undo of a tune without a script works there."""
    link, run = _live(monkeypatch, tmp_path, A=1.0)
    link.card = {}
    if not wrote:
        link.ftp_fails = {"get": 1}
    files = {"ardumorph.param": "A,10\n"} | ({"ardumorph.lua": "-- AMRF_"} if wrote else {})
    monkeypatch.setattr(upload, "_script_runs", lambda _m: False)
    from ardumorph import app
    folder = app.upload(files, "fake")["undo"]
    link.ftp_fails = {"get": 1}
    if wrote:
        with pytest.raises(ValueError, match="[Nn]othing was set"):
            app.upload(folder, "fake")
    else:
        app.upload(folder, "fake")
    assert link.current["A"] == (10.0 if wrote else 1.0)


def test_an_undo_that_breaks_off_is_offered_again(monkeypatch, tmp_path):
    """Before, "Undo the last upload" then put back the tune that the user wanted to undo."""
    from ardumorph import app

    link, run = _live(monkeypatch, tmp_path, A=1.0, B=2.0, C=3.0)
    run({"A": 10, "B": 20, "C": 30})
    first = dict(link.current), dict(link.card)
    undo_b = run({"A": 11, "B": 21, "C": 31})["undo"]
    second = dict(link.current), dict(link.card)
    run(undo_b, breaks=2)
    for _ in range(2):  # a second broken undo changes nothing in this
        last = app.undo("fake")
        assert last == {"when": upload._undo_info(undo_b)["when"], "folder": undo_b}
        run(undo_b, breaks=1)
    run(app.undo("fake")["folder"])
    assert (link.current, link.card) == first
    run(app.undo("fake")["folder"])  # the undo is finished: the last upload is now the undo
    assert (link.current, link.card) == second


def test_an_undo_after_another_failed_upload_leaves_no_value_of_it(monkeypatch, tmp_path):
    from ardumorph import app

    link, run = _live(monkeypatch, tmp_path, A=1.0, B=2.0, C=3.0)
    undo = run({"A": 10, "B": 20})["undo"]
    run({"C": 30, "A": 12}, breaks=1)
    failed = app.undo("fake")["folder"]
    assert link.current["C"] == 30 and failed != undo  # first the failed upload
    assert run(failed)["undo"] is None and link.current == {"A": 10.0, "B": 20.0, "C": 3.0}  # an undo of itself: there is no way back to the mix
    run({"C": 30, "A": 12}, breaks=1)
    run(undo)
    assert link.current == {"A": 1.0, "B": 2.0, "C": 3.0}


def test_a_vehicle_without_an_id_gets_nothing(monkeypatch, tmp_path):
    """A lost ID: the retry with the ID would save the mix of a failed try, and values of another vehicle could go to this one."""
    from ardumorph import app

    link, run = _live(monkeypatch, tmp_path, A=1.0, B=2.0)
    run({"A": 10, "B": 20}, breaks=1)
    (failed,) = (tmp_path / "ArduMorph" / "backups").glob("undo_*")
    link.uid, before = "", dict(link.current)
    for files in ({"ardumorph.param": "A,10\n"}, str(failed)):
        with pytest.raises(ValueError, match="ID of the vehicle did not arrive.*Nothing was set"):
            app.upload(files, "fake")
    with pytest.raises(ValueError, match="ID of the vehicle did not arrive"):
        app.undo("fake")
    assert link.current == before


def test_the_undo_of_a_broken_undo_still_knows_that_a_script_was_written(monkeypatch, tmp_path):
    """The upload ended at the last reboot, and its undo broke off: the script of the upload is on the card and starts later."""
    link, run = _live(monkeypatch, tmp_path, A=1.0, B=2.0)
    link.card = {}
    folder = run({"A": 10, "B": 20})["undo"]
    run(folder, breaks=1)
    link.ftp_fails = {"get": 1}
    with pytest.raises(ValueError, match="[Nn]othing was set"):
        run(folder)


@pytest.mark.parametrize("damage", ["", "[]", "{}", "{\"vehicle\": "])
def test_a_damaged_undo_file_is_ignored_with_a_warning(monkeypatch, tmp_path, damage):
    from ardumorph import app

    link, run = _live(monkeypatch, tmp_path, A=1.0)
    good = run({"A": 10})["undo"]
    bad = tmp_path / "ArduMorph" / "backups" / "undo_20991231_000000" / "undo.json"
    bad.parent.mkdir()
    bad.write_text(damage, encoding="utf-8")
    assert app.undo("fake")["folder"] == good
    assert any(str(bad) in w for w in run(good)["warnings"]) and link.current == {"A": 1.0}


def test_an_undo_file_that_cannot_be_written_at_the_end_is_a_warning(monkeypatch, tmp_path):
    link = ListingLink(OLD, current=OLD)
    _setup(monkeypatch, tmp_path, link)
    write = upload._write

    def read_only(path, text):
        if '"finished": true' in text:
            raise PermissionError(13, "Permission denied", str(path))
        write(path, text)

    monkeypatch.setattr(upload, "_write", read_only)
    result = upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert link.reboots == 1 and any("undo.json" in w for w in result["warnings"])


def test_an_undo_from_the_command_line_writes_its_folder_next_to_the_first(monkeypatch, tmp_path):
    link = ListingLink(OLD, current=OLD)
    _setup(monkeypatch, tmp_path, link)
    first = upload.upload(tmp_path, "fake", log=lambda *_: None)["undo"]
    second = upload.upload(first, "fake", log=lambda *_: None)["undo"]
    assert Path(second).parent == tmp_path and upload._undo_info(second)["undoes"] == first


def test_a_script_and_scripting_switched_off_in_one_session(monkeypatch, tmp_path):
    """After the reboot there is no AMRF_ parameter, and no parameter of another function that is off now: no long wait, no error."""
    now = [0.0]
    monkeypatch.setattr(upload, "time", SimpleNamespace(time=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s)))
    lists = iter([None, {"A": 1.0}])
    monkeypatch.setattr(upload, "_param_values", lambda _m: next(lists))
    assert upload._list_after_reboot(None, {"A", "AMRF_ENABLE"}) == {"A": 1.0} and now[0] < 5
    monkeypatch.setattr(upload, "_param_values", lambda _m: {"A": 1.0})
    assert upload._list_after_reboot(None, {"A", "INS_HNTCH_FREQ"}) == {"A": 1.0} and now[0] < 40
    monkeypatch.setattr(upload, "_param_values", lambda _m: None)
    with pytest.raises(RuntimeError, match="full parameter list"):
        upload._list_after_reboot(None, {"A"})


def test_the_comparison_tells_that_the_gains_of_a_script_that_is_off_are_from_ram(monkeypatch, tmp_path):
    link = ListingLink(set(OLD) | {"AMRF_ENABLE"}, current=OLD | {"AMRF_ENABLE": 0.0})
    link.card = {LUA: b"-- old"}
    _setup(monkeypatch, tmp_path, link)
    assert any("AMRF_ENABLE" in w for w in upload.upload(tmp_path, "fake", log=lambda *_: None, dry_run=True)["warnings"])
    monkeypatch.setattr(upload, "_reboot", _broken)  # the link does not come back after the extra reboot
    with pytest.raises(RuntimeError, match="the port is gone. Nothing was set"):
        upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert link.sent == [] and not list(tmp_path.glob("undo_*"))


def test_an_upload_that_only_misses_the_last_restart_does_not_stop_the_next_one(monkeypatch, tmp_path):
    link = ListingLink(OLD, current=OLD)
    _setup(monkeypatch, tmp_path, link)
    monkeypatch.setattr(upload, "_reboot", _broken)  # a USB port can get another name
    with pytest.raises(RuntimeError, match="restart it"):
        upload.upload(tmp_path, "fake", log=lambda *_: None)
    upload.upload(tmp_path, "fake", log=lambda *_: None, dry_run=True)


def test_the_script_goes_to_the_undo_folder_and_back_byte_for_byte(monkeypatch, tmp_path):
    from ardumorph import app

    monkeypatch.setattr("pathlib.Path.home", lambda: tmp_path)
    old = b"-- 45\xb0 tilt, Latin-1\r\nreturn\r\n"
    link = ListingLink(OLD, current=OLD)
    link.card = {LUA: old}
    _setup(monkeypatch, tmp_path, link)
    undo = app.upload({"ardumorph.param": "ATC_RAT_RLL_P,0.1\n"}, "fake")["undo"]
    assert link.card == {}
    app.upload(undo, "fake")
    assert link.card == {LUA: old}


@pytest.mark.parametrize("script,scr_enable", [(b"-- my own script", 1.0), (b'param:add_table(KEY, "AMRF_", 3)', 0.0)])
def test_an_undo_to_a_script_that_does_not_run_gives_no_warning(monkeypatch, tmp_path, script, scr_enable):
    """The state before the upload: scripting off, or a script that is not from ArduMorph."""
    link = ListingLink(OLD, current=OLD | {"SCR_ENABLE": scr_enable})
    _setup(monkeypatch, tmp_path, link)
    (tmp_path / "ardumorph.param").write_text("ATC_RAT_RLL_P,0.1\n", encoding="utf-8")
    (tmp_path / "ardumorph.lua").write_bytes(script)
    monkeypatch.setattr(upload, "_script_runs", lambda _m: False)
    assert upload.upload(tmp_path, "fake", log=lambda *_: None)["warnings"] == []


def test_an_undo_is_for_its_own_vehicle(monkeypatch, tmp_path):
    from ardumorph import app

    monkeypatch.setattr("pathlib.Path.home", lambda: tmp_path)
    link = ListingLink(OLD, current=OLD)
    _setup(monkeypatch, tmp_path, link)
    assert app.undo() is None and app.undo("fake") is None
    folders = {}
    for i, uid in enumerate(("a1", "b2")):
        link.uid = uid
        monkeypatch.setattr(upload.time, "localtime", lambda i=i: (2026, 12, 22, 8, 38 + i, 1, 1, 356, 0))
        folders[uid] = app.upload({"ardumorph.param": "ATC_RAT_RLL_P,0.1\n"}, "fake")["undo"]
    assert app.undo("fake") == {"when": "2026-12-22 08:39:01", "folder": folders["b2"]} == app.undo()
    link.uid = "a1"
    assert app.undo("fake") == {"when": "2026-12-22 08:38:01", "folder": folders["a1"]}
    warned = lambda uid, text: [w for w in app.upload(folders[uid], "fake", True)["warnings"] if text in w]
    assert not warned("a1", "vehicle") and warned("b2", "another vehicle")
    link.uid = "c3"
    assert app.undo("fake") is None


def test_the_vehicle_id_is_the_long_one_then_the_short_one():
    link = QueueLink([_msg((1, 154), uid2=[9], uid=9), _msg(uid2=[0, 171] + [0] * 16, uid=5), _msg(uid2=[0] * 18, uid=5), _msg(uid2=[0] * 18, uid=0)])
    link.target_system = link.target_component = 1
    link.mav = SimpleNamespace(command_long_send=lambda *_: None)
    assert [REAL_ID(link) for _ in range(4)] == ["00ab" + "00" * 16, f"{5:016x}", "", ""]


def test_a_repeated_answer_to_the_first_question_is_not_the_answer_to_the_second(monkeypatch, tmp_path):
    """A new MAVFTP object starts its sequence numbers again: with lost packets, an old "no such file" then answers the next question."""
    link = FakeLink(set())
    link.card = {"scripts/ardumorph.lua": b"-- old"}
    assert upload._old_script(link) == ("scripts/ardumorph.lua", b"-- old") and link.ftp == ["new", "get", "get"]


def test_values_are_the_same_only_when_the_firmware_stores_the_same_number():
    import struct

    assert not upload._same(180222.0, 180223) and not upload._same(1114110.0, 1114111) and not upload._same(2.0e-5, 2.05e-5)
    for value in (0.1, 2.05e-5, 1114111, 0.008753, 53.35):
        assert upload._same(struct.unpack("f", struct.pack("f", value))[0], value)


def test_a_new_tune_switches_the_schedule_and_the_guard_on_again(monkeypatch, tmp_path):
    """AutoTune saves AMRF_ENABLE = 0 and the chirp procedure AMRF_OSC = 1000000. The flight controller keeps both: a new tune then flew with no
    mass schedule or no guard, and the upload said that the vehicle was ready. An undo keeps the old values."""
    link = FakeLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"})
    _setup(monkeypatch, tmp_path, link, after_reboot={"AMRF_ENABLE", "AMRF_OSC"})
    (tmp_path / "ardumorph.lua").write_text('local DATA = {\n    osc = 5,\n}\nparam:add_table(KEY, "AMRF_", 3)', encoding="utf-8")
    monkeypatch.setattr(upload, "_put_script", lambda *_: "scripts/ardumorph.lua")
    saved = {"AMRF_ENABLE": 0.0, "AMRF_OSC": 1e6}
    link.param_fetch_one = lambda name: setattr(link, "pending", (name, link.values.get(name, saved[name])))
    lines = []
    assert upload.upload(tmp_path, "fake", log=lines.append)["warnings"] == []
    assert link.values["AMRF_ENABLE"] == 1 and link.values["AMRF_OSC"] == 5
    assert any("AMRF_OSC: 1e+06 -> 5" in line for line in lines)


@pytest.mark.parametrize("firmware,frame", [({"Q_ENABLE"}, 1), ({"H_COL_MAX"}, 1), (set(), 6)])
def test_a_tune_for_another_firmware_sets_nothing(monkeypatch, tmp_path, firmware, frame):
    link = FakeLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ", "FRAME_CLASS"} | firmware)
    _setup(monkeypatch, tmp_path, link)
    with (tmp_path / "ardumorph.param").open("a", encoding="utf-8") as f:
        f.write(f"FRAME_CLASS,{frame}\n")
    with pytest.raises(RuntimeError, match="this tune is for .*Nothing was set"):
        upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert link.values == {}


def test_another_board_than_the_one_of_the_comparison_gets_nothing(monkeypatch, tmp_path):
    link = FakeLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"})
    _setup(monkeypatch, tmp_path, link)
    seen = upload.upload(tmp_path, "fake", log=lambda *_: None, dry_run=True)["vehicle"]
    link.uid = "b2"
    with pytest.raises(RuntimeError, match="not the vehicle of the comparison.*Nothing was set"):
        upload.upload(tmp_path, "fake", log=lambda *_: None, vehicle_id=seen)
    assert link.values == {}


def test_an_upload_resets_what_an_earlier_setup_left_in_the_rate_loop(monkeypatch, tmp_path):
    names = {"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ", "ATC_RAT_RLL_FF", "FSTRATE_ENABLE", "INS_HNTC2_ENABLE"}
    link = ListingLink(names, current=dict.fromkeys(names, 1.0))
    _setup(monkeypatch, tmp_path, link)
    r = upload.upload(tmp_path, "fake", log=lambda *_: None, dry_run=True)
    assert ["ATC_RAT_RLL_FF", 1.0, 0.0] in [list(c) for c in r["changes"]] and ["FSTRATE_ENABLE", 1.0, 0.0] in [list(c) for c in r["changes"]]
    assert any("INS_HNTC2_ENABLE" in w for w in r["warnings"])


def _script_vehicle(monkeypatch, tmp_path, **saved):
    """A vehicle whose ardumorph.lua runs, with saved values of the script parameters."""
    link = FakeLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ", "AMRF_ENABLE", "AMRF_OSC"})
    _setup(monkeypatch, tmp_path, link)
    link.values |= {"SCR_ENABLE": 1.0} | saved
    script = 'local DATA = {\n    osc = 5,\n}\nparam:add_table(KEY, "AMRF_", 3)'
    (tmp_path / "ardumorph.lua").write_text(script, encoding="utf-8")
    monkeypatch.setattr(upload, "_put_script", lambda *_: "scripts/ardumorph.lua")
    monkeypatch.setattr(upload, "_old_script", lambda *_: ("scripts/ardumorph.lua", script.encode()))
    link.param_fetch_one = lambda name: setattr(link, "pending", (name, link.values[name]))
    return link


def test_the_comparison_shows_the_script_parameters_and_the_undo_restores_them(monkeypatch, tmp_path):
    link = _script_vehicle(monkeypatch, tmp_path, AMRF_ENABLE=0.0, AMRF_OSC=1e6)
    shown = [list(c) for c in upload.upload(tmp_path, "fake", log=lambda *_: None, dry_run=True)["changes"]]
    assert ["AMRF_ENABLE", 0.0, 1.0] in shown and ["AMRF_OSC", 1e6, 5.0] in shown
    undo = upload.upload(tmp_path, "fake", log=lambda *_: None)["undo"]
    assert (link.values["AMRF_ENABLE"], link.values["AMRF_OSC"]) == (1, 5)
    shown = [list(c) for c in upload.upload(undo, "fake", log=lambda *_: None, dry_run=True)["changes"]]
    assert ["AMRF_ENABLE", 1.0, 0.0] in shown and ["AMRF_OSC", 5.0, 1e6] in shown
    redo = upload.upload(undo, "fake", log=lambda *_: None)["undo"]
    assert (link.values["AMRF_ENABLE"], link.values["AMRF_OSC"]) == (0, 1e6)
    upload.upload(redo, "fake", log=lambda *_: None)
    assert (link.values["AMRF_ENABLE"], link.values["AMRF_OSC"]) == (1, 5)


def test_a_guard_limit_that_the_user_raised_for_a_rough_vehicle_stays(monkeypatch, tmp_path):
    """docs/flight-test.md: AMRF_OSC = 1.5 times the hover SRate for a vehicle with much vibration."""
    link = _script_vehicle(monkeypatch, tmp_path, AMRF_ENABLE=1.0, AMRF_OSC=30.0)
    assert not any("AMRF" in c[0] for c in upload.upload(tmp_path, "fake", log=lambda *_: None, dry_run=True)["changes"])
    assert upload.upload(tmp_path, "fake", log=lambda *_: None)["warnings"] == []
    assert link.values["AMRF_OSC"] == 30


def test_an_upload_to_a_quadplane_resets_the_feedforward_and_names_a_second_notch(monkeypatch, tmp_path):
    names = {"Q_ENABLE", "Q_A_RAT_RLL_P", "Q_A_RAT_RLL_FF", "Q_A_RAT_YAW_FF", "INS_HNTC2_ENABLE", "SCR_ENABLE"}
    link = ListingLink(names, current=dict.fromkeys(names, 1.0))
    _setup(monkeypatch, tmp_path, link)
    (tmp_path / "ardumorph.param").write_text("Q_ENABLE,1\nQ_A_RAT_RLL_P,0.1\nSCR_ENABLE,1\n", encoding="utf-8")
    r = upload.upload(tmp_path, "fake", log=lambda *_: None, dry_run=True)
    changes = [list(c) for c in r["changes"]]
    assert ["Q_A_RAT_RLL_FF", 1.0, 0.0] in changes and ["Q_A_RAT_YAW_FF", 1.0, 0.0] in changes
    assert any("INS_HNTC2_ENABLE" in w for w in r["warnings"])


def test_a_dropped_set_with_a_late_old_value_is_sent_again(monkeypatch):
    """The answer to an earlier question arrived in place of the lost set: the upload stopped with a half-written tune."""
    link = FakeLink({"A"})
    answers = [_msg(param_value=0.1), None, _msg(param_value=0.2)]
    sent = []
    link.param_set_send = lambda *x: sent.append(x)
    link.recv_match = lambda **_: answers.pop(0)
    assert upload._set(link, "A", 0.2) == 0.2 and len(sent) == 2


def test_an_undo_brings_back_a_value_that_a_failed_upload_hides(monkeypatch, tmp_path):
    """The failed upload switched the notch off, and its frequency is not in the list then: the undo switched the notch on with the new frequency."""
    link = FakeLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_ENABLE", "INS_HNTCH_FREQ"})
    _setup(monkeypatch, tmp_path, link)
    monkeypatch.setattr(upload, "_old_script", lambda *_: (None, None))
    link.values |= {"ATC_RAT_RLL_P": 0.135, "SCR_ENABLE": 1.0, "INS_HNTCH_ENABLE": 1.0, "INS_HNTCH_FREQ": 80.0}
    (tmp_path / "ardumorph.param").write_text("ATC_RAT_RLL_P,0.18\n", encoding="utf-8")
    undo = upload.upload(tmp_path, "fake", log=lambda *_: None)["undo"]
    (tmp_path / "ardumorph.param").write_text("INS_HNTCH_ENABLE,0\nINS_HNTCH_FREQ,120\nNOT_THERE,1\n", encoding="utf-8")

    def reboot(m, *_):
        m.known = m.known - {"INS_HNTCH_FREQ"} if m.values["INS_HNTCH_ENABLE"] == 0 else m.known | {"INS_HNTCH_FREQ"}
        return m

    monkeypatch.setattr(upload, "_reboot", reboot)
    with pytest.raises(RuntimeError, match="NOT_THERE"):
        upload.upload(tmp_path, "fake", log=lambda *_: None)
    upload.upload(undo, "fake", log=lambda *_: None)
    assert link.values == {"ATC_RAT_RLL_P": 0.135, "SCR_ENABLE": 1.0, "INS_HNTCH_ENABLE": 1.0, "INS_HNTCH_FREQ": 80.0}
