"""ardumorph upload without a vehicle: a fake MAVLink link whose new parameters appear after a reboot."""

import pytest

from ardumorph import upload


class FakeLink:
    def __init__(self, known, refused=()):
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


def test_an_incomplete_list_means_no_backup_and_the_upload_goes_on(monkeypatch, tmp_path):
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE", "INS_HNTCH_FREQ"})
    link.param_fetch_all = lambda: setattr(link, "listing", [_msg(param_id="SCR_ENABLE", param_count=9, param_index=0, param_value=1.0)])
    _setup(monkeypatch, tmp_path, link)
    lines = []
    assert upload.upload(tmp_path, "fake", log=lines.append, backup_dir=tmp_path)["backup"] is None
    assert not list(tmp_path.glob("backup_*.param"))
    assert any("no backup" in line for line in lines)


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
    monkeypatch.setattr(upload, "_param_values", lambda _m: None)
    result = upload.upload(tmp_path, "fake", log=lambda *_: None)
    assert result["backup"] is None and any("no backup" in w for w in result["warnings"])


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
    (tmp_path / "ardumorph.lua").write_text("-- script", encoding="utf-8")
    monkeypatch.setattr(upload, "_put_script", lambda *_: "scripts/ardumorph.lua")
    monkeypatch.setattr(upload, "SCRIPT_START", 0.2, raising=False)
    link.param_fetch_one = lambda name: setattr(link, "pending", (name, 1.0))
    lines = []
    warnings = upload.upload(tmp_path, "fake", log=lines.append)["warnings"]
    assert any("did not start" in w for w in warnings) == (not runs)
    assert any("vehicle is ready" in line for line in lines) == runs
    assert link.closed
