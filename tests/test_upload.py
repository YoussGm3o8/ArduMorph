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
    assert upload.upload(tmp_path, "fake", log=lambda *_: None) == {"set": 3, "script": None}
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

    def __init__(self, known):
        super().__init__(known)
        self.sent, self.listing = [], []

    def param_set_send(self, name, value):
        self.sent.append(name)
        super().param_set_send(name, value)

    def param_fetch_all(self):
        names = sorted(self.known)
        self.listing = [_msg(param_id=n, param_count=len(names), param_index=i) for i, n in enumerate(names)]

    def recv_match(self, **kw):
        if "condition" not in kw:
            return self.listing.pop(0) if self.listing else None
        return super().recv_match(**kw)


def test_a_parameter_that_the_firmware_does_not_have_yet_is_not_sent_before_the_reboot(monkeypatch, tmp_path):
    """Before, each such parameter was sent 3 times with a 1.5 s wait: a fresh QuadPlane has about 40 (Q_*, INS_HNTCH_*),
    3 minutes without a message. The parameter list of the firmware tells which names it has now."""
    link = ListingLink({"ATC_RAT_RLL_P", "SCR_ENABLE"})
    _setup(monkeypatch, tmp_path, link, after_reboot={"INS_HNTCH_FREQ"})
    assert upload.upload(tmp_path, "fake", log=lambda *_: None) == {"set": 3, "script": None}
    assert link.sent.count("INS_HNTCH_FREQ") == 1  # only after the reboot
    assert link.values["INS_HNTCH_FREQ"] == 80.5


def _msg(src=(1, 1), **fields):
    return type("Msg", (), {**fields, "get_srcSystem": lambda self: src[0], "get_srcComponent": lambda self: src[1]})()


class QueueLink:
    """A link that answers from a queue of messages, as a serial port with old messages still in its buffer."""

    def __init__(self, queue):
        self.queue, self.target_system, self.target_component = list(queue), 0, 0

    def param_set_send(self, name, value):
        pass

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
    assert upload.upload(tmp_path, "fake", log=lambda *_: None) == {"set": 3, "script": None}
    assert link.values["INS_HNTCH_FREQ"] == 80.5
