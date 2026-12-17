"""ardumorph upload without a vehicle: a fake MAVLink link whose new parameters appear after a reboot."""

import pytest

from ardumorph import upload


class FakeLink:
    def __init__(self, known, refused=()):
        self.known, self.refused, self.values, self.reboots, self.pending, self.closed = set(known), set(refused), {}, 0, None, False

    def motors_armed(self):
        return False

    def param_set_send(self, name, value):
        self.pending = (name, value)

    def recv_match(self, **_):
        name, value = self.pending
        if name not in self.known:
            return None
        self.values[name] = value if name not in self.refused else value + 1
        return type("Msg", (), {"param_value": self.values[name]})()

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
