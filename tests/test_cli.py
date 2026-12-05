"""Command line checks."""

from pathlib import Path

import pytest

from ardumorph import cli

SPEC = Path(__file__).parent.parent / "examples" / "quad10.toml"


def test_predict_writes_the_three_files(tmp_path, capsys):
    cli.main(["predict", str(SPEC), "-o", str(tmp_path / "out"), "--iters", "150"])
    param, script, report = (tmp_path / "out" / name for name in ("ardumorph.param", "ardumorph.lua", "report.md"))
    assert "ATC_RAT_RLL_P," in param.read_text()
    assert "local DATA = {" in script.read_text()
    assert report.read_text().startswith("# ArduMorph report: quad10")
    assert "Wrote" in capsys.readouterr().out


def test_bad_spec_gives_an_error_message(tmp_path):
    bad = tmp_path / "bad.toml"
    bad.write_text(SPEC.read_text().replace("kv = 920", ""))
    with pytest.raises(SystemExit) as exit_info:
        cli.main(["predict", str(bad), "-o", str(tmp_path / "out")])
    assert exit_info.value.code == "error: missing field motor.kv"
    assert not (tmp_path / "out").exists()
