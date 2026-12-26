"""Command line checks."""

import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from ardumorph import cli, surrogate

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


@pytest.mark.parametrize("payload", ["99", "nan", "-1"])
def test_gazebo_export_refuses_a_payload_that_is_not_in_the_specification(tmp_path, payload):
    """Before, a payload of 99 kg gave a 100 kg model of a vehicle of 2.1 kg, and nan gave the empty vehicle."""
    with pytest.raises(SystemExit) as exit_info:
        cli.main(["gazebo-export", str(SPEC), str(tmp_path / "out"), "--payload", payload])
    assert "payload must be from 0 to 1 kg" in exit_info.value.code and not (tmp_path / "out").exists()


@pytest.mark.parametrize("vehicles", ["0", "-3"])
def test_train_needs_a_vehicle(vehicles, capsys):
    with pytest.raises(SystemExit):
        cli.main(["train", "--vehicles", vehicles])
    assert "use 1 or more" in capsys.readouterr().err


@pytest.fixture
def quick_train(monkeypatch):
    """`train` without PyTorch and without the tuner. Gives the list of the datasets that it made and of the files that it wrote."""
    made, wrote = [], []
    monkeypatch.setitem(sys.modules, "torch", SimpleNamespace(cuda=SimpleNamespace(is_available=lambda: False)))
    monkeypatch.setattr(surrogate, "make_dataset", lambda count, *a, **k: made.append(count) or {"ok": np.ones(count, bool)})
    monkeypatch.setattr(surrogate, "train", lambda data: {"vehicles": len(data["ok"])})
    monkeypatch.setattr(np, "savez_compressed", lambda path, **k: wrote.append(Path(path)))
    return made, wrote


def test_a_small_training_run_does_not_replace_the_installed_model(tmp_path, quick_train, capsys):
    """Before, a try of the command with 6 vehicles replaced the model of the installed package."""
    shipped = Path(cli.__file__).parent / "data" / "surrogate.npz"
    cli.main(["train", "--vehicles", "6", "--work", str(tmp_path)])
    assert "The installed model did not change" in capsys.readouterr().out
    cli.main(["train", "--vehicles", str(cli.TRAIN_MIN), "--work", str(tmp_path)])
    cli.main(["train", "--vehicles", "6", "--work", str(tmp_path), "--model", str(tmp_path / "mine")])
    assert "did not change" not in capsys.readouterr().out
    assert quick_train[1] == [tmp_path / "surrogate.npz", shipped, tmp_path / "mine.npz"]


def test_training_makes_a_new_dataset_after_a_change_of_the_tuner(tmp_path, quick_train, monkeypatch):
    train = lambda: cli.main(["train", "--vehicles", "6", "--work", str(tmp_path)])
    train()
    train()
    assert quick_train[0] == [6]  # the second run uses the dataset again
    monkeypatch.setattr(surrogate, "tuner_code", lambda: "changed")
    train()
    assert quick_train[0] == [6, 6]


def test_the_code_of_the_tuner_has_all_the_modules_that_make_the_dataset():
    script = ("import sys; from ardumorph import surrogate, tune; v = surrogate.sample_vehicles(1, 0); surrogate.invariants_of(v)\n"
              "tune.tune(surrogate.plants_of(v), iters=1, pair=surrogate.pairs(1)); print(*(m for m in sys.modules if m.startswith('ardumorph.')))")
    out = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, check=True).stdout
    assert {f"ardumorph.{name}" for name in surrogate.DATASET_SOURCES} >= set(out.split())


def test_each_module_loads_first():
    """`import ardumorph.frames` as the first import gave a circular import error."""
    names = sorted(p.stem for p in Path(cli.__file__).parent.glob("*.py") if not p.stem.startswith("__") and p.stem != "gazebo")  # gazebo needs Gazebo
    script = ("import importlib, sys\nfor name in sys.argv[1:]:\n    for m in [m for m in sys.modules if m.startswith('ardumorph')]:\n        del sys.modules[m]\n"
              "    importlib.import_module('ardumorph.' + name)\n")
    done = subprocess.run([sys.executable, "-c", script, *names], capture_output=True, text=True)
    assert done.returncode == 0, done.stderr[-600:]


def test_design_writes_a_specification_that_loads(tmp_path, capsys):
    from ardumorph.spec import load_spec

    out = tmp_path / "new.toml"
    cli.main(["design", "--hover-min", "15", "--payload-kg", "0.3", "--rotors", "4", "--cells", "4", "-o", str(out)])
    assert "option 1: 4 motors" in capsys.readouterr().out
    assert load_spec(out).cells == 4
    with pytest.raises(SystemExit) as exit_info:
        cli.main(["design", "--hover-min", "60", "--takeoff-kg", "0.5", "--payload-kg", "0.4", "--rotors", "4", "--cells", "4"])
    assert "no design meets" in exit_info.value.code
