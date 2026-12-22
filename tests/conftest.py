import tomllib
from pathlib import Path

import numpy as np
import pytest

from ardumorph import predict, upset


def pytest_configure(config):
    config.addinivalue_line("markers", "upset: runs the large-disturbance check of a tailsitter tune in predict (slow)")
    # An editable install of another checkout (the WSL venv points at the main checkout) makes a worktree test that code.
    if not Path(predict.__file__).resolve().is_relative_to(Path(config.rootpath).resolve()):
        raise pytest.UsageError(f"ardumorph is imported from {predict.__file__}, not from {config.rootpath}: "
                                "run python -m pytest from the checkout, or set PYTHONPATH to it")


@pytest.fixture(autouse=True)
def _no_upset_check(request, monkeypatch):
    """predict on a tailsitter flies the large-disturbance check (about a minute). Tests that are not marked upset tune with
    no rate P floor and no check; tests/test_upset.py covers the check."""
    if request.node.get_closest_marker("upset") is None:
        monkeypatch.setattr(predict, "UPSET_CHECK", False)


@pytest.fixture(autouse=True)
def _serial_check(monkeypatch):
    """cli.main turns on the worker processes of the check (upset.use_workers) for the rest of the process: each test starts
    serial, and a test that wants workers sets upset.WORKERS itself."""
    monkeypatch.setattr(upset, "WORKERS", 1)


def example(name):
    """The parsed examples/<name>.toml."""
    return tomllib.loads((Path(__file__).resolve().parents[1] / "examples" / f"{name}.toml").read_text(encoding="utf8"))


def obj_points(file):
    """The corners (n, 3) of a Wavefront OBJ file."""
    return np.array([line.split()[1:] for line in file.read_text().splitlines() if line.startswith("v ")], float)
