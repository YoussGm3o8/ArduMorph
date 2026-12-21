"""Release version consistency and wheel packaging checks."""

import re
import shutil
import subprocess
import tomllib
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import pytest

import ardumorph
from ardumorph import cli

ROOT = Path(__file__).resolve().parent.parent
APP_PROJECTS = (
    ROOT / "app" / "desktop" / "ArduMorph.csproj",
    ROOT / "app" / "browser" / "ArduMorph.Browser.csproj",
)


def _pyproject_version() -> str:
    data = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    return data["project"]["version"]


def _normalize_semver_to_pep440(version: str) -> str:
    return re.sub(r"-(a|b|rc)(\d+)$", r"\1\2", version.strip())


def test_versions_match():
    expected = _pyproject_version()
    assert ardumorph.__version__ == expected
    for csproj in APP_PROJECTS:
        root = ET.fromstring(csproj.read_text(encoding="utf-8"))
        tag = root.find(".//Version")
        assert tag is not None and tag.text, f"missing <Version> in {csproj.relative_to(ROOT)}"
        assert _normalize_semver_to_pep440(tag.text) == expected, f"version mismatch in {csproj.relative_to(ROOT)}"


def test_cli_version_flag(capsys):
    with pytest.raises(SystemExit) as exit_info:
        cli.main(["--version"])
    assert exit_info.value.code == 0
    assert capsys.readouterr().out.strip() == f"ardumorph {_pyproject_version()}"


def test_wheel_includes_model_and_lua(tmp_path):
    uv = shutil.which("uv")
    if uv is None:
        pytest.skip("uv is not on PATH")
    subprocess.run([uv, "build", "--wheel", "--out-dir", str(tmp_path)], cwd=ROOT, check=True)
    wheels = list(tmp_path.glob("ardumorph-*.whl"))
    assert len(wheels) == 1
    with zipfile.ZipFile(wheels[0]) as zf:
        names = set(zf.namelist())
    assert "ardumorph/data/surrogate.npz" in names
    assert "ardumorph/lua/ardumorph.lua" in names
    assert "ardumorph/data/motors.json" in names  # the motor catalog of the app
