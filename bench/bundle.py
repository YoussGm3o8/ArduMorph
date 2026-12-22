"""Put a private Python with ArduMorph next to the desktop app, so that a user installs nothing.

    python bench/bundle.py PUBLISH_FOLDER WHEEL [--python 3.13] [--offline]

It copies the relocatable Python of uv to PUBLISH_FOLDER/python, installs WHEEL with the upload and CAD extras in it, and tunes one
example with it. The app uses this Python before all others (DesktopTuner.ResolvePython). Needs uv.
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
UNUSED = ("test", "idlelib", "tkinter", "turtledemo", "ensurepip", "lib2to3", "__pycache__", "tcl", "Doc", "include", "libs", "share", "Scripts", "tcl8*", "tk8*", "itcl*", "thread*tcl*",
          "tcl*.dll", "tk*.dll", "_tkinter*", "_test*", "EXTERNALLY-MANAGED", "*.pdb", "config-3*")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", type=Path)
    ap.add_argument("wheel", type=Path)
    ap.add_argument("--python", default="3.13")
    ap.add_argument("--offline", action="store_true", help="use only what uv has already downloaded")
    args = ap.parse_args(argv)
    uv = ["uv", "--offline"] if args.offline else ["uv"]
    if not args.offline:
        subprocess.run([*uv, "python", "install", args.python], check=True)
    found = Path(subprocess.run([*uv, "python", "find", "--managed-python", "--system", args.python], check=True, capture_output=True, text=True).stdout.strip()).resolve()
    windows = sys.platform == "win32"
    source, target = found.parent if windows else found.parents[1], args.folder / "python"
    shutil.rmtree(target, ignore_errors=True)
    shutil.copytree(source, target, symlinks=True, ignore=shutil.ignore_patterns(*UNUSED))
    python = target / "python.exe" if windows else target / "bin" / "python3"
    subprocess.run([*uv, "pip", "install", "--python", str(python), "--break-system-packages", "--link-mode", "copy", f"{args.wheel.resolve()}[upload,cad]"], check=True)
    clean = {k: v for k, v in os.environ.items() if not k.startswith("PYTHON")} | {"PYTHONNOUSERSITE": "1"}
    with tempfile.TemporaryDirectory() as out:  # a copy that does not run must not reach a user
        subprocess.run([str(python.resolve()), "-m", "ardumorph.cli", "predict", str(ROOT / "examples" / "quad5.toml"), "-o", out], check=True, cwd=out, env=clean)
        if not (Path(out) / "ardumorph.param").stat().st_size:
            sys.exit("the bundled Python made no tune")
    for cache in target.rglob("__pycache__"):
        shutil.rmtree(cache, ignore_errors=True)
    size = sum(f.stat().st_size for f in target.rglob("*") if f.is_file())
    print(f"{python}: {size / 1e6:.0f} MB")


if __name__ == "__main__":
    main()
