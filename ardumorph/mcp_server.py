"""The MCP server: an AI agent describes an airframe, tunes it and loads the tune. Run it with: ardumorph mcp.

The tools are the functions of the app (app.py) with short results: large results (the parameters, the script, the report) go to files.
"""

import contextlib
import functools
import json
import secrets
import threading
import tomllib
from pathlib import Path
from typing import Annotated, Literal

import anyio
from mcp.server.mcpserver import Context, MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from mcp_types import ToolAnnotations
from pydantic import Field

from . import __version__, app, export
from .spec import KEYS

INSTRUCTIONS = """ArduMorph computes the ArduPilot 4.7 tune (PID gains, filters, Lua script) of a multirotor, helicopter, plane or VTOL from its physical data.
Order: spec_guide -> write the specification (find_parts fills motor, propeller and battery data) -> check_airframe -> tune_airframe -> preview_upload -> upload_tune.
No vehicle yet: design_airframe finds one, in numbers, for the requirements of the user.
After a 30 s hover: calibrate_airframe with the .bin log, then tune_airframe with first_flight=false. analyze_log measures the result.
Measured values are better than estimates: ask the user for the weight, the motor and the propeller. Do not guess them.
Before upload_tune, show the user the changes, the script, the script that it removes ("removed") and the warnings of preview_upload and get a clear yes. The propellers must be off."""

Spec = Annotated[str, Field(description="The airframe specification: the path of a .toml file, or the TOML text")]
OutDir = Annotated[str, Field(description="The output folder of tune_airframe")]
Log = Annotated[str, Field(description="The path of an ArduPilot DataFlash log (.bin)")]
READ = ToolAnnotations(read_only_hint=True, open_world_hint=False)
WRITE_FILES = ToolAnnotations(read_only_hint=False, destructive_hint=True, idempotent_hint=True, open_world_hint=False)  # they replace files
MAX_LIMIT = 50


def _short(x):
    """Four significant digits: more are noise for the reader and cost tokens."""
    if isinstance(x, float):
        return float(f"{x:.4g}")
    if isinstance(x, dict):
        return {k: _short(v) for k, v in x.items()}
    return [_short(v) for v in x] if isinstance(x, (list, tuple)) else x


def _tool(annotations):
    """Register a function: its dict becomes compact JSON, and an expected error reaches the agent with its text."""
    def register(fn):
        @functools.wraps(fn)
        def run(*args, **kwargs):
            try:
                with contextlib.nullcontext() if annotations.read_only_hint else BUSY:
                    out = fn(*args, **kwargs)
            except (ValueError, OSError, RuntimeError) as error:  # SpecError, LogError, TuneError, TOML and file errors, no heartbeat
                raise ToolError(str(error)) from error
            except Exception as error:  # an error of ArduMorph: without a text, the agent cannot tell what to change
                raise ToolError(f"{type(error).__name__}: {error}") from error
            return out if isinstance(out, str) else json.dumps(out, separators=(",", ":"), ensure_ascii=False)
        run.__annotations__ = fn.__annotations__ | {"return": str}
        run.annotations = annotations
        TOOLS.append(run)
        return fn
    return register


TOOLS: list = []
PREVIEWS: dict = {}  # token of preview_upload -> (device, files)
BUSY = threading.Lock()  # an agent can call tools in parallel: the tuner has module values, and a vehicle has one link


def _spec(text: str) -> dict:
    path = _spec_path(text)
    return tomllib.loads(path.read_text(encoding="utf-8") if path else text)


def _spec_path(text: str) -> Path | None:
    """The file that the argument spec names, or None when it is TOML text."""
    text = text.strip()
    if not text:
        raise ValueError("spec is empty: give the path of a .toml file or the TOML text")
    if "\n" in text or ("=" in text and not text.endswith(".toml")):
        return None
    return Path(text).expanduser()


def _data(name: str) -> Path:
    """docs/spec.md and examples/ are in the wheel under data/; a checkout has them in its root."""
    root = Path(__file__).resolve().parent
    return root / "data" / name if (root / "data" / name).exists() else root.parent / ("docs" if name.endswith(".md") else "") / name


@_tool(READ)
def spec_guide(example: Annotated[str, Field(description="The name of an example, or empty for the format")] = "") -> str:
    """The format of the airframe specification (TOML) and the names of the examples. With a name: that example, a good start for a similar airframe."""
    names = sorted(p.stem for p in _data("examples").glob("*.toml"))
    if not example:
        return f"Examples: {', '.join(names)}\n\n" + _data("spec.md").read_text(encoding="utf-8")
    if example not in names:
        raise ValueError(f"no example {example!r}. Examples: {', '.join(names)}")
    return (_data("examples") / f"{example}.toml").read_text(encoding="utf-8")


@_tool(READ)
def find_parts(
    kind: Annotated[Literal["motors", "props", "batteries"], Field(description="The catalog")],
    query: Annotated[str, Field(description="Words that must all be in the name, for example 'emax 2207'. Empty: all")] = "",
    limit: Annotated[int, Field(ge=1, le=MAX_LIMIT, description="The largest number of parts in the result")] = 10,
) -> dict:
    """Search the catalog of motors, propellers or batteries. Each part has its name and the table for the specification:
    put "motor" in [motor], "prop" in [prop] and "battery" in [battery]. "rated_cells" is the cell range of a motor."""
    table = {"motors": "motor", "props": "prop", "batteries": "battery"}[kind]
    words = query.lower().split()
    found = [p for p in (app.motors() if kind == "motors" else app.parts(kind)) if all(w in p["name"].lower() for w in words)]
    return _short({"matches": len(found), "parts": [
        {"name": p["name"], table: {k: v for k, v in p.items() if k in KEYS[table]}}
        | ({"rated_cells": [p.get("cells_min"), p.get("cells_max")]} if "cells_max" in p else {}) for p in found[:limit]]})


@_tool(READ)
def design_airframe(
    requirements: Annotated[dict, Field(description="All optional. multirotor: hover_min, speed_ms, twr (at least); takeoff_kg, size_m, prop_in (at most); payload_kg, "
                                        "cells, rotors (4, 6, 8), chemistry (lipo, liion), avionics_w, avionics_separate (bool), altitude_m, temperature_c, "
                                        "goal (light, time, small). plane: flight_min, range_km, speed_ms, climb_ms (at least); stall_ms, takeoff_kg, span_m (at most); payload_kg, "
                                        "cruise_ms (the flight time and the range are for this airspeed), cells, chemistry, avionics_w, altitude_m, temperature_c, goal. Give only what the user asked for")],
    vehicle: Annotated[Literal["multirotor", "plane"], Field(description="The kind of vehicle to design")] = "multirotor",
) -> dict:
    """Find the best multirotors or planes for a set of requirements: motor, propeller, battery, ESC and frame or wing in numbers, not products. It takes some
    seconds. "spec" is a specification for check_airframe. "blocked": no design exists, and one of these changes is enough. The user
    chooses the products: put their values in the specification."""
    return _short(app.design({**requirements, "vehicle": vehicle}))


@_tool(READ)
def check_airframe(spec: Spec) -> dict:
    """Check a specification in less than a second: hover throttle and thrust to weight (no payload, full payload), hover time, currents,
    warnings, the values that ArduMorph estimated, and the motor order. Compare them with the real vehicle before a tune."""
    r = app.check(_spec(spec))
    return _short({"hover_throttle": r["hover"], "thrust_to_weight": r["thrust_to_weight"], "figures": r["figures"], "warnings": r["warnings"],
                   "estimated": r["estimated"], "motors": [{k: m[k] for k in ("number", "x", "y", "spin")} for m in r["motors"]]})


@_tool(WRITE_FILES)
def tune_airframe(
    spec: Spec,
    out_dir: Annotated[str, Field(description="The folder for ardumorph.param, ardumorph.lua and report.md. Files of an older tune are replaced")],
    ctx: Context,
    first_flight: Annotated[bool, Field(description="More margin for a vehicle that has not flown. false after a calibration")] = True,
    profile: Annotated[Literal["standard", "sport"], Field(description="sport: less margin, faster. Only for a calibrated multirotor")] = "standard",
) -> dict:
    """Compute the tune and write its files. It takes seconds to a few minutes. Returns the safety checks, the gains and the warnings.
    When "safe" is false, do not fly the tune: change the airframe."""
    last = [0.0]

    def progress(x):
        if x - last[0] >= 0.05:
            last[0] = x
            anyio.from_thread.run(ctx.report_progress, float(x), 1.0)

    r = app.tune(_spec(spec), first_flight=first_flight, profile=profile, progress=progress)
    checks = _checks(r)
    out = Path(out_dir).expanduser().resolve()
    gains = {g["label"]: {a["axis"]: {k: a[k] for k in ("P", "I", "D", "FF", "angle_P")} for a in g["axes"]} for g in r["gains"]}
    return _short({"safe": all(c["ok"] for c in checks), "checks": checks, "gains": gains, "warnings": r["warnings"],
                   "outside_training_range": r["maiden"], "bandwidth_factor": r["factor"], "files": export.write_files(out, r["files"])})


def _checks(r: dict) -> list[dict]:
    """The rows of the Safety table of the app: the worst axis of each margin against its limit."""
    from . import tune

    cross = (tune.PM_CROSS_LIMIT, tune.GM_CROSS_LIMIT)
    out = []
    for prefix, name, limits in (("", "", r["limits"]), ("cross_", ", wrong mass estimate", cross), ("stall_", ", wing stall", cross)):
        for (key, unit), limit in zip((("phase_margin", "deg"), ("gain_margin", "dB")), limits):
            if prefix + key in r:
                value = min(r[prefix + key])
                out.append({"check": key.replace("_", " ") + name, "value": value, "min": limit, "unit": unit, "ok": value >= limit})
    if d := r.get("disturbance"):
        out += [{"check": "attitude error, large disturbance", "value": d["error"], "max": d["limit"], "unit": "deg", "ok": d["error"] <= d["limit"]},
                {"check": "attitude error, hard stop", "value": d["dash"], "max": d["dash_limit"], "unit": "deg", "ok": d["dash"] <= d["dash_limit"]},
                {"check": "stays above the ground, large disturbance", "ok": not d["ground"]}]
    return out


@_tool(WRITE_FILES)
def calibrate_airframe(
    spec: Spec, log: Log,
    out: Annotated[str, Field(description="The path of the new specification (.toml)")],
) -> dict:
    """Correct a specification with the log of one hover flight (30 s in AltHold with roll, pitch and yaw stick doublets). It writes the
    new specification to out. Then call tune_airframe with it and first_flight=false."""
    from . import spec as specification

    path, source = Path(out).expanduser().resolve(), _spec_path(spec)
    if source and source.resolve() == path:
        raise ValueError("out is the file of spec: give another path. A second calibration of the result would correct it twice")
    r = app.calibrate(_spec(spec), str(Path(log).expanduser()))
    path.write_text(specification.to_toml(r["spec"]), encoding="utf-8")
    hover = dict(zip(("expected", "measured"), r["hover"]))
    return _short({"file": str(path), "hover_throttle": hover, "response_measured_over_expected": dict(zip(("roll", "pitch", "yaw"), r["response"])),
                   "motor_lag_measured_over_expected": r["motor_lag"], "warnings": r["warnings"]})


@_tool(READ)
def analyze_log(
    log: Log, spec: Annotated[str | None, Field(description="The specification of the vehicle, as text or a path: then a hover log without a chirp also gives margins")] = None,
) -> dict:
    """Measure a flight with the tune: gain cuts of the oscillation guard, rate errors, the lowest Dmod (below 1: the slew limiter worked), failed transitions with the reason
    and, with SYSID chirps, the phase margin "pm" (deg, 45 or more is good) and gain margin "gm" (dB, 6 or more is good). null: the response has no crossing in the band of the chirp. "not measured": noise hides it, so it can be low.
    "noise" has the motor noise and the filters. A change of a parameter there is right only if the "Check first" line before it is true: ask the user.
    "flown" (with spec) has the margins without a chirp as [low, high]. "verdict": good, near (the limit), unknown (wind), high (gains), low (gains, or I or angle P is too high) or wrong (too little margin): for these three, calibrate_airframe, then tune_airframe.
    The numbers are for calm air. They do not include an ESC with more than about 7 ms of delay or a frame that is softer than usual."""
    out = app.analyze_log(None if spec is None else _spec(spec), str(Path(log).expanduser()))
    out |= {k: v for k, v in out.pop("calibration", {}).items() if k.startswith("flown")}
    out["noise"] = out.pop("noise_text")  # the lines: a change comes after its condition
    return _short(out)


def _files(out_dir: str) -> dict:
    folder = Path(out_dir).expanduser()
    if not (folder / "ardumorph.param").is_file():
        raise ValueError(f"no ardumorph.param in {folder}: run tune_airframe first")
    return {p.name: p.read_bytes() for p in (folder / "ardumorph.param", folder / "ardumorph.lua") if p.is_file()}


@_tool(ToolAnnotations(read_only_hint=False, destructive_hint=False, open_world_hint=True))
def preview_upload(
    out_dir: OutDir = "",
    device: Annotated[str, Field(description="COM3, /dev/ttyACM0, udp:0.0.0.0:14550 or tcp:host:port. Empty: list the serial ports")] = "",
) -> dict:
    """Compare the tune with the parameters of the connected vehicle: "changes" is [[name, old or null, new]], "script" is the Lua script
    that the upload writes, and "removed" is the old script that it removes. It saves a backup of all the parameters of the vehicle and sets nothing. "token" is for upload_tune."""
    if not device:
        return {"ports": app.ports()}
    files = _files(out_dir)
    r = app.upload(str(Path(out_dir).expanduser()), device, dry_run=True)  # not _short: the user approves these values
    token = secrets.token_hex(4)
    PREVIEWS[token] = (device, files, r["vehicle"])
    changes = [[name, *(x if x is None else float(f"{x:.7g}") for x in values)] for name, *values in r["changes"]]  # a float32 has 7 digits
    return {k: r[k] for k in ("script", "removed", "backup", "warnings")} | {"changes": changes, "token": token}


@_tool(ToolAnnotations(read_only_hint=False, destructive_hint=True, idempotent_hint=True, open_world_hint=True))
def upload_tune(
    out_dir: OutDir,
    device: Annotated[str, Field(description="The device of preview_upload")],
    token: Annotated[str, Field(description="The token of preview_upload. Use it only after the user saw the changes and said yes")],
) -> dict:
    """Set the parameters on the flight controller, write ardumorph.lua and reboot it. The vehicle must be disarmed, with its propellers off.
    "undo" is a folder with the old parameters and the old script. To undo the upload, give this folder as out_dir to preview_upload, then to upload_tune."""
    files = _files(out_dir)
    if PREVIEWS.get(token, ())[:2] != (device, files):
        raise ValueError("nothing was set: no preview_upload of these files on this device has this token. Call preview_upload and show the user the changes")
    vehicle = PREVIEWS.pop(token)[2]  # one upload for one preview
    return {k: v for k, v in app.upload(str(Path(out_dir).expanduser()), device, dry_run=False, vehicle=vehicle).items() if k != "changes"}


def server() -> MCPServer:
    mcp = MCPServer("ardumorph", title="ArduMorph", version=__version__, instructions=INSTRUCTIONS, log_level="WARNING")
    for fn in TOOLS:
        mcp.tool(annotations=fn.annotations, structured_output=False)(fn)
    return mcp
