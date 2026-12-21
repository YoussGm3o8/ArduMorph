"""The MCP server: an AI agent describes an airframe, tunes it and loads the tune. Run it with: ardumorph mcp.

The tools are the functions of the app (app.py) with short results: large results (the parameters, the script, the report) go to files.
"""

import contextlib
import functools
import json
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

INSTRUCTIONS = """ArduMorph computes the ArduPilot 4.7 tune (PID gains, filters, Lua script) of a multirotor, helicopter, plane or VTOL from its physical data.
Order: spec_guide -> write the specification (find_parts fills motor, propeller and battery data) -> check_airframe -> tune_airframe -> preview_upload -> upload_tune.
After a 30 s hover: calibrate_airframe with the .bin log, then tune_airframe with first_flight=false. analyze_log measures the result.
Measured values are better than estimates: ask the user for the weight, the motor and the propeller. Do not guess them.
Before upload_tune, show the user the changes of preview_upload and get a clear yes. The propellers must be off."""

Spec = Annotated[str, Field(description="The airframe specification: the path of a .toml file, or the TOML text")]
OutDir = Annotated[str, Field(description="The output folder of tune_airframe")]
Log = Annotated[str, Field(description="The path of an ArduPilot DataFlash log (.bin)")]
READ = ToolAnnotations(read_only_hint=True, open_world_hint=False)
WRITE_FILES = ToolAnnotations(read_only_hint=False, destructive_hint=False, idempotent_hint=True, open_world_hint=False)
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
            return out if isinstance(out, str) else json.dumps(out, separators=(",", ":"), ensure_ascii=False)
        run.__annotations__ = fn.__annotations__ | {"return": str}
        run.annotations = annotations
        TOOLS.append(run)
        return fn
    return register


TOOLS: list = []
BUSY = threading.Lock()  # an agent can call tools in parallel: the tuner has module values, and a vehicle has one link


def _spec(text: str) -> dict:
    if "\n" not in text and "=" not in text:
        return tomllib.loads(Path(text).expanduser().read_text(encoding="utf-8"))
    return tomllib.loads(text)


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
    """Search the catalog of motors, propellers or batteries. The fields have the names of the specification fields."""
    words = query.lower().split()
    found = [p for p in (app.motors() if kind == "motors" else app.parts(kind)) if all(w in p["name"].lower() for w in words)]
    return {"matches": len(found), "parts": found[:limit]}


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
        out += [{"check": "attitude error, large disturbance", "value": d["error"], "max": d["limit"], "unit": "deg", "ok": not d["ground"] and d["error"] <= d["limit"]},
                {"check": "attitude error, hard stop", "value": d["dash"], "max": d["dash_limit"], "unit": "deg", "ok": d["dash"] <= d["dash_limit"]}]
    return out


@_tool(WRITE_FILES)
def calibrate_airframe(
    spec: Spec, log: Log,
    out: Annotated[str, Field(description="The path of the new specification (.toml)")],
) -> dict:
    """Correct a specification with the log of one hover flight (30 s in AltHold with roll, pitch and yaw stick doublets). It writes the
    new specification to out. Then call tune_airframe with it and first_flight=false."""
    from . import spec as specification

    r = app.calibrate(_spec(spec), str(Path(log).expanduser()))
    path = Path(out).expanduser().resolve()
    path.write_text(specification.to_toml(r["spec"]), encoding="utf-8")
    hover = dict(zip(("expected", "measured"), r["hover"]))
    return _short({"file": str(path), "hover_throttle": hover, "response_measured_over_expected": dict(zip(("roll", "pitch", "yaw"), r["response"])),
                   "motor_lag_measured_over_expected": r["motor_lag"], "warnings": r["warnings"]})


@_tool(READ)
def analyze_log(log: Log) -> dict:
    """Measure a flight with the tune: gain cuts of the oscillation guard, rate errors, the lowest Dmod (below 1: the slew limiter worked)
    and, with SYSID chirps, the phase margin "pm" (deg, 45 or more is good) and gain margin "gm" (dB, 6 or more is good; null: no crossing)."""
    return _short(app.analyze_log(str(Path(log).expanduser())))


def _files(out_dir: str) -> dict:
    folder = Path(out_dir).expanduser()
    if not (folder / "ardumorph.param").is_file():
        raise ValueError(f"no ardumorph.param in {folder}: run tune_airframe first")
    return {p.name: p.read_text(encoding="utf-8") for p in (folder / "ardumorph.param", folder / "ardumorph.lua") if p.is_file()}


@_tool(ToolAnnotations(read_only_hint=False, destructive_hint=False, open_world_hint=True))
def preview_upload(
    out_dir: OutDir,
    device: Annotated[str, Field(description="COM3, /dev/ttyACM0, udp:0.0.0.0:14550 or tcp:host:port. Empty: list the serial ports")] = "",
) -> dict:
    """Compare the tune with the parameters of the connected vehicle: "changes" is [[name, old or null, new]]. It saves a backup of all the
    parameters of the vehicle and sets nothing."""
    files = _files(out_dir)
    return _short(app.upload(files, device, dry_run=True)) if device else {"ports": app.ports()}


@_tool(ToolAnnotations(read_only_hint=False, destructive_hint=True, idempotent_hint=True, open_world_hint=True))
def upload_tune(
    out_dir: OutDir,
    device: Annotated[str, Field(description="The device of preview_upload")],
    confirm: Annotated[bool, Field(description="true only after the user saw the changes of preview_upload and said yes")] = False,
) -> dict:
    """Set the parameters on the flight controller, write ardumorph.lua and reboot it. The vehicle must be disarmed, with its propellers off."""
    files = _files(out_dir)
    if not confirm:
        raise ValueError("nothing was set: show the user the changes of preview_upload, then call again with confirm=true")
    return {k: v for k, v in app.upload(files, device, dry_run=False).items() if k != "changes"}


def server() -> MCPServer:
    mcp = MCPServer("ardumorph", title="ArduMorph", version=__version__, instructions=INSTRUCTIONS, log_level="WARNING")
    for fn in TOOLS:
        mcp.tool(annotations=fn.annotations, structured_output=False)(fn)
    return mcp
