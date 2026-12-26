"""The MCP server for AI agents: the tools through a real MCP client, in the process and over stdio."""

import asyncio
import json
import sys
from pathlib import Path

import pytest

pytest.importorskip("mcp.client", reason="needs the mcp extra")

from mcp import Client, StdioServerParameters  # noqa: E402

from ardumorph import mcp_server, upload  # noqa: E402
from ardumorph.spec import KEYS  # noqa: E402

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


def use(*calls, target=None):
    """The result of each (tool, arguments): (is_error, text)."""
    async def run():
        async with Client(target or mcp_server.server()) as client:
            results = [await client.call_tool(name, arguments) for name, arguments in calls]
            return [(r.is_error, r.content[0].text) for r in results]
    return asyncio.run(run())


def one(tool, **arguments):
    error, text = use((tool, arguments))[0]
    assert not error, text
    return json.loads(text) if text[0] in "{[" else text


def test_the_tools_tell_a_client_which_of_them_change_something():
    async def run():
        async with Client(mcp_server.server()) as client:
            return (await client.list_tools()).tools
    tools = {t.name: t for t in asyncio.run(run())}
    assert set(tools) == {"spec_guide", "find_parts", "design_airframe", "check_airframe", "tune_airframe", "calibrate_airframe", "analyze_log", "preview_upload", "upload_tune"}
    assert all(t.description and all("description" in p for p in t.input_schema["properties"].values()) for t in tools.values())
    assert {n for n, t in tools.items() if t.annotations.destructive_hint} == {"tune_airframe", "calibrate_airframe", "upload_tune"}  # they replace files
    assert {n for n, t in tools.items() if t.annotations.read_only_hint} == {"spec_guide", "find_parts", "design_airframe", "check_airframe", "analyze_log"}


def test_the_guide_has_the_format_and_the_examples():
    guide = one("spec_guide")
    assert "[battery]" in guide and "quad10" in guide
    assert one("spec_guide", example="quad10") == (EXAMPLES / "quad10.toml").read_text(encoding="utf-8")
    error, text = use(("spec_guide", {"example": "../pyproject"}))[0]
    assert error and "quad10" in text


def test_requirements_give_a_specification_that_the_check_accepts():
    r = one("design_airframe", requirements={"hover_min": 15, "payload_kg": 0.3, "rotors": 4, "cells": 6})
    from ardumorph.spec import to_toml
    assert one("check_airframe", spec=to_toml(r["options"][0]["spec"]))["thrust_to_weight"][1] > 1.9
    wing = one("design_airframe", vehicle="plane", requirements={"flight_min": 40, "payload_kg": 0.3})["options"][0]
    assert wing["flight_min"] >= 39 and len(wing["spec"]["wings"]) == 3
    error, text = use(("design_airframe", {"requirements": {"rotors": 5}}))[0]
    assert error and "4, 6 or 8" in text


def test_parts_are_found_by_words_and_limited():
    found = one("find_parts", kind="motors", query="emax 1106 4500")
    assert found["matches"] == 1 and found["parts"][0]["motor"]["kv"] == 4500
    for kind, table in (("motors", "motor"), ("props", "prop"), ("batteries", "battery")):  # the table goes into the specification as it is
        assert all(set(p[table]) <= KEYS[table] for p in one("find_parts", kind=kind, limit=50)["parts"])
    many = one("find_parts", kind="props", query="", limit=3)
    assert len(many["parts"]) == 3 and many["matches"] > 3


def test_check_takes_a_file_or_the_text_and_an_error_names_the_field(tmp_path):
    text = (EXAMPLES / "quad10.toml").read_text(encoding="utf-8")
    a, b = one("check_airframe", spec=text), one("check_airframe", spec=str(EXAMPLES / "quad10.toml"))
    assert a == b and 0.1 < a["hover_throttle"][0] < 0.5 and any(f["label"] == "Hover time" for f in a["figures"])
    bad = use(("check_airframe", {"spec": text.replace("cells = 4", "cells = -4")}), ("check_airframe", {"spec": str(tmp_path / "no.toml")}))
    assert all(error for error, _ in bad)
    assert "battery.cells" in bad[0][1] and "no.toml" in bad[1][1]


def test_a_tune_writes_the_files_and_reports_the_margins(tmp_path):
    (tmp_path / "ardumorph.lua").write_text("-- old", encoding="utf-8")
    r = one("tune_airframe", spec=str(EXAMPLES / "plane.toml"), out_dir=str(tmp_path))
    assert sorted(p.name for p in tmp_path.iterdir()) == sorted(Path(f).name for f in r["files"])  # no script of an older tune stays
    assert r["safe"] is True and all(c["ok"] for c in r["checks"]) and {c["check"] for c in r["checks"]} >= {"phase margin", "gain margin"}
    assert "report" not in r and len(json.dumps(r)) < 6000  # short: the files hold the rest


def test_an_upload_needs_the_token_of_a_preview_of_the_same_files_and_device(monkeypatch, tmp_path):
    """A bare confirm=true from the agent is no proof that the user saw anything: the token ties the upload to one preview."""
    seen = []
    changes = [["SCR_HEAP_SIZE", 65536.0, 131072.0], ["A", None, 0.123456], ["LOG_BITMASK", 176126.0, 65535.0]]
    monkeypatch.setattr(upload, "upload", lambda folder, device, **kw: seen.append((device, kw["dry_run"])) or {"set": 3, "script": "ardumorph.lua", "removed": None, "undo": "u", "backup": "b", "warnings": [], "changes": changes, "vehicle": "a1"})
    param = tmp_path / "ardumorph.param"
    param.write_text("A,1\n", encoding="utf-8")
    where = {"out_dir": str(tmp_path), "device": "COM3"}
    first = one("preview_upload", **where)
    assert first["changes"] == changes and first["script"] == "ardumorph.lua"  # no rounding: the user approves these values
    go = {"token": first["token"]}
    refused = use(("upload_tune", where), ("upload_tune", where | {"token": "x"}), ("upload_tune", where | go | {"device": "COM4"}))
    param.write_text("A,2\n", encoding="utf-8")  # another tune in the same folder
    refused += use(("upload_tune", where | go))
    assert all(error for error, _ in refused) and all("preview_upload" in text for _, text in refused[1:])
    param.write_text("A,1\n", encoding="utf-8")
    done = one("upload_tune", **where, **go)
    assert done["set"] == 3 and done["undo"] == "u" and "removed" in first
    assert use(("upload_tune", where | go))[0][0]  # one upload for one preview
    assert seen == [("COM3", True), ("COM3", False)]
    error, text = use(("preview_upload", where | {"out_dir": str(tmp_path / "none")}))[0]
    assert error and "ardumorph.param" in text


def test_the_serial_ports_need_no_tune(monkeypatch):
    monkeypatch.setattr(mcp_server.app, "ports", lambda: ["COM7"])
    assert one("preview_upload") == {"ports": ["COM7"]}


def test_a_calibration_does_not_replace_its_own_specification(monkeypatch, tmp_path):
    spec = tmp_path / "a.toml"
    spec.write_text("x = 1", encoding="utf-8")
    error, text = use(("calibrate_airframe", {"spec": str(spec), "log": "x.bin", "out": str(tmp_path / "." / "a.toml")}))[0]
    assert error and "another path" in text and spec.read_text(encoding="utf-8") == "x = 1"


def test_a_tailsitter_that_touches_the_ground_has_its_own_check():
    r = {"phase_margin": [50.0], "gain_margin": [8.0], "limits": [45.0, 6.0],
         "disturbance": {"ok": False, "error": 20.0, "limit": 45.0, "dash": 15.0, "dash_limit": 30.0, "ground": True}}
    assert [c["check"] for c in mcp_server._checks(r) if not c["ok"]] == ["stays above the ground, large disturbance"]


def test_a_path_can_hold_an_equals_sign(tmp_path):
    p = tmp_path / "m=2kg.toml"
    p.write_text((EXAMPLES / "quad5.toml").read_text(encoding="utf-8"), encoding="utf-8")
    assert "hover_throttle" in one("check_airframe", spec=f"{p}\n")
    assert use(("check_airframe", {"spec": " "}))[0][0]


def test_two_tunes_at_the_same_time_do_not_mix(monkeypatch, tmp_path):
    """An agent can call tools in parallel, and the tuner keeps its margin floor in module values: the second tune waits."""
    import time

    active, most = [], []

    def tune(d, **_):
        active.append(1)
        most.append(len(active))
        time.sleep(0.2)
        active.pop()
        raise ValueError("done")

    monkeypatch.setattr(mcp_server.app, "tune", tune)
    arguments = {"spec": str(EXAMPLES / "quad5.toml"), "out_dir": str(tmp_path)}

    async def run():
        async with Client(mcp_server.server()) as client:
            await asyncio.gather(*(client.call_tool("tune_airframe", arguments) for _ in range(3)))
    asyncio.run(run())
    assert most == [1, 1, 1]


def test_the_command_serves_over_stdio(tmp_path):
    """The real command: nothing else may write on the stdout of the protocol."""
    server = StdioServerParameters(command=sys.executable, args=["-m", "ardumorph.cli", "mcp"], env=None)
    results = use(("check_airframe", {"spec": str(EXAMPLES / "quad5.toml")}), ("tune_airframe", {"spec": str(EXAMPLES / "quad5.toml"), "out_dir": str(tmp_path)}), target=server)
    assert [error for error, _ in results] == [False, False] and (tmp_path / "ardumorph.param").is_file()


def test_an_error_of_ardumorph_itself_reaches_the_agent_as_a_text(monkeypatch):
    def broken(*args, **kwargs):
        raise TypeError("unhashable type: 'list'")
    monkeypatch.setattr(mcp_server.app, "check", broken)
    error, text = use(("check_airframe", {"spec": (EXAMPLES / "quad10.toml").read_text(encoding="utf-8")}))[0]
    assert error and "TypeError: unhashable type" in text
