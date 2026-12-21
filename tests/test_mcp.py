"""The MCP server for AI agents: the tools through a real MCP client, in the process and over stdio."""

import asyncio
import json
import sys
from pathlib import Path

import pytest

pytest.importorskip("mcp.client", reason="needs the mcp extra")

from mcp import Client, StdioServerParameters  # noqa: E402

from ardumorph import mcp_server, upload  # noqa: E402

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
    assert set(tools) == {"spec_guide", "find_parts", "check_airframe", "tune_airframe", "calibrate_airframe", "analyze_log", "preview_upload", "upload_tune"}
    assert all(t.description and all("description" in p for p in t.input_schema["properties"].values()) for t in tools.values())
    assert {n for n, t in tools.items() if t.annotations.destructive_hint} == {"upload_tune"}
    assert {n for n, t in tools.items() if t.annotations.read_only_hint} == {"spec_guide", "find_parts", "check_airframe", "analyze_log"}


def test_the_guide_has_the_format_and_the_examples():
    guide = one("spec_guide")
    assert "[battery]" in guide and "quad10" in guide
    assert one("spec_guide", example="quad10") == (EXAMPLES / "quad10.toml").read_text(encoding="utf-8")
    error, text = use(("spec_guide", {"example": "../pyproject"}))[0]
    assert error and "quad10" in text


def test_parts_are_found_by_words_and_limited():
    found = one("find_parts", kind="motors", query="emax 1106 4500")
    assert found["matches"] == 1 and found["parts"][0]["kv"] == 4500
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


def test_an_upload_needs_the_confirmation_and_the_preview_sets_nothing(monkeypatch, tmp_path):
    seen = []
    monkeypatch.setattr(upload, "upload", lambda folder, device, **kw: seen.append(kw["dry_run"]) or {"set": 0, "script": None, "backup": "b", "warnings": [], "changes": [["A", None, 1.0]]})
    (tmp_path / "ardumorph.param").write_text("A,1\n", encoding="utf-8")
    where = {"out_dir": str(tmp_path), "device": "COM3"}
    assert one("preview_upload", **where)["changes"] == [["A", None, 1.0]] and seen == [True]
    error, text = use(("upload_tune", where))[0]
    assert error and "confirm" in text and seen == [True]
    one("upload_tune", **where, confirm=True)
    assert seen == [True, False]
    assert "ports" in one("preview_upload", out_dir=str(tmp_path))
    error, text = use(("preview_upload", where | {"out_dir": str(tmp_path / "none")}))[0]
    assert error and "ardumorph.param" in text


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
