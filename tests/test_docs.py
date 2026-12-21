"""The documentation agrees with the code: a command or an option in one of them and not in the other fails."""

import argparse
import re
from pathlib import Path

import pytest

from ardumorph import cli

DOCS = Path(__file__).resolve().parent.parent / "docs"


def _commands(monkeypatch) -> dict:
    """{command: {long option: all its forms}} of the parser of cli.main."""
    seen = {}

    def stop(self, *_args, **_kwargs):
        sub = next(a for a in self._actions if isinstance(a, argparse._SubParsersAction))
        seen.update({name: {a.option_strings[-1]: a.option_strings for a in p._actions if a.option_strings and a.dest != "help"} for name, p in sub.choices.items()})
        raise SystemExit

    monkeypatch.setattr(argparse.ArgumentParser, "parse_args", stop)
    with pytest.raises(SystemExit):
        cli.main([])
    return seen


def test_commands_md_has_every_command_and_option(monkeypatch):
    sections = re.split(r"^## ", (DOCS / "commands.md").read_text(encoding="utf-8"), flags=re.M)[1:]
    documented = {m[1]: s for s in sections if (m := re.match(r"`([\w-]+)`", s))}
    commands = _commands(monkeypatch)
    assert set(documented) == set(commands)
    for name, options in commands.items():
        usage = " ".join(re.findall(r"^ardumorph .*$", documented[name], flags=re.M))
        given = set(re.findall(r"--[a-z][\w-]*", usage))
        missing = {o for o, forms in options.items() if not any(re.search(rf"(?<![\w-]){f}(?![\w-])", documented[name]) for f in forms)}
        assert not missing and not given - set(options), (name, "not documented:", missing, "not in the CLI:", given - set(options))
