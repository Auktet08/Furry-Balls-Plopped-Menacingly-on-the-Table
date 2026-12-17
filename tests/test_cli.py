"""The command line (bouncer/__main__.py): the dispatcher, and every command's module imports and answers --help
(an import error in a command shows up here, not in the lab)."""

import logging

import pytest

from bouncer import paths
from bouncer.__main__ import COMMANDS, main


@pytest.fixture(autouse=True)
def no_logging_setup(monkeypatch):
    """main() sets up logging for a real run; in the tests it would add a handler on a captured stream."""
    monkeypatch.setattr(logging, "basicConfig", lambda **kw: None)


def test_no_command_prints_the_list_and_fails(capsys):
    assert main([]) == 2
    err = capsys.readouterr().err
    assert all(name in err for name in COMMANDS)


def test_help_lists_the_commands(capsys):
    assert main(["--help"]) == 0
    out = capsys.readouterr().out
    assert all(name in out for name in COMMANDS)


def test_an_unknown_command_fails(capsys):
    assert main(["nope"]) == 2
    assert "unknown command 'nope'" in capsys.readouterr().err


@pytest.mark.parametrize("command", sorted(COMMANDS))
def test_every_command_answers_help(command, capsys):
    with pytest.raises(SystemExit) as e:
        main([command, "--help"])
    assert e.value.code == 0
    assert f"usage: bouncer {command}" in capsys.readouterr().out


def test_the_readme_lists_every_command():
    readme = (paths.ROOT / "README.md").read_text()
    assert [c for c in COMMANDS if f"`{c}`" not in readme] == []
