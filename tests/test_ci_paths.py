"""CI's path rules (.github/changed_jobs.py) against the code. A simulation check in CI runs only when a changed file
matches one of its job's patterns, so a pattern that misses something the check's command loads would let a change
through unchecked. Here the import graph (read with `ast` as in test_architecture.py, imports inside functions
included) is followed from each command's module: every module reached, and every repository file it reads through
`bouncer.paths`, must match the job's patterns."""

import ast
import io
import runpy

import pytest

from bouncer import paths
from bouncer.__main__ import COMMANDS
from tests.test_architecture import MODULES, imports

RULES = runpy.run_path(str(paths.ROOT / ".github" / "changed_jobs.py"))
JOBS, EVERY_JOB, jobs_for = RULES["JOBS"], RULES["EVERY_JOB"], RULES["jobs_for"]

COMMAND_OF_JOB = {"pickplace": "pick-demo", "dropset": "sweep"}   # job -> the command it runs


def submodule_path(name="mujoco_menagerie"):
    """The menagerie submodule's path, from .gitmodules (where a new pin shows in a diff)."""
    lines = (paths.ROOT / ".gitmodules").read_text().splitlines()
    found = [ln.split("=", 1)[1].strip() for ln in lines if ln.strip().startswith("path") and name in ln]
    assert len(found) == 1, found
    return found[0]


# What each name in bouncer.paths means to a CI job that reaches it: a file in git, as a change to it shows in a diff
# (a new menagerie pin shows as the submodule's path), or an output. A name in neither (a calibration, a take, the
# generated cell meshes) isn't in git, so CI has no copy and the job's command can't run there.
IN_GIT = {
    "MENAGERIE": submodule_path(),
    "BOUNDS": paths.BOUNDS.relative_to(paths.ROOT).as_posix(),
    "CELL_CAD": paths.CELL_CAD.relative_to(paths.ROOT).as_posix(),
    "CONFIG": "config/any.json",
}
OUTPUTS = {"RESULTS"}   # the sweep writes a result folder; the baseline it reads is named in ci.yml (all jobs run)


def module_of(imported):
    """The bouncer module an import loads: the longest prefix of the name that is one (`from a.b import C`)."""
    parts = imported.split(".")
    return next((".".join(parts[:i]) for i in range(len(parts), 0, -1) if ".".join(parts[:i]) in MODULES), None)


def reachable(start):
    """Every bouncer module that running `start` can load: its imports, theirs, and the packages above each."""
    seen, todo = set(), [start]
    while todo:
        name = todo.pop()
        if name in seen:
            continue
        seen.add(name)
        parts = name.split(".")
        todo += [".".join(parts[:i]) for i in range(1, len(parts))]
        todo += [m for imp, _ in imports(MODULES[name]) if (m := module_of(imp))]
    return seen


def path_names(modules):
    """The bouncer.paths names the modules use: `paths.X` or `from bouncer.paths import X`."""
    used = set()
    for m in modules:
        for node in ast.walk(ast.parse(MODULES[m].read_text())):
            if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id == "paths":
                used.add(node.attr)
            elif isinstance(node, ast.ImportFrom) and node.module == "bouncer.paths":
                used |= {a.name for a in node.names}
    return used


def file_of(module):
    return MODULES[module].relative_to(paths.ROOT).as_posix()


def test_every_path_dependent_job_has_its_command():
    assert set(COMMAND_OF_JOB) == set(JOBS)
    for command in COMMAND_OF_JOB.values():
        assert command in COMMANDS


@pytest.mark.parametrize("job", sorted(JOBS))
def test_a_change_to_any_module_the_command_can_load_runs_the_job(job):
    loaded = reachable(COMMANDS[COMMAND_OF_JOB[job]][0])
    assert len(loaded) > 3                        # the walk got past the command's own package
    missed = sorted(file_of(m) for m in loaded if not jobs_for([file_of(m)])[job])
    assert not missed, f"{job}: add patterns to .github/changed_jobs.py for {missed}"


@pytest.mark.parametrize("job", sorted(JOBS))
def test_a_change_to_any_repository_file_the_command_reads_runs_the_job(job):
    used = path_names(reachable(COMMANDS[COMMAND_OF_JOB[job]][0])) - OUTPUTS
    unknown = sorted(used - set(IN_GIT))
    assert not unknown, f"{job} reads {unknown}: not in git, so CI can't run it (or add the name to IN_GIT/OUTPUTS)"
    missed = sorted(IN_GIT[name] for name in used if not jobs_for([IN_GIT[name]])[job])
    assert not missed, f"{job}: add patterns to .github/changed_jobs.py for {missed}"


def test_the_walk_follows_imports_inside_functions():
    # the sweep loads the simulator's world only inside its worker function
    assert "bouncer.bounce.sim.world" in reachable("bouncer.bounce.sim.sweep")


def test_every_pattern_names_something_in_the_repository():
    for pattern in {*EVERY_JOB, *(p for pats in JOBS.values() for p in pats)}:
        if "*" in pattern:
            assert any(paths.ROOT.glob(pattern)), pattern
        else:
            assert (paths.ROOT / pattern).exists(), pattern


@pytest.mark.parametrize("changed, expected", [
    ([], {"pickplace": False, "dropset": False}),
    (["docs/architecture.md", "README.md", "results/x/runs.json"], {"pickplace": False, "dropset": False}),
    (["bouncer/vision/stereo.py", "tests/test_stereo.py"], {"pickplace": False, "dropset": False}),
    (["bouncer/pickplace/demo.py"], {"pickplace": True, "dropset": False}),
    (["bouncer/bounce/control/mirror.py"], {"pickplace": False, "dropset": True}),
    (["bouncer/robot/guard.py"], {"pickplace": True, "dropset": True}),
    (["bouncer/geometry.py"], {"pickplace": True, "dropset": True}),      # a shared module
    (["bouncer/tools/fit_transform.py"], {"pickplace": False, "dropset": False}),
    (["third_party/mujoco_menagerie"], {"pickplace": True, "dropset": True}),
    (["workspace_bounds/bounds.yaml"], {"pickplace": True, "dropset": True}),
    ([".github/workflows/ci.yml"], {"pickplace": True, "dropset": True}),
    (["pyproject.toml"], {"pickplace": True, "dropset": True}),
    (["", "docs/x.md"], {"pickplace": False, "dropset": False}),          # a blank line from the diff
])
def test_which_jobs_a_change_runs(changed, expected):
    assert jobs_for(changed) == expected


def test_a_folder_pattern_matches_inside_it_and_a_file_pattern_stays_in_its_folder():
    matches = RULES["matches"]
    assert matches("bouncer/robot/guard.py", "bouncer/robot/")
    assert not matches("bouncer/robotics.py", "bouncer/robot/")
    assert matches("bouncer/scene.py", "bouncer/*.py")
    assert not matches("bouncer/bounce/config.py", "bouncer/*.py")
    assert matches("pyproject.toml", "pyproject.toml") and not matches("pyproject.toml.bak", "pyproject.toml")


def test_the_script_reads_names_one_per_line_or_nul_separated(capsys, monkeypatch):
    monkeypatch.setattr("sys.stdin", io.StringIO("docs/a.md\0bouncer/pickplace/scene.py\0"))
    assert RULES["main"]([]) == 0
    assert capsys.readouterr().out.splitlines() == ["pickplace=true", "dropset=false"]
    assert RULES["main"](["--all"]) == 0
    assert capsys.readouterr().out.splitlines() == ["pickplace=true", "dropset=true"]
    assert RULES["main"](["--bogus"]) == 2
