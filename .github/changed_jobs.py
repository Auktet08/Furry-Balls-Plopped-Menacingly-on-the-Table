"""Which of CI's path-dependent jobs a change needs (.github/workflows/ci.yml, job "changes").

    git diff --name-only -z --no-renames BASE HEAD | python3 .github/changed_jobs.py   # pickplace=true ...
    python3 .github/changed_jobs.py --all                                              # every job

Changed files come in on stdin, one per line or NUL-separated (-z: no quoting of unusual names; --no-renames: a
moved file counts at its old path and its new one).

A job runs when a changed file matches one of its patterns. A pattern is a folder (ending in /), a file, or a file
pattern inside one folder (bouncer/*.py: the shared modules, not the subpackages). A change to CI itself or to the
dependencies (pyproject.toml: a new MuJoCo can move every drop) runs every job.

tests/test_ci_paths.py checks the patterns against the code: every module a job's command can import, and the data
it reads, must match one of the job's patterns. Standard library only: CI runs this before installing anything.
"""

import sys
from fnmatch import fnmatchcase
from posixpath import dirname

EVERY_JOB = (".github/", "pyproject.toml")

# The arm models both simulations load: the menagerie submodule's pinned commit, and where it is fetched from.
MODELS =("third_party/mujoco_menagerie", ".gitmodules")

JOBS = {
    # bouncer pick-demo --check: the pick-and-place task, the arm layer it is moving to, the shared modules, the
    # models (the Lite 6 and the gripper) and the cell files (one cell description is the target, CLAUDE.md section 4)
    "pickplace": ("bouncer/pickplace/", "bouncer/robot/", "bouncer/*.py", "workspace_bounds/", *MODELS),
    # bouncer sweep dropset --baseline: the bounce task (controller and simulator), the arm layer, the shared modules,
    # the Lite 6 model and the cell (the bounce scene adds its boxes)
    "dropset": ("bouncer/bounce/", "bouncer/robot/", "bouncer/*.py", "workspace_bounds/", *MODELS),
}


def matches(path, pattern):
    if pattern.endswith("/"):
        return path.startswith(pattern)
    if "*" in pattern:
        return dirname(path) == dirname(pattern) and fnmatchcase(path, pattern)
    return path == pattern


def jobs_for(paths):
    """{job: True if it must run} for the changed files (repository-relative, / separated)."""
    paths = [p for p in paths if p]
    every = any(matches(p, pat) for p in paths for pat in EVERY_JOB)
    return {job: every or any(matches(p, pat) for p in paths for pat in pats) for job, pats in JOBS.items()}


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv == ["--all"]:
        run = dict.fromkeys(JOBS, True)
    elif not argv:
        run = jobs_for(sys.stdin.read().replace("\0", "\n").splitlines())
    else:
        print(__doc__, file=sys.stderr)
        return 2
    for job, needed in run.items():
        print(f"{job}={'true' if needed else 'false'}")
        print(f"{job}: {'runs' if needed else 'skipped'}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
