"""The package's layering rules (CLAUDE.md section 2; the reasons are in docs/architecture.md section 4), checked on
the source: every module's imports are read with `ast`, so a rule breaks here before it breaks a process (an import
the lab machine cannot satisfy, or the vision process pulling in the controller).

Rules that today's code doesn't meet yet are checked against KNOWN_DEBT (the debt ratchet, below)."""

import ast
from pathlib import Path

import pytest

from bouncer import paths

PACKAGE = paths.ROOT / "bouncer"


def module_name(path, root=paths.ROOT):
    rel = path.relative_to(root).with_suffix("")
    parts = rel.parts[:-1] if rel.name == "__init__" else rel.parts
    return ".".join(parts)


def imports(path, root=paths.ROOT):
    """[(imported module, inside a function?)] for every import in the file. `from a import b` yields both a and a.b
    (b may be a module or a name; the rules only ask about prefixes). Relative imports are resolved."""
    tree = ast.parse(path.read_text(), filename=str(path))
    name = module_name(path, root)
    package = name if path.name == "__init__.py" else name.rsplit(".", 1)[0]
    found = []

    def visit(node, in_function):
        for child in ast.iter_child_nodes(node):
            inner = in_function or isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda))
            if isinstance(child, ast.Import):
                found.extend((a.name, in_function) for a in child.names)
            elif isinstance(child, ast.ImportFrom):
                base = child.module or ""
                if child.level:
                    anchor = package.split(".")[: len(package.split(".")) - (child.level - 1)]
                    base = ".".join(anchor + ([base] if base else []))
                found.append((base, in_function))
                found.extend((f"{base}.{a.name}", in_function) for a in child.names)
            visit(child, inner)

    visit(tree, False)
    return found


MODULES = {module_name(p): p for p in sorted(PACKAGE.rglob("*.py"))}


def under(name, *prefixes):
    return any(name == p or name.startswith(p + ".") for p in prefixes)


def offenders(modules, banned, top_level_only=False):
    return sorted({(m, imp) for m in modules for imp, in_fn in imports(MODULES[m])
                   if under(imp, *banned) and not (top_level_only and in_fn)})


def violations(modules, banned):
    """{(module, banned entry it imports)}: the coarse form KNOWN_DEBT is written in (one line per module and banned
    prefix, however many names the module takes from it)."""
    return {(m, b) for m in modules for imp, _ in imports(MODULES[m]) for b in banned if under(imp, b)}


def ratchet(found, known):
    """(new violations, stale debt entries), both sorted. Both must be empty: a violation not on the list is new
    debt, and a listed one that no longer happens has been fixed and its line must go."""
    return sorted(found - known), sorted(known - found)


def test_the_package_is_where_the_rules_look():
    assert "bouncer.bounce.control.loop" in MODULES and "bouncer.vision.pipeline" in MODULES and len(MODULES) > 40
    assert "bouncer.pickplace.demo" in MODULES


# The two tasks, one directory each. Bounce: bouncer/bounce/ (the controller, its simulator, the vision side's
# sender, the ball link between the two processes, its lab tools). Pick-and-place: bouncer/pickplace/.
TASK_PACKAGES = ["bouncer.bounce", "bouncer.pickplace"]
BOUNCE = [m for m in MODULES if under(m, "bouncer.bounce")]
PICKPLACE = [m for m in MODULES if under(m, "bouncer.pickplace")]
TOOLS = [m for m in MODULES if under(m, "bouncer.tools")]
LAYERS = [m for m in MODULES if under(m, "bouncer.robot", "bouncer.vision")]   # the task-neutral layers

# What the shared modules still hold for the bounce task only (CLAUDE.md section 4). The task-neutral layers must not
# use it. Seen only when imported by name (`from bouncer.geometry import PaddlePose`), not through a module object.
# (Bounce's settings are in bouncer/bounce/config.py, so importing them is a task import, caught by the rules below.)
BOUNCE_ONLY_SHARED = ["bouncer.geometry.PaddlePose"]


# The debt ratchet. Each rule below that today's code doesn't meet yet lists its known violations, as (module, what
# it imports). A violation that isn't listed fails its test, and so does a listed one that no longer happens: when
# you fix debt, delete its line. Never add a line to make a test pass; move the code toward the layers instead
# (CLAUDE.md section 4). The phase 0 plan (docs/plans/2026-12-17-1200-refactor-parallel-lanes-phase0-plan.md, U3
# and U5) clears most of these.
KNOWN_DEBT = {
    "tools import no task": {
        ("bouncer.tools.lite6_check", "bouncer.bounce"),   # bounce's RunConfig: the paddle model, start pose, guard
    },
    "robot/ and vision/ use nothing bounce-only from the shared modules": {
        ("bouncer.robot.backend", "bouncer.geometry.PaddlePose"),     # send_pose_guarded, the bounce task's
                                                                      # adapter onto send_tcp_pose
    },
}


def check_against_debt(rule, found):
    new, stale = ratchet(found, KNOWN_DEBT[rule])
    assert new == [], f"{rule}: new violations (CLAUDE.md section 2): {new}"
    assert stale == [], f"{rule}: fixed, so delete these lines from KNOWN_DEBT: {stale}"


def test_tools_import_no_task():
    """A lab command for one task belongs to that task, so each lane owns all of its code (docs/adr/0002)."""
    check_against_debt("tools import no task", violations(TOOLS, TASK_PACKAGES))


def test_the_neutral_layers_use_nothing_bounce_only_from_the_shared_modules():
    check_against_debt("robot/ and vision/ use nothing bounce-only from the shared modules",
                       violations(LAYERS, BOUNCE_ONLY_SHARED))


def test_the_ratchet_reports_new_and_fixed_debt():
    known = {("a", "x"), ("b", "y")}
    assert ratchet({("a", "x"), ("b", "y")}, known) == ([], [])
    assert ratchet({("a", "x"), ("b", "y"), ("c", "z")}, known) == ([("c", "z")], [])     # new debt
    assert ratchet({("a", "x")}, known) == ([], [("b", "y")])                             # fixed, still listed


def test_nothing_imports_the_tools():
    """Tools are the top of the stack: the command table names them as strings, and no module outside tools/
    imports one."""
    assert offenders([m for m in MODULES if m not in TOOLS], ["bouncer.tools"]) == []


# The controller: everything in bounce/control/ but live.py (the control process's command, which builds the
# backends).
CONTROL = [m for m in MODULES if under(m, "bouncer.bounce.control") and m != "bouncer.bounce.control.live"]


def test_the_controller_imports_no_hardware_simulator_or_vision():
    banned = ["bouncer.robot", "bouncer.vision", "bouncer.bounce.sim", "bouncer.bounce.sender", "bouncer.bounce.tools",
              "bouncer.tools", "bouncer.pickplace", "socket", "cv2", "xarm", "mujoco", "aniposelib", "OCP"]
    assert offenders(CONTROL, banned) == []


def test_the_two_bounce_processes_share_only_the_ball_link_and_the_shared_modules():
    """The vision process (bounce/sender.py) and the control process (bounce/control/live.py) never import each
    other's side, so neither drags in the other's dependencies (OpenCV and aniposelib; MuJoCo and the xArm SDK)."""
    assert offenders(["bouncer.bounce.sender"], ["bouncer.bounce.control", "bouncer.bounce.sim",
                                                 "bouncer.robot"]) == []
    control_process = [m for m in BOUNCE if under(m, "bouncer.bounce.control")]
    assert offenders(control_process, ["bouncer.vision", "bouncer.bounce.sender"]) == []


SHARED = ["bouncer.config", "bouncer.geometry", "bouncer.paths", "bouncer.results", "bouncer.scene"]


def test_the_shared_modules_import_no_subpackage():
    """Both processes and both tasks import these, so they must not drag any of their code in."""
    assert offenders(SHARED, ["bouncer.bounce", "bouncer.pickplace", "bouncer.robot", "bouncer.vision",
                              "bouncer.tools"]) == []


def test_vision_imports_no_task_robot_or_tools():
    vision = [m for m in MODULES if under(m, "bouncer.vision")]
    assert offenders(vision, ["bouncer.bounce", "bouncer.pickplace", "bouncer.robot", "bouncer.tools"]) == []


def test_the_arm_side_knows_nothing_of_the_tasks_vision_or_tools():
    robot = [m for m in MODULES if under(m, "bouncer.robot")]
    assert offenders(robot, ["bouncer.bounce", "bouncer.pickplace", "bouncer.vision", "bouncer.tools"]) == []


def test_the_two_tasks_stay_apart():
    """Bounce and pick-and-place never import each other: what both need belongs in robot/, vision/ or the shared
    modules, written for any task."""
    assert offenders(PICKPLACE, ["bouncer.bounce", "bouncer.tools"]) == []
    assert offenders(BOUNCE, ["bouncer.pickplace"]) == []


def test_nothing_outside_pickplace_imports_it():
    """The command table (bouncer/__main__.py) names its modules as strings; nothing else reaches into the task."""
    assert offenders([m for m in MODULES if m not in PICKPLACE], ["bouncer.pickplace"]) == []


def test_only_the_cell_mesh_tool_imports_opencascade_and_only_inside_functions():
    allowed = ["bouncer.tools.cell_meshes"]
    assert offenders([m for m in MODULES if m not in allowed], ["OCP"]) == []
    assert offenders(allowed, ["OCP"], top_level_only=True) == []         # --help and the tests run without it


def test_only_vision_imports_aniposelib_and_only_inside_functions():
    allowed = [m for m in MODULES if under(m, "bouncer.vision")]
    assert offenders([m for m in MODULES if m not in allowed], ["aniposelib"]) == []
    assert offenders(allowed, ["aniposelib"], top_level_only=True) == []  # it pins OpenCV below 5: tests run without it


def test_only_the_lite6_backend_and_the_tools_import_the_xarm_sdk_and_only_inside_functions():
    allowed = [m for m in MODULES if m == "bouncer.robot.lite6" or under(m, "bouncer.tools")]
    assert offenders([m for m in MODULES if m not in allowed], ["xarm"]) == []
    assert offenders(allowed, ["xarm"], top_level_only=True) == []        # simulator and tests never need the SDK


@pytest.mark.parametrize("name", sorted(MODULES))
def test_no_module_imports_tests_or_spike_or_loads_code_by_path(name):
    tree = ast.parse(MODULES[name].read_text())
    assert offenders([name], ["tests", "spike", "_path"]) == []
    calls = {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
    assert not calls & {"spec_from_file_location", "SourceFileLoader", "run_path", "load_source"}
    syspath = [n for n in ast.walk(tree) if isinstance(n, ast.Attribute) and n.attr == "path"
               and isinstance(n.value, ast.Name) and n.value.id == "sys"]
    assert syspath == [], "sys.path is not touched inside the package"


def test_only_paths_works_out_file_locations():
    """Every location comes from bouncer/paths.py, so a module can move inside the package without losing its data."""
    assert [m for m, p in MODULES.items() if m != "bouncer.paths" and "__file__" in p.read_text()] == []


def test_the_rules_catch_a_violation(tmp_path):
    """The checker itself: a module-level xarm import and a relative import into the controller are both seen."""
    p = tmp_path / "bouncer" / "vision" / "bad.py"
    p.parent.mkdir(parents=True)
    p.write_text("import xarm.wrapper\nfrom ..control import loop\n\ndef f():\n    import cv2\n")
    found = imports(p, root=tmp_path)
    assert ("xarm.wrapper", False) in found
    assert ("bouncer.control.loop", False) in found
    assert ("cv2", True) in found


def test_module_names():
    assert module_name(PACKAGE / "bounce" / "control" / "loop.py") == "bouncer.bounce.control.loop"
    assert module_name(PACKAGE / "vision" / "__init__.py") == "bouncer.vision"
    assert isinstance(MODULES["bouncer"], Path)
