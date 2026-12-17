"""The package's layering rules (docs/architecture.md, section 4), checked on the source: every module's imports are
read with `ast`, so a rule breaks here before it breaks a process (an import the lab machine cannot satisfy, or the
vision process pulling in the controller)."""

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


def test_the_package_is_where_the_rules_look():
    assert "bouncer.control.loop" in MODULES and "bouncer.vision.pipeline" in MODULES and len(MODULES) > 40
    assert "bouncer.pickplace.demo" in MODULES


# The two tasks. Bounce: the controller (control/) and its simulator (sim/). Pick-and-place: pickplace/.
BOUNCE = [m for m in MODULES if under(m, "bouncer.control", "bouncer.sim")]
PICKPLACE = [m for m in MODULES if under(m, "bouncer.pickplace")]


# The controller: everything in control/ but live.py (the control process's command, which builds the backends).
CONTROL = [m for m in MODULES if under(m, "bouncer.control") and m != "bouncer.control.live"]


def test_the_controller_imports_no_hardware_simulator_or_vision():
    banned = ["bouncer.robot", "bouncer.vision", "bouncer.sim", "bouncer.tools", "bouncer.pickplace",
              "socket", "cv2", "xarm", "mujoco", "aniposelib", "OCP"]
    assert offenders(CONTROL, banned) == []


SHARED = ["bouncer.ball_link", "bouncer.config", "bouncer.geometry", "bouncer.paths", "bouncer.results",
          "bouncer.scene"]


def test_the_shared_modules_import_no_subpackage():
    """Both processes import these, so they must not drag either side's code in."""
    subpackages = ["bouncer.control", "bouncer.robot", "bouncer.vision", "bouncer.sim", "bouncer.tools",
                   "bouncer.pickplace"]
    assert offenders(SHARED, subpackages) == []


def test_vision_shares_only_the_link_config_and_geometry_with_the_control_side():
    vision = [m for m in MODULES if under(m, "bouncer.vision")]
    assert offenders(vision, ["bouncer.control", "bouncer.robot", "bouncer.sim", "bouncer.tools",
                              "bouncer.pickplace"]) == []


def test_the_arm_side_knows_nothing_of_the_controller_simulator_or_vision():
    robot = [m for m in MODULES if under(m, "bouncer.robot")]
    assert offenders(robot, ["bouncer.control", "bouncer.vision", "bouncer.sim", "bouncer.tools",
                             "bouncer.pickplace"]) == []


def test_the_two_tasks_stay_apart():
    """Bounce and pick-and-place never import each other: what both need belongs in robot/, vision/ or the shared
    modules, written for any task."""
    assert offenders(PICKPLACE, ["bouncer.control", "bouncer.sim", "bouncer.tools"]) == []
    assert offenders(BOUNCE, ["bouncer.pickplace"]) == []


def test_nothing_outside_pickplace_imports_it():
    """The command table (bouncer/__main__.py) names its modules as strings; nothing else reaches into the task."""
    assert offenders([m for m in MODULES if m not in PICKPLACE], ["bouncer.pickplace"]) == []


def test_only_the_cell_mesh_tool_imports_opencascade_and_only_inside_functions():
    allowed = ["bouncer.tools.cell_meshes"]
    assert offenders([m for m in MODULES if m not in allowed], ["OCP"]) == []
    assert offenders(allowed, ["OCP"], top_level_only=True) == []         # --help and the tests run without it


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
    assert module_name(PACKAGE / "control" / "loop.py") == "bouncer.control.loop"
    assert module_name(PACKAGE / "vision" / "__init__.py") == "bouncer.vision"
    assert isinstance(MODULES["bouncer"], Path)
