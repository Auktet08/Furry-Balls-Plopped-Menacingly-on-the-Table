"""One entry point for every command: `python -m bouncer <command> [options]`, or `bouncer <command>` once the
package is installed (pip install -e .). Each command's --help lists its options.

Logging is set up here, once for every command: library modules log through `logging.getLogger(__name__)`
(INFO and up reach the terminal, on stderr); a command's own results are printed on stdout.
"""

import importlib
import logging
import sys

LOG_FORMAT = "%(levelname)s %(name)s: %(message)s"

# command -> (module with a main(argv) function, one line for the list). Grouped by lane (CLAUDE.md section 7): a
# lane adds its commands in its own group, a command for any task goes in the last one. `--help` lists them in this
# order.
COMMANDS = {
    # bounce: bouncer/bounce/ (the control process, the vision sender, the simulator)
    "live": ("bouncer.bounce.control.live",
             "the control process: ball link in, paddle poses to the arm or the sim ghost"),
    "motion-test": ("bouncer.bounce.tools.motion_test", "a scripted paddle motion through the control loop"),
    "fit-lag": ("bouncer.bounce.tools.fit_lag", "fit the command path's lag from a cycle log"),
    "send": ("bouncer.bounce.sender", "the vision sender: tracker points to the control process (live or a replay)"),
    "sim": ("bouncer.bounce.sim.run", "one simulated bounce episode"),
    "sweep": ("bouncer.bounce.sim.sweep", "simulation studies: the drop set, variant comparisons, sensitivity"),
    "r8-real": ("bouncer.bounce.tools.r8_real",
                "the predictor on recorded real flights against the sim's camera model"),
    # stereo: bouncer/vision/ and the camera tools
    "track": ("bouncer.vision.live", "the live stereo tracker with its window, takes, or --replay of a saved take"),
    "cam-check": ("bouncer.tools.cam_check", "both cameras side by side: frame rate, order, focus"),
    "detect-tune": ("bouncer.tools.detect_tune", "tune the ball detector's settings on both cameras"),
    "latency-check": ("bouncer.tools.latency_check", "the cameras' glass-to-stamp latency from screen flashes"),
    "events": ("bouncer.vision.events", "per-bounce events (impact, apex, drift) from a take's track.csv"),
    "fit-transform": ("bouncer.tools.fit_transform", "fit the tracker-to-base transform from paired points"),
    # pick-and-place: bouncer/pickplace/
    "pick-scene": ("bouncer.pickplace.scene", "the pick-and-place scene (Lite 6, gripper, can, cell) in the viewer"),
    "pick-demo": ("bouncer.pickplace.demo", "plan and simulate the pick-and-place of the can"),
    # any task: the arm and the cell (bouncer/tools/, no lane)
    "lite6-check": ("bouncer.tools.lite6_check", "read-only checks of the Lite 6 before a live run"),
    "cell-view": ("bouncer.tools.cell_view", "the cell exactly as the CAD draws it, from the meshes"),
    "cell-meshes": ("bouncer.tools.cell_meshes", "tessellate the cell CAD into meshes (needs the cad extra)"),
}


def usage():
    width = max(map(len, COMMANDS))
    lines = [f"  {name:{width}s}  {text}" for name, (_, text) in COMMANDS.items()]
    return ("usage: bouncer <command> [options]   (python -m bouncer <command> from the repository)\n\n"
            "commands:\n" + "\n".join(lines))


def main(argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    if not argv or argv[0] in ("-h", "--help"):
        print(usage(), file=sys.stdout if argv else sys.stderr)
        return 0 if argv else 2
    command, rest = argv[0], argv[1:]
    if command not in COMMANDS:
        print(f"bouncer: unknown command {command!r}\n\n{usage()}", file=sys.stderr)
        return 2
    logging.basicConfig(level=logging.INFO, format=LOG_FORMAT)
    module = importlib.import_module(COMMANDS[command][0])
    result = module.main(rest)
    return result if isinstance(result, int) else 0


if __name__ == "__main__":
    sys.exit(main())
