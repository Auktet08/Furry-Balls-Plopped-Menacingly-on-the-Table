"""The simulation's levels: how much of the real world the simulated ball data and arm carry, from perfect ball data
on an ideal arm up to the lab's measured camera latency.

    .venv/bin/python -m bouncer sweep levels            # every level on the standard drops, side by side
    .venv/bin/python -m bouncer sim --level L1 --view   # one episode at one level

Each level is a list of RunConfig overrides (the --set syntax), applied on top of whatever else sets the config. In
a sweep they go onto each drop after its draw, so every level runs the same drops: the mount tilt, the restitution,
the drag and the arm's dead-time share stay drawn per drop at every level, and only the ball data and the arm change.

    L0  perfect ball data, ideal arm      the control law alone
    L1  perfect ball data, the Lite 6     + the simulated arm: 40 ms lag, +/-2 ms jitter, 20 rad/s^2 clamp
    L2  + camera timing                   + latency, stamp jitter, missing frames, stamp aliases, the hidden window
    L3  + noise and calibration error     the standard drop set (no overrides)
    L4  + the measured camera latency     55 ms in place of the drop set's 10-40 ms

Perfect ball data is the true ball centre in every frame at the camera's 120 Hz, available at once. The simulated
camera reads the ball after the physics step its exposure falls in, so a perfect frame's position can be up to one
step (0.5 ms, ~1 mm at bounce speeds) newer than its stamp.

The ideal arm follows the guard's joint targets with no lag, no jitter and no clamp of its own, and the mirror is
told so (tau_lag 0). The guard and the shaper are the controller's and stay as they are at every level.
"""

PERFECT_BALL = ["camera.noise=0", "camera.jitter=0", "camera.late_frac=0", "camera.alias_frac=0",
                "camera.dropout_window=0", "camera.latency=0",
                "camera.calib_offset=[0,0,0]", "camera.calib_rotvec_deg=[0,0,0]"]
NO_NOISE_OR_CALIBRATION_ERROR = ["camera.noise=0", "camera.calib_offset=[0,0,0]", "camera.calib_rotvec_deg=[0,0,0]"]
UNLIMITED = 1e9                    # rad/s, rad/s^2: an arm with no joint clamp of its own
IDEAL_ARM = ["arm.lag=0", "arm.jitter=0", f"arm.qdd_max={UNLIMITED:g}", f"arm.qd_max={[UNLIMITED] * 6}",
             "control.mirror.tau_lag=0"]
MEASURED_LATENCY_S = 0.055         # s: ~40 ms glass to stamp at 800x600 plus 12-16 ms pairing wait (CAMERAS.md, 4)

LEVELS = {
    "L0": PERFECT_BALL + IDEAL_ARM,
    "L1": PERFECT_BALL,
    "L2": NO_NOISE_OR_CALIBRATION_ERROR,
    "L3": [],
    "L4": [f"camera.latency={MEASURED_LATENCY_S}"],
}

DESCRIPTIONS = {
    "L0": "perfect ball data, ideal arm",
    "L1": "perfect ball data, simulated Lite 6",
    "L2": "+ camera timing",
    "L3": "+ noise and calibration error (standard)",
    "L4": "+ measured camera latency",
}
