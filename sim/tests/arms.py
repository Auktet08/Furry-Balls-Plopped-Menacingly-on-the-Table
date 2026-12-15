"""The controller's behaviour tests run on the UR10e setup the controller was tuned on (working point, Hand-E,
40 rad/s^2): on the Lite 6's datasheet joint acceleration (20 rad/s^2) the mirror law as tuned does not keep the
ball up (sim/README.md, "Lite 6"), so those tests would test the arm instead of the controller."""

from sim.config import RunConfig


def tuned(**kw):
    """RunConfig.for_arm("ur10e") with top-level fields set from kw."""
    c = RunConfig.for_arm("ur10e")
    for k, v in kw.items():
        setattr(c, k, v)
    return c
