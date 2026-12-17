import numpy as np
import pytest

from bouncer import scene
from bouncer.bounce.config import PhysicsConfig
from bouncer.bounce.paddle import paddle_tool
from bouncer.config import Lite6Config
from bouncer.robot.lite6 import tcp_offset_from_model
from bouncer.robot.tool import Tool


def test_a_tool_keeps_its_numbers_as_floats_and_refuses_the_wrong_count():
    tool = Tool("gripper", [0, 0, 120, 0, 0, 0], 0.4, [0, 0, 60])
    assert tool.tcp_offset == (0.0, 0.0, 120.0, 0.0, 0.0, 0.0) and tool.payload_com_mm == (0.0, 0.0, 60.0)
    with pytest.raises(ValueError, match="6 numbers"):
        Tool("bad", [0, 0, 120], 0.4, [0, 0, 60])


def test_the_paddle_tool_is_the_model_face_and_the_configured_payload():
    arm = scene.Arm(scene.build_model(PhysicsConfig(), ball=False))
    cfg = Lite6Config()
    tool = paddle_tool(arm, cfg)
    assert tool.name == "paddle" and tool.payload_kg == cfg.payload_kg
    assert list(tool.payload_com_mm) == cfg.payload_com_mm
    np.testing.assert_allclose(tool.tcp_offset, tcp_offset_from_model(arm))
