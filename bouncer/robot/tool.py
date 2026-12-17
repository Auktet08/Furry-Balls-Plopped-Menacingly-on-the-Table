"""What is mounted on the flange, as the arm needs to know it: where its TCP is (the point every pose names) and what
it weighs (the controller's dynamics). Each task builds its own: the bounce task's paddle (bouncer/bounce/paddle.py),
pick-and-place's gripper later. Lite6Backend sets both on the controller at start-up.

Every value here is from CAD or a guess until it is measured on the arm (docs/measurements-to-verify.md).
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Tool:
    name: str                     # for printouts ("paddle", "gripper")
    tcp_offset: tuple             # the TCP in the flange frame: (x, y, z) mm, then (roll, pitch, yaw) rad, in
                                  # bouncer/robot/lite6.py rpy_to_matrix's convention (set_tcp_offset's arguments)
    payload_kg: float             # mass of everything on the flange, kg
    payload_com_mm: tuple         # its centre of mass in the flange frame, mm

    def __post_init__(self):
        if len(self.tcp_offset) != 6 or len(self.payload_com_mm) != 3:
            raise ValueError(f"Tool {self.name!r}: tcp_offset takes 6 numbers and payload_com_mm 3")
        object.__setattr__(self, "tcp_offset", tuple(float(v) for v in self.tcp_offset))
        object.__setattr__(self, "payload_com_mm", tuple(float(v) for v in self.payload_com_mm))
