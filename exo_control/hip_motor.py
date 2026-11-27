# -*- coding: utf-8 -*-
"""髋关节 GO-M8010 电机：带 ID 校验的收发封装（原样取自 code-010 的 IdentifyingMotor）。"""

from __future__ import annotations

import time
from typing import Optional

from .drivers.motor_protocol import GO_M8010_Motor, MotorCommand, MotorState

__all__ = ["IdentifyingMotor", "MotorCommand", "MotorState"]


class IdentifyingMotor(GO_M8010_Motor):
    def __init__(
        self,
        serial_port: str,
        baudrate: int = 4000000,
        debug: bool = False,
        feedback_timeout: float = 0.1,
    ) -> None:
        super().__init__(serial_port=serial_port, baudrate=baudrate, debug=debug)
        self.feedback_timeout = feedback_timeout

    def send_recv(self, cmd: MotorCommand) -> Optional[MotorState]:
        self.ser.reset_input_buffer()
        packet = self.encrypt_cmd(cmd)
        if self.debug:
            print(f"send: {packet.hex()}")
        written = self.ser.write(packet)
        if written != len(packet):
            raise IOError("Incomplete serial write.")
        self.ser.flush()

        received = bytearray()
        deadline = time.monotonic() + self.feedback_timeout
        while time.monotonic() < deadline:
            received.extend(self.ser.read(max(1, self.ser.in_waiting)))
            while len(received) >= 16:
                if received[:2] != b"\xfd\xee":
                    del received[0]
                    continue
                state = self.decrypt_feedback(bytes(received[:16]))
                if state is None:
                    del received[0]
                    continue
                del received[:16]
                if state.motor_id == cmd.motor_id:
                    return state
        return None
