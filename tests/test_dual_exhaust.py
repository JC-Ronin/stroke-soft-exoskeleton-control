"""双泵泄气顺序测试：先停泵，再按停止时的阀位决定泄气顺序（不固定），两个关节轮流泄气若干次。

不访问任何硬件：用假的 MotorHAT 记录每次阀、泵驱动值，并替换 sleep。
"""

import sys
import time
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from exo_control.config import build_config  # noqa: E402
from exo_control.pneumatics import dual_pump  # noqa: E402


class FakeMotor:
    def __init__(self, name, log):
        self.name, self.log = name, log

    def setSpeed(self, speed):
        self.log.append((self.name, int(speed)))

    def run(self, _mode):
        pass


class FakeMotorHAT:
    FORWARD, RELEASE = 1, 2


class DualExhaustTests(unittest.TestCase):
    def controller(self, ankle_on, knee_on, switched_at=None):
        controller = dual_pump.PneumaticController(build_config("dual_pump"))
        self.log, self.sleeps = [], []
        controller.mh = FakeMotorHAT()
        controller.valves = {joint: FakeMotor(f"{joint}_valve", self.log) for joint in dual_pump.JOINTS}
        controller.pumps = {joint: FakeMotor(f"{joint}_pump", self.log) for joint in dual_pump.JOINTS}
        # 默认阀位切换于 10 秒前，视为已稳定，不触发等待。
        since = time.monotonic() - 10 if switched_at is None else switched_at
        for joint, on in (("ankle", ankle_on), ("knee", knee_on)):
            state = controller.joints[joint]
            state.valve_on, state.switched_at = on, since
        return controller

    def run_exhaust(self, controller):
        with mock.patch.object(dual_pump.time, "sleep", side_effect=self.sleeps.append):
            controller._run_exhaust_sequence()

    def first_index(self, name, speed):
        return next(i for i, entry in enumerate(self.log) if entry == (name, speed))

    def test_pumps_stop_before_any_valve_moves(self):
        controller = self.controller(ankle_on=False, knee_on=True)
        self.run_exhaust(controller)
        self.assertEqual(self.log[:2], [("ankle_pump", 0), ("knee_pump", 0)])

    def test_closed_ankle_valve_vents_first(self):
        # 踝阀停止时为 0：先切到 255 保持 duration 秒，再切回 0；之后膝阀（原为 255）同样处理。
        controller = self.controller(ankle_on=False, knee_on=True)
        self.run_exhaust(controller)
        self.assertLess(self.first_index("ankle_valve", 255), self.first_index("knee_valve", 0))
        self.assertEqual(self.sleeps, [0.5] * 12)

    def test_closed_knee_valve_vents_first(self):
        controller = self.controller(ankle_on=True, knee_on=False)
        self.run_exhaust(controller)
        self.assertLess(self.first_index("knee_valve", 255), self.first_index("ankle_valve", 0))
        self.assertEqual(self.sleeps, [0.5] * 12)

    def test_joints_alternate_for_each_cycle(self):
        # 默认 0.5 秒 × 6 次：踝、膝轮流泄气，每个关节各 6 次、共 3 秒。
        controller = self.controller(ankle_on=False, knee_on=False)
        self.run_exhaust(controller)
        vents = [name for name, speed in self.log if name.endswith("_valve") and speed == 255]
        self.assertEqual(vents, ["ankle_valve", "knee_valve"] * 6)

    def test_exhaust_cycles_override(self):
        controller = self.controller(ankle_on=False, knee_on=False)
        controller.config.exhaust_cycles, controller.config.exhaust_stage_duration = 2, 1.0
        self.run_exhaust(controller)
        self.assertEqual(self.sleeps, [1.0] * 4)

    def test_recently_switched_valve_waits_for_steady_state(self):
        controller = self.controller(ankle_on=False, knee_on=False, switched_at=time.monotonic())
        self.run_exhaust(controller)
        # 第一次 sleep 为等待阀位稳定（约 0.5 秒），之后才是轮流泄气。
        self.assertTrue(0.4 < self.sleeps[0] <= dual_pump.EXHAUST_VALVE_STEADY_SECONDS)
        self.assertEqual(self.sleeps[1:], [0.5] * 12)


if __name__ == "__main__":
    unittest.main()
