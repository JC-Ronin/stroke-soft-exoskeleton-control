"""方案读取、参数校验与配置合并的测试（只依赖标准库，可在电脑或树莓派上运行）。

    python -m unittest discover -s tests
"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from exo_control import profiles  # noqa: E402
from exo_control.config import build_config  # noqa: E402


class ProfileTests(unittest.TestCase):
    def test_profiles_and_dual_is_default(self):
        items = profiles.list_profiles()
        self.assertEqual([item["id"] for item in items], ["dual_pump", "single_pump", "only_gait"])
        self.assertTrue(items[0]["default"])
        self.assertFalse(items[1]["default"] or items[2]["default"])
        self.assertEqual(items[0]["hardware_warning"], "")
        self.assertIn("改接", items[1]["hardware_warning"])
        self.assertEqual([item["session_mode"] for item in items], ["", "", "only-gait"])

    def test_only_gait_profile_disables_actuators(self):
        # 仅步态采集：不助力、无可调参数，校验时禁止打开电机或气动。
        gait = profiles.list_profiles()[2]
        self.assertEqual(gait["tunables"], [])
        c = build_config("only_gait")
        self.assertEqual(c.session_mode, "only-gait")
        self.assertFalse(c.hip_motor_enabled or c.pneumatic_enabled)
        self.assertEqual(build_config("dual_pump").session_mode, "")
        with self.assertRaises(ValueError):
            profiles.validate_overrides(profiles.load_profile("only_gait"), {"hip_motor_enabled": True})

    def test_tunables_carry_defaults(self):
        dual = profiles.list_profiles()[0]
        defaults = {item["key"]: item["default"] for item in dual["tunables"]}
        self.assertEqual(defaults["extension_peak_torque"], 6.0)
        self.assertEqual(defaults["flexion_peak_torque"], -6.0)
        self.assertEqual(defaults["ankle_pressure_upper_kpa"], 100.0)
        self.assertIs(defaults["hip_motor_enabled"], True)
        for item in dual["tunables"]:
            self.assertIsNotNone(item["default"], item["key"])

    def test_unknown_profile_rejected(self):
        with self.assertRaises(ValueError):
            profiles.load_profile("../common")
        with self.assertRaises(ValueError):
            build_config("code-010")


class OverrideTests(unittest.TestCase):
    def setUp(self):
        self.dual = profiles.load_profile("dual_pump")

    def test_accepts_valid_values(self):
        clean = profiles.validate_overrides(self.dual, {
            "extension_peak_torque": 4, "pump_hold_speed": 100.0,
            "hip_motor_enabled": False, "assist_side": "left",
        })
        self.assertEqual(clean["extension_peak_torque"], 4.0)
        self.assertIsInstance(clean["pump_hold_speed"], int)

    def test_rejects_unlisted_key(self):
        with self.assertRaises(ValueError):
            profiles.validate_overrides(self.dual, {"linux_motor_port": "/dev/ttyUSB0"})
        with self.assertRaises(ValueError):
            profiles.validate_overrides(self.dual, {"pressure_upper_kpa": 80})  # 单泵专属参数

    def test_rejects_out_of_range_and_bad_types(self):
        for bad in (
            {"extension_peak_torque": 12},
            {"flexion_peak_torque": 1},
            {"pump_fast_speed": 300},
            {"pump_hold_speed": 10.5},
            {"hip_motor_enabled": 1},
            {"extension_peak_torque": True},
            {"extension_peak_torque": float("nan")},
            {"assist_side": "both"},
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                profiles.validate_overrides(self.dual, bad)


class ConfigTests(unittest.TestCase):
    def test_dual_defaults_match_code014(self):
        c = build_config("dual_pump")
        self.assertEqual(c.pneumatic_variant, "dual_pump")
        self.assertEqual((c.ankle_valve_channel, c.knee_valve_channel, c.ankle_pump_channel, c.knee_pump_channel),
                         (1, 2, 3, 4))
        self.assertEqual(c.motor_id_to_side, {0: "left", 1: "right"})
        self.assertIn("1.4:1.0", c.linux_left_insole_port)
        self.assertEqual(c.web_port, 8080)

    def test_single_defaults_match_code013(self):
        c = build_config("single_pump")
        self.assertEqual(c.pneumatic_variant, "single_pump")
        self.assertEqual((c.pump_channel, c.knee_valve_channel, c.ankle_valve_channel), (3, 2, 1))
        self.assertIn("1.1:1.0", c.linux_left_insole_port)
        self.assertFalse(hasattr(c, "ankle_pump_channel"))

    def test_overrides_applied(self):
        c = build_config("dual_pump", {"extension_peak_torque": 3.5, "knee_pressure_upper_kpa": 60})
        self.assertEqual(c.extension_peak_torque, 3.5)
        self.assertEqual(c.knee_pressure_upper_kpa, 60.0)
        self.assertEqual(c.overrides["extension_peak_torque"], 3.5)

    def test_cross_field_validation(self):
        with self.assertRaises(ValueError):
            build_config("dual_pump", {"pump_fast_speed": 100, "pump_hold_speed": 200})

    def test_each_call_returns_fresh_config(self):
        # 通信检查会改写 assist_side / motor_id，重新检查必须从干净配置开始。
        first = build_config("dual_pump")
        first.assist_side = "left"
        self.assertEqual(build_config("dual_pump").assist_side, "right")


if __name__ == "__main__":
    unittest.main()
