"""气动方案模块接口与控制主体装配测试（需要 numpy，在树莓派 rpi5-gpio 环境运行）。

不访问任何串口或 I2C 硬件。
"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from exo_control.config import build_config  # noqa: E402
from exo_control.pneumatics import VARIANTS, PneumaticMode, get_variant  # noqa: E402

try:
    import numpy  # noqa: F401
    HAS_NUMPY = True
except ImportError:
    HAS_NUMPY = False

API = ("PneumaticController", "validate", "record_fields", "build_panel", "update_panel",
       "PNEUMATIC_LABELS", "SUBTITLE")


class FakeBridge:
    linked = False
    state = {}

    def imu_ready(self):
        return True


class VariantTests(unittest.TestCase):
    def test_variant_api(self):
        for name in VARIANTS:
            module = get_variant(name)
            for attr in API:
                self.assertTrue(hasattr(module, attr), f"{name}.{attr}")
        with self.assertRaises(ValueError):
            get_variant("triple_pump")

    def test_record_fields_before_init(self):
        # 未初始化硬件时快照也必须能写入 CSV。
        expected = {
            "dual_pump": {"pneumatic_mode", "ankle_pump_speed", "knee_sensor_kpa", "dorsiflexion_bag_kpa",
                          "extension_bag_kpa", "pneumatic_trigger", "pneumatic_error"},
            "single_pump": {"pneumatic_mode", "pump_speed", "pressure_sensor_ain0_kpa",
                            "active_pressure_min_kpa", "pneumatic_trigger", "pneumatic_error"},
        }
        for name in VARIANTS:
            module = get_variant(name)
            controller = module.PneumaticController(build_config(name))
            fields = module.record_fields(controller.snapshot())
            self.assertTrue(expected[name] <= set(fields), name)
            self.assertEqual(fields["pneumatic_mode"], PneumaticMode.IDLE.value)

    def test_disabled_pneumatics_skip_hardware(self):
        for name in VARIANTS:
            module = get_variant(name)
            controller = module.PneumaticController(build_config(name, {"pneumatic_enabled": False}))
            controller.initialize()  # 不得导入或打开 I2C
            self.assertEqual(controller.snapshot().mode, PneumaticMode.RELEASED)
            controller.request_mode(PneumaticMode.EXTENSION, "test")
            self.assertEqual(controller.snapshot().mode, PneumaticMode.RELEASED)


@unittest.skipUnless(HAS_NUMPY, "需要 numpy")
class ApplicationTests(unittest.TestCase):
    def test_application_wiring(self):
        from exo_control.application import Application
        from exo_control.preflight import HardwarePreflight, InsoleOnlyPreflight

        for name in VARIANTS:
            app = Application(build_config(name), FakeBridge())
            self.assertIs(type(app.check), HardwarePreflight)
            self.assertEqual(app.variant, get_variant(name))
            updates, control, feedback, torque, pneumatic = app.snapshot()
            self.assertEqual(torque, 0.0)
            self.assertIsNone(feedback)

        app = Application(build_config("dual_pump", {"hip_motor_enabled": False}), FakeBridge())
        self.assertIs(type(app.check), InsoleOnlyPreflight)


if __name__ == "__main__":
    unittest.main()
