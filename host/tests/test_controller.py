import importlib.util
import io
from contextlib import redirect_stdout
from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock, patch


def load_controller(pygame, serial):
    path = Path(__file__).resolve().parents[1] / "controller.py"
    spec = importlib.util.spec_from_file_location("scara_controller", path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {"pygame": pygame, "serial": serial}):
        spec.loader.exec_module(module)
    return module


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.pygame = MagicMock()
        self.serial = MagicMock()
        self.controller = load_controller(self.pygame, self.serial)

    def test_axis_deadzone_and_endpoints(self):
        self.assertEqual(self.controller.shape_axis(0.1), 0)
        self.assertEqual(self.controller.shape_axis(1), 1)
        self.assertEqual(self.controller.shape_axis(-1), -1)

    def test_diagnostic_never_opens_serial(self):
        pad = self.pygame.joystick.Joystick.return_value
        self.pygame.joystick.get_count.return_value = 1
        pad.get_init.return_value = True
        pad.get_numbuttons.return_value = 0
        pad.get_numaxes.return_value = 2
        pad.get_axis.return_value = 0.0
        self.pygame.event.get.side_effect = [[], [], [], KeyboardInterrupt]
        with patch.object(sys, "argv", ["controller.py", "--diagnostic"]):
            with redirect_stdout(io.StringIO()):
                self.controller.main()
        self.serial.Serial.assert_not_called()


if __name__ == "__main__":
    unittest.main()
