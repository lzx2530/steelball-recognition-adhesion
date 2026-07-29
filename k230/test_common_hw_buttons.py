import importlib
import sys
import types
import unittest


class FakeTime:
    def __init__(self):
        self.now_ms = 0

    def ticks_ms(self):
        return self.now_ms

    def ticks_diff(self, current, previous):
        return current - previous

    def advance(self, amount_ms):
        self.now_ms += amount_ms


class FakeFPIOA:
    def __getattr__(self, name):
        if name.startswith("GPIO"):
            return name
        raise AttributeError(name)

    def set_function(self, board_pin, function):
        return None


class FakePin:
    IN = 0
    PULL_UP = 1

    def __init__(self, pin_number, mode, pull=None):
        self.pin_number = pin_number
        self.mode = mode
        self.pull = pull
        self.raw_value = 1

    def value(self):
        return self.raw_value


class MultiButtonRepeatTest(unittest.TestCase):
    def setUp(self):
        self.previous_machine = sys.modules.get("machine")
        sys.modules["machine"] = types.SimpleNamespace(
            FPIOA=FakeFPIOA,
            Pin=FakePin,
        )
        sys.modules.pop("common_hw", None)
        self.hardware = importlib.import_module("common_hw")
        self.clock = FakeTime()
        self.hardware.time = self.clock

    def tearDown(self):
        sys.modules.pop("common_hw", None)
        if self.previous_machine is None:
            sys.modules.pop("machine", None)
        else:
            sys.modules["machine"] = self.previous_machine

    def test_custom_adjustment_keys_repeat_while_held(self):
        buttons = self.hardware.MultiButton(
            (("DECREASE", 30, 30),),
            debounce_ms=35,
            long_press_ms=1500,
            repeat_delay_ms=500,
            repeat_ms=120,
            repeat_names=("DECREASE",),
        )
        button_pin = buttons.buttons["DECREASE"]["pin"]
        button_pin.raw_value = 0
        self.assertEqual(buttons.poll_events(), [])

        self.clock.advance(35)
        self.assertEqual(buttons.poll_events(), [("DECREASE", "press")])

        self.clock.advance(500)
        self.assertEqual(buttons.poll_events(), [("DECREASE", "repeat")])

        self.clock.advance(120)
        self.assertEqual(buttons.poll_events(), [("DECREASE", "repeat")])

    def test_zero_debounce_reports_press_on_first_down_edge(self):
        buttons = self.hardware.MultiButton(
            (("MODE", 20, 20),),
            debounce_ms=0,
        )
        button_pin = buttons.buttons["MODE"]["pin"]
        button_pin.raw_value = 0

        self.assertEqual(buttons.poll_events(), [("MODE", "press")])


if __name__ == "__main__":
    unittest.main()
