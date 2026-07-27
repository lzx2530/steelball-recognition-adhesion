from pathlib import Path
import unittest


class UartPinDefaultsTest(unittest.TestCase):
    def test_yolo_uses_header_uart3_pins(self):
        source = Path("yolo.py").read_text(encoding="utf-8")
        self.assertIn("UART_ID = 3", source)
        self.assertIn("UART_TX_IO = 28", source)
        self.assertIn("UART_RX_IO = 33", source)
        self.assertIn("IO28/UART3_TXD and pin 28 is IO33/UART3_RXD", source)

    def test_protocol_defaults_match_yolo_wiring(self):
        source = Path("steelball_protocol.py").read_text(encoding="utf-8")
        self.assertIn("def __init__(self, uart_id=3, tx_pin=28, rx_pin=33, baudrate=115200)", source)

    def test_offline_buttons_use_exposed_pins_without_uart_conflicts(self):
        source = Path("yolo.py").read_text(encoding="utf-8")
        self.assertIn('("MENU", 20, 20)', source)
        self.assertIn('("PREVIOUS", 27, 27)', source)
        self.assertIn('("NEXT", 29, 29)', source)
        self.assertIn('("DECREASE", 30, 30)', source)
        self.assertIn('("INCREASE", 31, 31)', source)
        self.assertNotIn('("PREVIOUS", 28, 28)', source)


if __name__ == "__main__":
    unittest.main()
