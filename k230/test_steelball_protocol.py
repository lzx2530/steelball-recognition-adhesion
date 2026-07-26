import sys
import types
import unittest

import steelball_protocol as protocol


class ProtocolTest(unittest.TestCase):
    def test_crc_reference_vector(self):
        self.assertEqual(protocol.crc16_ccitt_false(b"123456789"), 0x29B1)

    def test_parser_accepts_fragmented_and_back_to_back_frames(self):
        first = protocol.encode_frame(protocol.TYPE_MISSION_COMMAND, 7, b"\x09\x01")
        second = protocol.encode_frame(protocol.TYPE_TI_STATUS, 8, b"\x09\x02\x03\x00\x34\x12")
        parser = protocol.FrameParser()
        self.assertEqual(parser.feed(first[:4]), [])
        frames = parser.feed(first[4:] + second)
        self.assertEqual([(frame.type, frame.sequence) for frame in frames],
                         [(protocol.TYPE_MISSION_COMMAND, 7),
                          (protocol.TYPE_TI_STATUS, 8)])

    def test_parser_recovers_after_bad_crc(self):
        good = protocol.encode_frame(protocol.TYPE_MISSION_COMMAND, 1, b"\x03\x02")
        bad = bytearray(good)
        bad[-1] ^= 0x80
        parser = protocol.FrameParser()
        frames = parser.feed(b"\x00\xAAbroken" + bad + good)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].payload, b"\x03\x02")

    def test_vision_payload_round_trip(self):
        payload = protocol.pack_vision_report(4, protocol.VISION_TRACKING, 3,
                                              -250, 375, 123, 0xFFFF, 876, 5, 2)
        report = protocol.unpack_vision_report(payload)
        self.assertEqual(report["center_x_permille"], -250)
        self.assertEqual(report["center_y_permille"], 375)
        self.assertEqual(report["ball_diameter_px"], 123)
        self.assertEqual(report["range_estimate_mm"], 0xFFFF)

    def test_ready_report_does_not_mark_a_target_valid_before_start(self):
        controller = protocol.SteelBallVisionController(640, 360)
        controller.update_detections([[0, 0.9, 290, 120, 350, 180]])
        report = protocol.unpack_vision_report(controller.vision_payload())
        self.assertEqual(report["vision_state"], protocol.VISION_READY)
        self.assertEqual(report["flags"] & protocol.VISION_FLAG_TARGET_VALID, 0)

    def test_calibrated_range_is_reported_when_intrinsics_are_available(self):
        controller = protocol.SteelBallVisionController(
            640, 360, focal_length_px=700.0, ball_diameter_mm=10.0
        )
        controller.handle_command(1, protocol.CMD_START)
        controller.update_detections([[0, 0.9, 270, 130, 370, 230]])

        report = protocol.unpack_vision_report(controller.vision_payload())

        self.assertEqual(report["range_estimate_mm"], 70)
        self.assertNotEqual(report["flags"] & protocol.VISION_FLAG_RANGE_VALID, 0)

    def test_range_stays_invalid_without_intrinsics(self):
        controller = protocol.SteelBallVisionController(640, 360)
        controller.handle_command(1, protocol.CMD_START)
        controller.update_detections([[0, 0.9, 270, 130, 370, 230]])

        report = protocol.unpack_vision_report(controller.vision_payload())

        self.assertEqual(report["range_estimate_mm"], protocol.INVALID_RANGE_MM)
        self.assertEqual(report["flags"] & protocol.VISION_FLAG_RANGE_VALID, 0)

    def test_command_ack_payload_is_repeatable(self):
        payload = protocol.pack_ack(protocol.TYPE_MISSION_COMMAND, 31,
                                    protocol.ACK_OK, 6)
        frame = protocol.encode_frame(protocol.TYPE_ACK, 4, payload)
        parsed = protocol.FrameParser().feed(frame)[0]
        self.assertEqual(parsed.type, protocol.TYPE_ACK)
        self.assertEqual(parsed.payload, payload)

    def test_active_mission_enters_fault_when_ti_status_times_out(self):
        controller = protocol.SteelBallVisionController(640, 360)
        controller.handle_command(2, protocol.CMD_START, now_ms=1000)
        self.assertFalse(controller.check_ti_timeout(1200))
        self.assertTrue(controller.check_ti_timeout(1201))
        self.assertEqual(controller.vision_state, protocol.VISION_FAULT)

    def test_k230_uart_adapter_maps_pins_and_transfers_frames(self):
        class FakeFPIOA:
            UART3_TXD = 11
            UART3_RXD = 12
            calls = []

            def set_function(self, pin, function):
                self.calls.append((pin, function))

        class FakeUART:
            UART3 = 3
            instances = []

            def __init__(self, *args, **kwargs):
                self.rx = bytearray()
                self.writes = []
                self.__class__.instances.append(self)

            def write(self, data):
                self.writes.append(bytes(data))

            def any(self):
                return len(self.rx)

            def read(self, size):
                data = bytes(self.rx[:size])
                del self.rx[:size]
                return data

        previous_machine = sys.modules.get("machine")
        sys.modules["machine"] = types.SimpleNamespace(UART=FakeUART, FPIOA=FakeFPIOA)
        try:
            link = protocol.K230UartLink()
            self.assertTrue(link.ready)
            self.assertEqual(FakeFPIOA.calls, [(28, 11), (33, 12)])
            link.send(protocol.TYPE_VISION_REPORT, b"\x01")
            outgoing = protocol.FrameParser().feed(FakeUART.instances[0].writes[0])
            self.assertEqual(outgoing[0].type, protocol.TYPE_VISION_REPORT)
            FakeUART.instances[0].rx.extend(
                protocol.encode_frame(protocol.TYPE_MISSION_COMMAND, 3, b"\x04\x01")
            )
            incoming = link.poll()
            self.assertEqual(incoming[0].sequence, 3)
        finally:
            if previous_machine is None:
                del sys.modules["machine"]
            else:
                sys.modules["machine"] = previous_machine

    def test_k230_uart_adapter_uses_integer_no_parity(self):
        class FakeFPIOA:
            UART3_TXD = 11
            UART3_RXD = 12

            def set_function(self, pin, function):
                pass

        class FakeUART:
            UART3 = 3
            PARITY_NONE = 0

            def __init__(self, uart_id, baudrate, bits=8, parity=0, stop=1, **kwargs):
                if parity is None:
                    raise TypeError("can't convert NoneType to int")

        previous_machine = sys.modules.get("machine")
        sys.modules["machine"] = types.SimpleNamespace(UART=FakeUART, FPIOA=FakeFPIOA)
        try:
            link = protocol.K230UartLink()
            self.assertTrue(link.ready, link.error)
        finally:
            if previous_machine is None:
                del sys.modules["machine"]
            else:
                sys.modules["machine"] = previous_machine

    def test_controller_selects_center_ball_then_reports_near_and_lost(self):
        controller = protocol.SteelBallVisionController(
            640, 360, stable_frame_count=3, lost_frame_count=3,
            near_ball_diameter_px=50,
        )
        self.assertEqual(controller.handle_command(1, protocol.CMD_START), protocol.ACK_OK)
        detections = [
            [0, 0.95, 100, 100, 180, 180],
            [0, 0.70, 295, 120, 365, 190],
        ]
        for _ in range(3):
            controller.update_detections(detections)
        report = protocol.unpack_vision_report(controller.vision_payload())
        self.assertEqual(report["vision_state"], protocol.VISION_NEAR_HANDOFF)
        self.assertLess(abs(report["center_x_permille"]), 100)
        self.assertEqual(report["target_count"], 2)
        for _ in range(3):
            controller.update_detections([])
        report = protocol.unpack_vision_report(controller.vision_payload())
        self.assertEqual(report["vision_state"], protocol.VISION_LOST)
        self.assertEqual(report["flags"] & protocol.VISION_FLAG_TARGET_VALID, 0)


if __name__ == "__main__":
    unittest.main()
