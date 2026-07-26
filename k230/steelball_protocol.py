"""Binary UART protocol and K230-side vision state for steel-ball capture.

The module only uses MicroPython-compatible Python features so the framing
logic can also be validated on a development PC.  UART3 on IO28/IO33 is the
default wiring; change the constants in ``yolo.py`` if the harness differs.
"""

try:
    import time
except ImportError:
    time = None


SOF = b"\xAA\x55"
PROTOCOL_VERSION = 0x01
MAX_PAYLOAD_LENGTH = 32
INVALID_RANGE_MM = 0xFFFF

TYPE_VISION_REPORT = 0x10
TYPE_TI_STATUS = 0x11
TYPE_MISSION_COMMAND = 0x20
TYPE_ACK = 0x7F

CMD_START = 0x01
CMD_ABORT = 0x02
CMD_RESET = 0x03

ACK_OK = 0x00
ACK_BAD_PAYLOAD = 0x01
ACK_UNSUPPORTED = 0x02

VISION_READY = 0x00
VISION_NO_TARGET = 0x01
VISION_CANDIDATE = 0x02
VISION_TRACKING = 0x03
VISION_NEAR_HANDOFF = 0x04
VISION_LOST = 0x05
VISION_FAULT = 0x06

TI_IDLE = 0x00
TI_FOLLOW_LINE = 0x01
TI_VISUAL_APPROACH = 0x02
TI_NEAR_CREEP = 0x03
TI_MAGNET_HOLD = 0x04
TI_SUCCESS_UNVERIFIED = 0x05
TI_RETRY = 0x06
TI_ABORTED = 0x07
TI_FAULT = 0x08

CAPTURE_NONE = 0x00
CAPTURE_EXECUTED_UNVERIFIED = 0x01
CAPTURE_FAILED = 0x02

VISION_FLAG_TARGET_VALID = 0x01
VISION_FLAG_TARGET_STABLE = 0x02
VISION_FLAG_RANGE_VALID = 0x04
VISION_FLAG_NEAR_LATCHED = 0x08
VISION_FLAG_CAMERA_FAULT = 0x10
VISION_FLAG_INFERENCE_FAULT = 0x20


def crc16_ccitt_false(data):
    """Return CRC-16/CCITT-FALSE for *data*."""
    crc = 0xFFFF
    for value in data:
        crc ^= int(value) << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def _u16_le(value):
    value = int(value) & 0xFFFF
    return bytes((value & 0xFF, (value >> 8) & 0xFF))


def _i16_le(value):
    return _u16_le(int(value))


def _read_u16_le(data, offset):
    return int(data[offset]) | (int(data[offset + 1]) << 8)


def _read_i16_le(data, offset):
    value = _read_u16_le(data, offset)
    return value - 0x10000 if value & 0x8000 else value


class Frame:
    def __init__(self, frame_type, sequence, payload, version=PROTOCOL_VERSION):
        self.version = int(version)
        self.type = int(frame_type)
        self.sequence = int(sequence)
        self.payload = bytes(payload)


def encode_frame(frame_type, sequence, payload=b""):
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD_LENGTH:
        raise ValueError("payload too long")
    body = bytes((PROTOCOL_VERSION, int(frame_type) & 0xFF,
                  int(sequence) & 0xFF, len(payload))) + payload
    return SOF + body + _u16_le(crc16_ccitt_false(body))


class FrameParser:
    """Incremental parser that recovers from noise, corruption, and split frames."""

    def __init__(self):
        self._buffer = bytearray()

    def feed(self, data):
        if data:
            self._buffer.extend(data)
        frames = []
        while True:
            start = self._buffer.find(SOF)
            if start < 0:
                # Preserve a possible first SOF byte across reads.
                if self._buffer and self._buffer[-1] == SOF[0]:
                    self._buffer = bytearray(self._buffer[-1:])
                else:
                    self._buffer = bytearray()
                break
            if start:
                self._buffer = bytearray(self._buffer[start:])
            if len(self._buffer) < 6:
                break
            payload_length = int(self._buffer[5])
            if payload_length > MAX_PAYLOAD_LENGTH:
                self._buffer = bytearray(self._buffer[1:])
                continue
            frame_length = 8 + payload_length
            if len(self._buffer) < frame_length:
                break
            body_end = 6 + payload_length
            body = bytes(self._buffer[2:body_end])
            received_crc = _read_u16_le(self._buffer, body_end)
            if int(self._buffer[2]) != PROTOCOL_VERSION or crc16_ccitt_false(body) != received_crc:
                self._buffer = bytearray(self._buffer[1:])
                continue
            frames.append(Frame(self._buffer[3], self._buffer[4], self._buffer[6:body_end]))
            self._buffer = bytearray(self._buffer[frame_length:])
        return frames


def pack_vision_report(mission_id, vision_state, flags, center_x_permille,
                       center_y_permille, ball_diameter_px, range_estimate_mm,
                       confidence_permille, stable_frames, target_count):
    return bytes((int(mission_id) & 0xFF, int(vision_state) & 0xFF,
                  int(flags) & 0xFF)) + _i16_le(center_x_permille) + \
        _i16_le(center_y_permille) + _u16_le(ball_diameter_px) + \
        _u16_le(range_estimate_mm) + _u16_le(confidence_permille) + \
        bytes((int(stable_frames) & 0xFF, int(target_count) & 0xFF))


def unpack_vision_report(payload):
    if len(payload) != 15:
        raise ValueError("invalid VISION_REPORT payload")
    return {
        "mission_id": int(payload[0]),
        "vision_state": int(payload[1]),
        "flags": int(payload[2]),
        "center_x_permille": _read_i16_le(payload, 3),
        "center_y_permille": _read_i16_le(payload, 5),
        "ball_diameter_px": _read_u16_le(payload, 7),
        "range_estimate_mm": _read_u16_le(payload, 9),
        "confidence_permille": _read_u16_le(payload, 11),
        "stable_frames": int(payload[13]),
        "target_count": int(payload[14]),
    }


def pack_ti_status(mission_id, ti_state, feedback_flags, capture_result,
                   near_travel_mm):
    return bytes((int(mission_id) & 0xFF, int(ti_state) & 0xFF,
                  int(feedback_flags) & 0xFF, int(capture_result) & 0xFF)) + \
        _u16_le(near_travel_mm)


def unpack_ti_status(payload):
    if len(payload) != 6:
        raise ValueError("invalid TI_STATUS payload")
    return {
        "mission_id": int(payload[0]),
        "ti_state": int(payload[1]),
        "feedback_flags": int(payload[2]),
        "capture_result": int(payload[3]),
        "near_travel_mm": _read_u16_le(payload, 4),
    }


def unpack_mission_command(payload):
    if len(payload) != 2:
        raise ValueError("invalid MISSION_COMMAND payload")
    return int(payload[0]), int(payload[1])


def pack_ack(acknowledged_type, acknowledged_sequence, result, mission_id):
    return bytes((int(acknowledged_type) & 0xFF,
                  int(acknowledged_sequence) & 0xFF,
                  int(result) & 0xFF, int(mission_id) & 0xFF))


def clamp(value, lower, upper):
    return max(lower, min(upper, int(value)))


def elapsed_ms(now_ms, then_ms):
    if time is not None and hasattr(time, "ticks_diff"):
        return time.ticks_diff(now_ms, then_ms)
    return int(now_ms) - int(then_ms)


class SteelBallVisionController:
    """Turns YOLO detections into the protocol's stable target states."""

    def __init__(self, frame_width, frame_height, stable_frame_count=3,
                 lost_frame_count=3, target_match_distance_px=96,
                 near_ball_diameter_px=100, focal_length_px=0,
                 ball_diameter_mm=0):
        self.frame_width = int(frame_width)
        self.frame_height = int(frame_height)
        self.stable_frame_count = max(1, int(stable_frame_count))
        self.lost_frame_count = max(1, int(lost_frame_count))
        self.target_match_distance_px = max(1, int(target_match_distance_px))
        # Calibrate this value with the real steel ball at 70 mm before use.
        self.near_ball_diameter_px = max(1.0, float(near_ball_diameter_px))
        self.focal_length_px = max(0.0, float(focal_length_px))
        self.ball_diameter_mm = max(0.0, float(ball_diameter_mm))
        self.mission_id = 0
        self.mission_active = False
        self.vision_state = VISION_READY
        self.stable_frames = 0
        self.miss_frames = 0
        self.last_center = None
        self.current_target = None
        self.ti_status = None
        self.mission_start_ms = None
        self.last_ti_status_ms = None

    def current_range_estimate_mm(self):
        target = self.current_target
        if target is None or self.focal_length_px <= 0 or self.ball_diameter_mm <= 0:
            return INVALID_RANGE_MM
        diameter_px = float(target["diameter"])
        if diameter_px <= 0:
            return INVALID_RANGE_MM
        range_mm = round(self.focal_length_px * self.ball_diameter_mm / diameter_px)
        return clamp(range_mm, 1, INVALID_RANGE_MM - 1)

    def _clear_target(self):
        self.stable_frames = 0
        self.miss_frames = 0
        self.last_center = None
        self.current_target = None

    def handle_command(self, mission_id, command, now_ms=None):
        mission_id = int(mission_id) & 0xFF
        if command == CMD_START:
            if not self.mission_active or self.mission_id != mission_id:
                self._clear_target()
            self.mission_id = mission_id
            self.mission_active = True
            self.vision_state = VISION_NO_TARGET
            if now_ms is not None:
                self.mission_start_ms = int(now_ms)
                self.last_ti_status_ms = None
            return ACK_OK
        if command == CMD_ABORT:
            self.mission_id = mission_id
            self.mission_active = False
            self._clear_target()
            self.vision_state = VISION_READY
            self.mission_start_ms = None
            self.last_ti_status_ms = None
            return ACK_OK
        if command == CMD_RESET:
            self.mission_id = mission_id
            self.mission_active = False
            self._clear_target()
            self.vision_state = VISION_READY
            self.mission_start_ms = None
            self.last_ti_status_ms = None
            return ACK_OK
        return ACK_UNSUPPORTED

    def update_ti_status(self, status, now_ms=None):
        self.ti_status = status
        if now_ms is not None:
            self.last_ti_status_ms = int(now_ms)

    def check_ti_timeout(self, now_ms, timeout_ms=200):
        if not self.mission_active or self.vision_state == VISION_FAULT:
            return False
        reference_ms = self.last_ti_status_ms
        if reference_ms is None:
            reference_ms = self.mission_start_ms
        if reference_ms is None or elapsed_ms(now_ms, reference_ms) <= timeout_ms:
            return False
        self.set_fault()
        return True

    def set_fault(self):
        self.mission_active = False
        self._clear_target()
        self.vision_state = VISION_FAULT

    def _select_target(self, detections):
        valid = []
        image_center_x = self.frame_width / 2.0
        for detection in detections or ():
            if len(detection) < 6:
                continue
            score = float(detection[1])
            x1, y1, x2, y2 = [float(v) for v in detection[2:6]]
            if x2 <= x1 or y2 <= y1:
                continue
            center_x = (x1 + x2) / 2.0
            center_y = (y1 + y2) / 2.0
            diameter = int(round(((x2 - x1) + (y2 - y1)) / 2.0))
            valid.append((abs(center_x - image_center_x), -score, center_x,
                          center_y, diameter, score))
        valid.sort()
        return valid[0] if valid else None, len(valid)

    def update_detections(self, detections):
        selected, target_count = self._select_target(detections)
        if selected is None:
            self.current_target = None
            if not self.mission_active:
                self.vision_state = VISION_READY
                return
            if self.vision_state in (VISION_TRACKING, VISION_NEAR_HANDOFF):
                self.miss_frames += 1
                if self.miss_frames >= self.lost_frame_count:
                    self._clear_target()
                    self.vision_state = VISION_LOST
            elif self.vision_state != VISION_LOST:
                self._clear_target()
                self.vision_state = VISION_NO_TARGET
            return

        _, _, center_x, center_y, diameter, score = selected
        if self.last_center is None:
            self.stable_frames = 1
        else:
            dx = center_x - self.last_center[0]
            dy = center_y - self.last_center[1]
            if dx * dx + dy * dy <= self.target_match_distance_px * self.target_match_distance_px:
                self.stable_frames += 1
            else:
                self.stable_frames = 1
        self.last_center = (center_x, center_y)
        self.miss_frames = 0
        self.current_target = {
            "center_x": center_x,
            "center_y": center_y,
            "diameter": diameter,
            "score": score,
            "target_count": target_count,
        }
        if not self.mission_active:
            self.vision_state = VISION_READY
        elif self.stable_frames < self.stable_frame_count:
            self.vision_state = VISION_CANDIDATE
        elif diameter >= self.near_ball_diameter_px:
            self.vision_state = VISION_NEAR_HANDOFF
        else:
            self.vision_state = VISION_TRACKING

    def vision_payload(self):
        target = self.current_target
        flags = 0
        center_x = 0
        center_y = 0
        diameter = 0
        confidence = 0
        target_count = 0
        range_estimate = INVALID_RANGE_MM
        if target is not None and self.mission_active:
            flags |= VISION_FLAG_TARGET_VALID
            center_x = clamp(round((target["center_x"] - self.frame_width / 2.0)
                                   * 2000.0 / self.frame_width), -1000, 1000)
            center_y = clamp(round((target["center_y"] - self.frame_height / 2.0)
                                   * 2000.0 / self.frame_height), -1000, 1000)
            diameter = clamp(target["diameter"], 0, 0xFFFF)
            confidence = clamp(round(target["score"] * 1000.0), 0, 1000)
            target_count = clamp(target["target_count"], 0, 0xFF)
            range_estimate = self.current_range_estimate_mm()
            if range_estimate != INVALID_RANGE_MM:
                flags |= VISION_FLAG_RANGE_VALID
        if self.mission_active and self.stable_frames >= self.stable_frame_count:
            flags |= VISION_FLAG_TARGET_STABLE
        if self.vision_state == VISION_NEAR_HANDOFF:
            flags |= VISION_FLAG_NEAR_LATCHED
        if self.vision_state == VISION_FAULT:
            flags |= VISION_FLAG_CAMERA_FAULT
        return pack_vision_report(
            self.mission_id,
            self.vision_state,
            flags,
            center_x,
            center_y,
            diameter,
            range_estimate,
            confidence,
            self.stable_frames,
            target_count,
        )


def _map_uart_function(fpioa, board_pin, uart_id, direction):
    suffixes = ("TX", "TXD") if direction == "TX" else ("RX", "RXD")
    for suffix in suffixes:
        for name in ("UART{}_{}".format(uart_id, suffix),
                     "UART{}_{}_FUNC".format(uart_id, suffix)):
            function = getattr(fpioa, name, None)
            if function is not None:
                fpioa.set_function(board_pin, function)
                return True
    return False


class K230UartLink:
    """Small non-blocking UART adapter; unavailable hardware fails closed."""

    def __init__(self, uart_id=3, tx_pin=28, rx_pin=33, baudrate=115200):
        self.parser = FrameParser()
        self.sequence = 0
        self.uart = None
        self.ready = False
        self.error = ""
        try:
            machine = __import__("machine")
            UART = getattr(machine, "UART")
            FPIOA = getattr(machine, "FPIOA")
            fpioa = FPIOA()
            if not (_map_uart_function(fpioa, tx_pin, uart_id, "TX") and
                    _map_uart_function(fpioa, rx_pin, uart_id, "RX")):
                raise RuntimeError("UART FPIOA mapping unavailable")
            uart_number = getattr(UART, "UART{}".format(uart_id), uart_id)
            # CanMV/K230's native UART binding converts parity with mp_obj_get_int;
            # it therefore rejects MicroPython's usual ``None`` spelling.  Zero is
            # UART.PARITY_NONE on this platform (8N1).
            no_parity = getattr(UART, "PARITY_NONE", 0)
            attempts = (
                lambda: UART(uart_number, baudrate=baudrate, bits=8,
                             parity=no_parity, stop=1, timeout=0, read_buf_len=256),
                lambda: UART(uart_number, baudrate=baudrate, bits=8,
                             parity=no_parity, stop=1, timeout=0),
                lambda: UART(uart_number, baudrate, 8, no_parity, 1),
                lambda: UART(uart_number, baudrate),
            )
            last_error = None
            for attempt in attempts:
                try:
                    self.uart = attempt()
                    break
                except Exception as error:
                    last_error = error
            if self.uart is None:
                raise last_error
            self.ready = True
        except Exception as error:
            self.error = str(error)

    def next_sequence(self):
        value = self.sequence
        self.sequence = (self.sequence + 1) & 0xFF
        return value

    def send(self, frame_type, payload=b""):
        if not self.ready or self.uart is None:
            return False
        try:
            packet = encode_frame(frame_type, self.next_sequence(), payload)
            written = self.uart.write(packet)
            if written is not None and int(written) != len(packet):
                raise RuntimeError("UART short write: %d/%d" % (int(written), len(packet)))
            return True
        except Exception as error:
            self.ready = False
            self.error = str(error)
            return False

    def send_ack(self, frame, result, mission_id):
        return self.send(TYPE_ACK, pack_ack(frame.type, frame.sequence, result, mission_id))

    def poll(self):
        if not self.ready or self.uart is None:
            return []
        try:
            available = self.uart.any()
            if not available:
                return []
            chunks = []
            data = self.uart.read(available)
            if data:
                chunks.append(data)
            # On CanMV, UART.any() can report the first FIFO threshold before
            # the final bytes of a short 115200-baud frame have arrived.
            if chunks and time is not None and hasattr(time, "sleep_ms"):
                time.sleep_ms(1)
            while True:
                available = self.uart.any()
                if not available:
                    break
                data = self.uart.read(available)
                if not data:
                    break
                chunks.append(data)
            if not chunks:
                return []
            data = b"".join(chunks)
            frames = self.parser.feed(data)
            return frames
        except Exception as error:
            self.ready = False
            self.error = str(error)
            return []
