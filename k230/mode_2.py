"""K230 steel-ball position sender with fixed, manually entered rod endpoints.

Copy this file and the KModel file to ``/sdcard/app``.  The K230 camera, YOLO
post-processing and UART transport used here are self-contained.

UART message type 0x12 payload:
    flags:u8, ball_offset_mm:i16-le, confidence_permille:u16-le

The offset is positive toward increasing image X.  Set POSITION_SIGN to -1 if
the lower controller defines the opposite direction as positive.
"""

import gc
import os
import sys
import time

def _append_import_paths():
    for candidate in (".", "/flash", "/flash/app", "/flash/lib", "/sdcard",
                      "/sdcard/app", "/sdcard/lib"):
        if candidate not in sys.path:
            sys.path.append(candidate)


_append_import_paths()

try:
    from libs.AIBase import AIBase
    from libs.AI2D import Ai2d
    from libs.PipeLine import PipeLine
    import nncase_runtime as nn
    import ulab.numpy as np
except ImportError:
    AIBase = None
    Ai2d = None
    PipeLine = None
    nn = None
    np = None

try:
    from media.sensor import Sensor
except ImportError:
    Sensor = None

try:
    from media.media import MediaManager
except ImportError:
    MediaManager = None

try:
    from media.display import Display
except ImportError:
    Display = None


ROD_LEFT_X_PX = 80
ROD_RIGHT_X_PX = 560
ROD_LENGTH_MM = 250.0
POSITION_SIGN = 1

# The pipe is expected in this central 240-pixel-high band at the 35 cm mount.
# Move these values together with ROD_FOCUS_ROIS if the pipe is vertically moved.
ROD_Y_MIN_PX = 60
ROD_Y_MAX_PX = 299
BALL_CONFIDENCE_THRESHOLD = 0.20
TUNING_CONFIG_PATH = "/sdcard/app/steelball_tuning.json"
POSITION_TUNING_DEFAULTS = {
    "confidence_threshold": BALL_CONFIDENCE_THRESHOLD,
    "track_confidence_threshold": 0.15,
    "near_ball_diameter_px": 30.0,
    "stable_frame_count": 3,
    "lost_frame_count": 3,
    "nms_threshold": 0.45,
    "rod_left_x_px": ROD_LEFT_X_PX,
    "rod_right_x_px": ROD_RIGHT_X_PX,
}

UART_ID = 3
UART_TX_IO = 28
UART_RX_IO = 33
UART_BAUDRATE = 115200
REPORT_INTERVAL_MS = 20
MODE_BUTTON_PIN = 20
MODE_BUTTON_GPIO = 20
START_BUTTON_PIN = 27
START_BUTTON_GPIO = 27

TYPE_ROD_POSITION = 0x12
# One-byte payload: the flag/task number confirmed by the GPIO27 start key.
TYPE_TASK_START = 0x13
ROD_POSITION_VALID = 0x01
ROD_POSITION_STABLE = 0x02
ROD_POSITION_IN_ROD = 0x04
ROD_POSITION_REFERENCE_READY = 0x08
# Used by mode_1.py: lower controller stops when this is set.
ROD_POSITION_STOP_REQUEST = 0x10
INVALID_OFFSET_MM = -32768
IMPLEMENTATION_ID = "yolo-pipeline"

KMODEL_PATH = "/sdcard/app/steel_ball_detection_320_topk_uint8.kmodel"
MODEL_INPUT_SIZE = [320, 320]
RGB888P_SIZE = [640, 360]
DISPLAY_SIZE = [640, 360]
TOPK_CANDIDATES = 32
NMS_THRESHOLD = 0.45
MAX_DETECTIONS = 8
CAMERA_HMIRROR = True
CAMERA_VFLIP = True
CAMERA_STARTUP_SETTLE_MS = 300
CAMERA_RESTART_INTERVAL_MS = 0
CAMERA_RESTART_SETTLE_MS = 250
CAMERA_FPS = 30
DISPLAY_MODE = "virt"
FRAME_RETRY_COUNT = 3
FRAME_RETRY_DELAY_MS = 40
GC_INTERVAL_FRAMES = 10
ACTIVE_CAMERA_CHANNEL = 2

# Three overlapping 240x240 crops cover the pipe.  Compared with the old
# 360x360 crops, a far-away steel ball occupies about 1.5x more model pixels.
ROD_FOCUS_ROIS = (
    (40, 60, 240, 240),
    (200, 60, 240, 240),
    (360, 60, 240, 240),
)
ROD_FOCUS_INFERENCES_PER_FRAME = 1


def roi_index_for_x(center_x, rois=ROD_FOCUS_ROIS):
    """Return the crop whose centre is closest to the tracked ball centre."""
    return min(
        range(len(rois)),
        key=lambda index: abs(float(center_x) - (rois[index][0] + rois[index][2] / 2.0)),
    )


def _u16_le(value):
    value = int(value) & 0xFFFF
    return bytes((value & 0xFF, (value >> 8) & 0xFF))


def _i16_le(value):
    return _u16_le(value)


def pack_rod_position(offset_mm, flags, confidence_permille):
    """Build the five-byte payload sent in a TYPE_ROD_POSITION frame."""
    offset_mm = max(-32768, min(32767, int(round(offset_mm))))
    confidence_permille = max(0, min(1000, int(round(confidence_permille))))
    return bytes((int(flags) & 0xFF,)) + _i16_le(offset_mm) + \
        _u16_le(confidence_permille)


def pack_task_start(task_flag):
    """Build the one-byte task-start payload sent after GPIO27 confirmation."""
    task_flag = int(task_flag)
    if task_flag < 1 or task_flag > 6:
        raise ValueError("task flag must be in range 1..6")
    return bytes((task_flag,))


def load_position_tuning(path=TUNING_CONFIG_PATH):
    """Load the thresholds saved by rod_tuning.py for mode_2 and mode_3."""
    values = dict(POSITION_TUNING_DEFAULTS)
    try:
        try:
            import ujson as json_mod
        except ImportError:
            import json as json_mod
        with open(path, "r") as stream:
            saved_values = json_mod.load(stream)
        if not isinstance(saved_values, dict):
            raise ValueError("configuration must be an object")
        for key in values:
            if key in saved_values:
                values[key] = saved_values[key]
    except Exception as error:
        print("[ROD] tuning defaults used:", error)
    return values


def ball_offset_mm(ball_center_x, left_x=ROD_LEFT_X_PX,
                   right_x=ROD_RIGHT_X_PX, rod_length_mm=ROD_LENGTH_MM,
                   position_sign=POSITION_SIGN):
    """Return the signed ball-to-rod-centre distance in millimetres."""
    left_x = float(left_x)
    right_x = float(right_x)
    if right_x <= left_x:
        raise ValueError("ROD_RIGHT_X_PX must be greater than ROD_LEFT_X_PX")
    rod_center_x = (left_x + right_x) / 2.0
    return ((float(ball_center_x) - rod_center_x) * float(rod_length_mm) /
            (right_x - left_x) * int(position_sign))


def relative_offset_mm(ball_center_x, reference_center_x,
                       left_x=ROD_LEFT_X_PX, right_x=ROD_RIGHT_X_PX,
                       rod_length_mm=ROD_LENGTH_MM,
                       position_sign=POSITION_SIGN):
    return (ball_offset_mm(ball_center_x, left_x, right_x, rod_length_mm,
                           position_sign) -
            ball_offset_mm(reference_center_x, left_x, right_x, rod_length_mm,
                           position_sign))


def target_error_mm(ball_center_x, target_mm, left_x=ROD_LEFT_X_PX,
                    right_x=ROD_RIGHT_X_PX, rod_length_mm=ROD_LENGTH_MM,
                    position_sign=POSITION_SIGN):
    """Return ball position relative to a fixed target on the rod in mm."""
    return ball_offset_mm(
        ball_center_x, left_x, right_x, rod_length_mm, position_sign
    ) - float(target_mm)


class AlternatingTarget:
    """Switch from +target to -target, then latch completion on arrival."""
    def __init__(self, positive_mm=50.0, negative_mm=-50.0,
                 arrival_tolerance_mm=5.0):
        self.positive_mm = float(positive_mm)
        self.negative_mm = float(negative_mm)
        self.arrival_tolerance_mm = abs(float(arrival_tolerance_mm))
        self.target_mm = self.positive_mm
        self.switched = False
        self.completed = False

    def update(self, ball_position_mm):
        """Return target error; switch immediately after reaching +target."""
        ball_position_mm = float(ball_position_mm)
        if (not self.switched and
                abs(ball_position_mm - self.positive_mm) <=
                self.arrival_tolerance_mm):
            self.target_mm = self.negative_mm
            self.switched = True
        elif (self.switched and not self.completed and
              abs(ball_position_mm - self.negative_mm) <=
              self.arrival_tolerance_mm):
            self.completed = True
        return ball_position_mm - self.target_mm


def select_rod_ball(detections, left_x=ROD_LEFT_X_PX,
                    right_x=ROD_RIGHT_X_PX, y_min=ROD_Y_MIN_PX,
                    y_max=ROD_Y_MAX_PX,
                    confidence_threshold=BALL_CONFIDENCE_THRESHOLD):
    """Select the highest-confidence YOLO detection inside the rod band."""
    candidates = []
    rod_center_x = (float(left_x) + float(right_x)) / 2.0
    for detection in detections or ():
        if len(detection) < 6:
            continue
        score = float(detection[1])
        if score < float(confidence_threshold):
            continue
        x1, y1, x2, y2 = [float(value) for value in detection[2:6]]
        if x2 <= x1 or y2 <= y1:
            continue
        center_x = (x1 + x2) / 2.0
        center_y = (y1 + y2) / 2.0
        if not (float(left_x) <= center_x <= float(right_x)):
            continue
        if not (float(y_min) <= center_y <= float(y_max)):
            continue
        candidates.append((-score, abs(center_x - rod_center_x), center_x,
                           center_y, score, x1, y1, x2, y2))
    candidates.sort()
    return candidates[0] if candidates else None


def _display_x(raw_x, raw_width, display_width):
    return int(float(raw_x) * int(display_width) / int(raw_width))


def _overlay_color(red, green, blue, osd):
    return (red, green, blue, 0) if osd else (red, green, blue)


def _draw_overlay_text(image, x, y, text, color, osd):
    if osd and hasattr(image, "draw_string_advanced"):
        image.draw_string_advanced(x, y, 20, text, color=color)
    else:
        image.draw_string(x, y, text, color=color, scale=1)


def draw_position_overlay(image, raw_width, raw_height, display_width,
                          display_height, selection, stable_frames,
                          reference_x=None, reference_samples=0,
                          startup_reference=False, osd=False,
                          left_x=ROD_LEFT_X_PX,
                          right_x=ROD_RIGHT_X_PX, task_flag=None):
    """Draw fixed rod ends and the currently transmitted distance."""
    left_display_x = _display_x(left_x, raw_width, display_width)
    right_display_x = _display_x(right_x, raw_width, display_width)
    center_display_x = (left_display_x + right_display_x) // 2
    image.draw_line(left_display_x, 0, left_display_x, display_height - 1,
                    color=_overlay_color(255, 255, 0, osd), thickness=4)
    image.draw_line(right_display_x, 0, right_display_x, display_height - 1,
                    color=_overlay_color(255, 0, 0, osd), thickness=4)
    image.draw_line(center_display_x, 0, center_display_x, display_height - 1,
                    color=_overlay_color(0, 255, 255, osd), thickness=1)
    _draw_overlay_text(image, max(0, left_display_x - 8), 4, "L",
                       _overlay_color(255, 255, 0, osd), osd)
    _draw_overlay_text(image, max(0, right_display_x - 8), 4, "R",
                       _overlay_color(255, 0, 0, osd), osd)
    if task_flag is not None:
        _draw_overlay_text(
            image, 8, 4, "FLAG=%d" % int(task_flag),
            _overlay_color(0, 255, 255, osd), osd,
        )
    if reference_x is not None:
        reference_display_x = _display_x(reference_x, raw_width, display_width)
        image.draw_line(reference_display_x, 0, reference_display_x,
                        display_height - 1,
                        color=_overlay_color(255, 128, 0, osd), thickness=2)
    if selection is None:
        status = "rod ball: not found"
        if startup_reference and reference_x is None:
            status += " ref %d/5" % reference_samples
        _draw_overlay_text(image, 8, 36, status,
                           _overlay_color(255, 255, 0, osd), osd)
        return

    _, _, ball_x, _, score, x1, y1, x2, y2 = selection
    if reference_x is None:
        offset_mm = ball_offset_mm(ball_x, left_x, right_x)
    else:
        offset_mm = relative_offset_mm(ball_x, reference_x, left_x, right_x)
    ball_display_x = _display_x(ball_x, raw_width, display_width)
    box_x = _display_x(x1, raw_width, display_width)
    box_y = int(y1 * display_height / raw_height)
    box_width = max(2, _display_x(x2 - x1, raw_width, display_width))
    box_height = max(2, int((y2 - y1) * display_height / raw_height))
    image.draw_rectangle(box_x, box_y, box_width, box_height,
                         color=_overlay_color(255, 0, 255, osd), thickness=2)
    image.draw_line(ball_display_x, 0, ball_display_x, display_height - 1,
                    color=_overlay_color(255, 0, 255, osd), thickness=1)
    if startup_reference and reference_x is None:
        text = "locking ref %d/5 score=%.2f" % (reference_samples, score)
    elif startup_reference:
        text = "delta=%d mm score=%.2f stable=%d" % (
            int(round(offset_mm)), score, stable_frames)
    else:
        text = "offset=%d mm score=%.2f stable=%d" % (
            int(round(offset_mm)), score, stable_frames)
    _draw_overlay_text(image, 8, 36, text,
                       _overlay_color(255, 255, 0, osd), osd)


def align_up(value, alignment):
    return (value + alignment - 1) // alignment * alignment


def center_pad_params(input_size, output_size):
    scale = min(output_size[0] / input_size[0], output_size[1] / input_size[1])
    resized_width = int(input_size[0] * scale)
    resized_height = int(input_size[1] * scale)
    horizontal_padding = (output_size[0] - resized_width) / 2
    vertical_padding = (output_size[1] - resized_height) / 2
    return (int(round(vertical_padding - 0.1)),
            int(round(vertical_padding + 0.1)),
            int(round(horizontal_padding - 0.1)),
            int(round(horizontal_padding + 0.1)))


if AIBase is not None:
    class SteelBallDetector(AIBase):
        def __init__(self, kmodel_path, model_input_size, rgb888p_size,
                     confidence_threshold, nms_threshold):
            aligned_rgb_size = [align_up(rgb888p_size[0], 16), rgb888p_size[1]]
            super().__init__(kmodel_path, model_input_size, aligned_rgb_size, 0)
            self.model_input_size = model_input_size
            self.rgb888p_size = aligned_rgb_size
            self.confidence_threshold = float(confidence_threshold)
            self.nms_threshold = float(nms_threshold)
            self.ai2d = Ai2d(0)
            self.ai2d.set_ai2d_dtype(
                nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT,
                np.uint8, np.uint8,
            )

        def config_preprocess(self):
            top, bottom, left, right = center_pad_params(
                self.rgb888p_size, self.model_input_size
            )
            self.ai2d.pad([0, 0, 0, 0, top, bottom, left, right], 0,
                          [114, 114, 114])
            self.ai2d.resize(nn.interp_method.tf_bilinear,
                             nn.interp_mode.half_pixel)
            self.ai2d.build(
                [1, 3, self.rgb888p_size[1], self.rgb888p_size[0]],
                [1, 3, self.model_input_size[1], self.model_input_size[0]],
            )

        def postprocess(self, results):
            if len(results) != 1:
                raise RuntimeError("TopK YOLO model must have exactly one output")
            output = results[0]
            if output.shape == (1, 5, TOPK_CANDIDATES):
                output = output[0]
            elif output.shape == (1, TOPK_CANDIDATES, 5):
                output = output[0].transpose()
            elif output.shape == (TOPK_CANDIDATES, 5):
                output = output.transpose()
            elif output.shape != (5, TOPK_CANDIDATES):
                raise RuntimeError("unexpected TopK output shape: %s" % str(output.shape))

            input_width, input_height = self.rgb888p_size
            scale = min(self.model_input_size[0] / input_width,
                        self.model_input_size[1] / input_height)
            resized_width = int(input_width * scale)
            resized_height = int(input_height * scale)
            pad_x = (self.model_input_size[0] - resized_width) / 2
            pad_y = (self.model_input_size[1] - resized_height) / 2
            candidates = []
            for index in range(TOPK_CANDIDATES):
                score = float(output[4, index])
                if score < self.confidence_threshold:
                    break
                center_x = float(output[0, index])
                center_y = float(output[1, index])
                width = float(output[2, index])
                height = float(output[3, index])
                x1 = (center_x - width / 2 - pad_x) / scale
                y1 = (center_y - height / 2 - pad_y) / scale
                x2 = (center_x + width / 2 - pad_x) / scale
                y2 = (center_y + height / 2 - pad_y) / scale
                x1 = max(0.0, min(float(input_width - 1), x1))
                y1 = max(0.0, min(float(input_height - 1), y1))
                x2 = max(0.0, min(float(input_width - 1), x2))
                y2 = max(0.0, min(float(input_height - 1), y2))
                if x2 > x1 and y2 > y1:
                    candidates.append([0, score, x1, y1, x2, y2])
            return self.apply_nms(candidates)

        def apply_nms(self, candidates):
            detections = []
            for candidate in candidates:
                keep = True
                for selected in detections:
                    if self.box_iou(candidate, selected) > self.nms_threshold:
                        keep = False
                        break
                if keep:
                    detections.append(candidate)
                    if len(detections) >= MAX_DETECTIONS:
                        break
            return detections

        @staticmethod
        def box_iou(first, second):
            left = max(first[2], second[2])
            top = max(first[3], second[3])
            right = min(first[4], second[4])
            bottom = min(first[5], second[5])
            intersection = max(0.0, right - left) * max(0.0, bottom - top)
            first_area = max(0.0, first[4] - first[2]) * max(0.0, first[5] - first[3])
            second_area = max(0.0, second[4] - second[2]) * max(0.0, second[5] - second[3])
            union = first_area + second_area - intersection
            return 0.0 if union <= 0.0 else intersection / union
else:
    SteelBallDetector = None


def service_ide_interrupt():
    exitpoint = getattr(os, "exitpoint", None)
    if exitpoint is not None:
        exitpoint()


def _configure_camera(sensor, channel):
    sensor.reset()
    try:
        sensor.set_hmirror(CAMERA_HMIRROR)
    except Exception:
        pass
    try:
        sensor.set_vflip(CAMERA_VFLIP)
    except Exception:
        pass
    sensor.set_framesize(width=RGB888P_SIZE[0], height=RGB888P_SIZE[1])
    sensor.set_pixformat(Sensor.RGB565)
    if channel != 2:
        raise RuntimeError("KPU requires camera channel 2")
    if not hasattr(Sensor, "RGB888"):
        raise RuntimeError("firmware does not provide Sensor.RGB888")
    sensor.set_framesize(width=RGB888P_SIZE[0], height=RGB888P_SIZE[1], chn=2)
    sensor.set_pixformat(Sensor.RGB888, chn=2)


def init_camera():
    global ACTIVE_CAMERA_CHANNEL
    if Sensor is None or MediaManager is None:
        raise RuntimeError("K230 camera modules are unavailable")
    try:
        sensor = Sensor(id=2)
    except OSError as error:
        if "already inited" not in str(error):
            raise
        Sensor.deinit()
        time.sleep_ms(20)
        sensor = Sensor(id=2)
    last_error = None
    for channel in (2,):
        for attempt in range(2):
            try:
                MediaManager.init()
                _configure_camera(sensor, channel)
                sensor.run()
                time.sleep_ms(CAMERA_STARTUP_SETTLE_MS + attempt * 150)
                for _ in range(2):
                    sensor.snapshot(chn=channel)
                ACTIVE_CAMERA_CHANNEL = channel
                return sensor
            except Exception as error:
                last_error = error
            try:
                sensor.stop()
            except Exception:
                pass
            try:
                MediaManager.deinit()
            except Exception:
                pass
            gc.collect()
            time.sleep_ms(20)
    raise last_error


def camera_frame(sensor):
    last_error = None
    for attempt in range(FRAME_RETRY_COUNT):
        service_ide_interrupt()
        try:
            return sensor.snapshot(chn=ACTIVE_CAMERA_CHANNEL)
        except Exception as error:
            last_error = error
        if attempt + 1 < FRAME_RETRY_COUNT:
            gc.collect()
            time.sleep_ms(FRAME_RETRY_DELAY_MS)
    raise last_error


def rebuild_camera(sensor):
    try:
        sensor.stop()
    except Exception:
        pass
    try:
        MediaManager.deinit()
    except Exception:
        pass
    try:
        Sensor.deinit()
    except Exception:
        pass
    gc.collect()
    time.sleep_ms(CAMERA_RESTART_SETTLE_MS)
    return init_camera()


def deinit_camera(sensor):
    try:
        if sensor is not None:
            sensor.stop()
    except Exception:
        pass
    try:
        Display.deinit()
    except Exception:
        pass
    try:
        MediaManager.deinit()
    except Exception:
        pass
    try:
        Sensor.deinit()
    except Exception:
        pass


def create_camera_pipeline():
    pipeline = PipeLine(
        rgb888p_size=RGB888P_SIZE,
        display_mode=DISPLAY_MODE,
        display_size=DISPLAY_SIZE,
    )
    pipeline.create(fps=CAMERA_FPS)
    try:
        sensor = pipeline.sensor
        sensor.set_auto_exposure(True)
        sensor.set_auto_gain(True)
        sensor.set_auto_whitebal(True)
        sensor.set_hmirror(CAMERA_HMIRROR)
        sensor.set_vflip(CAMERA_VFLIP)
    except Exception as error:
        pass
    time.sleep_ms(CAMERA_STARTUP_SETTLE_MS)
    return pipeline


def get_pipeline_frame(pipeline):
    last_error = None
    for attempt in range(FRAME_RETRY_COUNT):
        try:
            return pipeline.get_frame()
        except RuntimeError as error:
            last_error = error
            if attempt + 1 < FRAME_RETRY_COUNT:
                gc.collect()
                time.sleep_ms(FRAME_RETRY_DELAY_MS)
    raise last_error


def rebuild_camera_pipeline(pipeline):
    try:
        pipeline.destroy()
    except Exception:
        pass
    gc.collect()
    time.sleep_ms(CAMERA_RESTART_SETTLE_MS)
    return create_camera_pipeline()


def crc16_ccitt_false(data):
    crc = 0xFFFF
    for value in data:
        crc ^= int(value) << 8
        for _ in range(8):
            crc = (((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)) & 0xFFFF
    return crc


def encode_frame(frame_type, sequence, payload):
    payload = bytes(payload)
    body = bytes((0x01, int(frame_type) & 0xFF, int(sequence) & 0xFF,
                  len(payload))) + payload
    return b"\xAA\x55" + body + _u16_le(crc16_ccitt_false(body))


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
    def __init__(self, uart_id, tx_pin, rx_pin, baudrate):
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
            no_parity = getattr(UART, "PARITY_NONE", 0)
            attempts = (
                lambda: UART(uart_number, baudrate=baudrate, bits=8,
                             parity=no_parity, stop=1),
                lambda: UART(uart_number, baudrate, 8, no_parity, 1),
                lambda: UART(uart_number, baudrate),
            )
            for attempt in attempts:
                try:
                    self.uart = attempt()
                    break
                except Exception:
                    pass
            if self.uart is None:
                raise RuntimeError("UART initialization failed")
            self.ready = True
        except Exception as error:
            self.error = str(error)

    def send(self, frame_type, payload):
        if not self.ready or self.uart is None:
            return False
        try:
            frame = encode_frame(frame_type, self.sequence, payload)
            self.sequence = (self.sequence + 1) & 0xFF
            written = self.uart.write(frame)
            if written is not None and int(written) != len(frame):
                raise RuntimeError("UART short write")
            return True
        except Exception as error:
            self.error = str(error)
            self.ready = False
            return False


def send_task_start(task_flag):
    """Send the GPIO27-confirmed task number before UART reporting starts."""
    uart_link = K230UartLink(
        uart_id=UART_ID, tx_pin=UART_TX_IO, rx_pin=UART_RX_IO,
        baudrate=UART_BAUDRATE,
    )
    if not uart_link.ready:
        raise RuntimeError("UART unavailable: " + uart_link.error)
    if not uart_link.send(TYPE_TASK_START, pack_task_start(task_flag)):
        raise RuntimeError("task start send failed: " + uart_link.error)
    print("[TASK] start sent: flag=%d" % int(task_flag))
    return uart_link


def create_task_buttons():
    """Create the shared mode/start buttons for standalone execution."""
    from common_hw import MultiButton

    buttons = MultiButton(
        (
            ("MODE", MODE_BUTTON_PIN, MODE_BUTTON_GPIO),
            ("ENTER_SAVE", START_BUTTON_PIN, START_BUTTON_GPIO),
        ),
        repeat_names=(),
    )
    if not buttons.is_ready():
        raise RuntimeError("GPIO20/GPIO27 task button initialization failed")
    return buttons


def main(reference_at_startup=False, task_flag=None, uart_link=None,
         wait_for_start=False, buttons=None):
    from yolo import (
        CAMERA_REBUILD_AFTER_FAILURES as yolo_rebuild_after_failures,
        CAMERA_RESTART_INTERVAL_MS as yolo_restart_interval_ms,
        DISPLAY_SIZE as yolo_display_size,
        GC_INTERVAL_FRAMES as yolo_gc_interval_frames,
        KMODEL_PATH as yolo_kmodel_path,
        LABELS as yolo_labels,
        MODEL_INPUT_SIZE as yolo_model_input_size,
        RGB888P_SIZE as yolo_rgb888p_size,
        YoloV8TopKApp,
        create_camera_pipeline as yolo_create_camera_pipeline,
        get_frame_with_retry as yolo_get_frame_with_retry,
        rebuild_camera_pipeline as yolo_rebuild_camera_pipeline,
        service_ide_interrupt as yolo_service_ide_interrupt,
    )

    tuning_values = load_position_tuning()
    confidence_threshold = float(tuning_values["confidence_threshold"])
    track_confidence_threshold = float(
        tuning_values["track_confidence_threshold"])
    nms_threshold = float(tuning_values["nms_threshold"])
    stable_frame_requirement = int(tuning_values["stable_frame_count"])
    lost_frame_limit = int(tuning_values["lost_frame_count"])
    rod_left_x = int(tuning_values["rod_left_x_px"])
    rod_right_x = int(tuning_values["rod_right_x_px"])
    detector_confidence_threshold = min(
        confidence_threshold, track_confidence_threshold)
    raw_width, raw_height = yolo_rgb888p_size
    if not (0 <= rod_left_x < rod_right_x < raw_width):
        raise ValueError("set rod_left_x_px and rod_right_x_px inside the camera image")
    if not (0 <= ROD_Y_MIN_PX <= ROD_Y_MAX_PX < raw_height):
        raise ValueError("set ROD_Y_MIN_PX and ROD_Y_MAX_PX inside the camera image")
    if ROD_LENGTH_MM <= 0 or POSITION_SIGN not in (-1, 1):
        raise ValueError("invalid rod calibration constants")

    pipeline = None
    detector = None
    communication_started = uart_link is not None
    try:
        gc.collect()
        detector = YoloV8TopKApp(
            yolo_kmodel_path, yolo_model_input_size, yolo_rgb888p_size,
            yolo_display_size, yolo_labels,
            confidence_threshold=detector_confidence_threshold,
            nms_threshold=nms_threshold, debug_mode=0,
        )
        detector.config_preprocess(ROD_FOCUS_ROIS)
        pipeline = yolo_create_camera_pipeline()
        display_width, display_height = pipeline.get_display_size()

        if buttons is None:
            buttons = create_task_buttons()
        if uart_link is None:
            if wait_for_start:
                if task_flag is None:
                    raise ValueError("task_flag is required when waiting for GPIO27")
                print("[TASK] vision ready; GPIO20=next flag, GPIO27=UART start")
            elif task_flag is not None:
                uart_link = send_task_start(task_flag)
                communication_started = True
            else:
                uart_link = K230UartLink(
                    uart_id=UART_ID, tx_pin=UART_TX_IO, rx_pin=UART_RX_IO,
                    baudrate=UART_BAUDRATE,
                )
                communication_started = True
        if communication_started and not uart_link.ready:
            raise RuntimeError("UART unavailable: " + uart_link.error)
        print("[ROD] tracking")

        stable_frames = 0
        last_ball_x = None
        lost_frames = 0
        reference_x = None
        reference_sum = 0.0
        reference_samples = 0
        last_report_ms = time.ticks_ms()
        last_camera_restart_ms = time.ticks_ms()
        frame_count = 0
        roi_index = 0
        consecutive_frame_failures = 0
        while True:
            yolo_service_ide_interrupt()
            for key_name, event_name in buttons.poll_events():
                if key_name == "MODE" and event_name == "press":
                    print("[ROD] GPIO20: select next flag")
                    return "next_mode"
                if (key_name == "ENTER_SAVE" and event_name == "press" and
                        not communication_started):
                    uart_link = send_task_start(task_flag)
                    communication_started = True
                    stable_frames = 0
                    last_ball_x = None
                    lost_frames = 0
                    reference_x = None
                    reference_sum = 0.0
                    reference_samples = 0
            frame_start_ms = time.ticks_ms()
            if (yolo_restart_interval_ms > 0 and
                    time.ticks_diff(frame_start_ms, last_camera_restart_ms) >=
                    yolo_restart_interval_ms):
                pipeline = yolo_rebuild_camera_pipeline(pipeline, "periodic refresh")
                last_camera_restart_ms = time.ticks_ms()
            try:
                yolo_service_ide_interrupt()
                image = yolo_get_frame_with_retry(pipeline)
                yolo_service_ide_interrupt()
            except Exception as error:
                if "ide interrupt" in str(error).lower():
                    print("[ROD] stopped by IDE")
                    break
                consecutive_frame_failures += 1
                if consecutive_frame_failures < yolo_rebuild_after_failures:
                    time.sleep_ms(50)
                    continue
                yolo_service_ide_interrupt()
                print("[ROD] rebuilding camera:", error)
                yolo_service_ide_interrupt()
                pipeline = yolo_rebuild_camera_pipeline(pipeline, "snapshot failure")
                yolo_service_ide_interrupt()
                last_camera_restart_ms = time.ticks_ms()
                consecutive_frame_failures = 0
                continue

            consecutive_frame_failures = 0

            detections = []
            for _ in range(ROD_FOCUS_INFERENCES_PER_FRAME):
                yolo_service_ide_interrupt()
                roi = ROD_FOCUS_ROIS[roi_index]
                detector.set_active_roi(roi)
                detections.extend(detector.run(image))
                roi_index = (roi_index + 1) % len(ROD_FOCUS_ROIS)
                yolo_service_ide_interrupt()
            detections = detector.apply_nms(detections)
            selection_threshold = (
                track_confidence_threshold if last_ball_x is not None
                else confidence_threshold
            )
            selection = select_rod_ball(
                detections, left_x=rod_left_x, right_x=rod_right_x,
                confidence_threshold=selection_threshold)
            flags = 0
            offset_mm = INVALID_OFFSET_MM
            confidence_permille = 0
            if selection is not None:
                _, _, ball_x, _, score, _, _, _, _ = selection
                # Keep running the crop containing the ball on the next frame.
                # This removes the old three-frame rotation lag during tracking.
                roi_index = roi_index_for_x(ball_x)
                lost_frames = 0
                confidence_permille = int(round(score * 1000.0))
                if last_ball_x is not None and abs(ball_x - last_ball_x) <= 96:
                    stable_frames += 1
                else:
                    stable_frames = 1
                last_ball_x = ball_x
                if (reference_at_startup and communication_started and
                        reference_x is None):
                    if stable_frames >= stable_frame_requirement:
                        reference_sum += ball_x
                        reference_samples += 1
                        if reference_samples >= 5:
                            reference_x = reference_sum / reference_samples
                    else:
                        reference_sum = 0.0
                        reference_samples = 0
                if not reference_at_startup or reference_x is not None:
                    if reference_x is None:
                        offset_mm = ball_offset_mm(
                            ball_x, rod_left_x, rod_right_x)
                    else:
                        offset_mm = relative_offset_mm(
                            ball_x, reference_x, rod_left_x, rod_right_x)
                    flags = ROD_POSITION_VALID | ROD_POSITION_IN_ROD
                    if stable_frames >= stable_frame_requirement:
                        flags |= ROD_POSITION_STABLE
                    if reference_at_startup:
                        flags |= ROD_POSITION_REFERENCE_READY
            else:
                stable_frames = 0
                lost_frames += 1
                if lost_frames >= lost_frame_limit:
                    last_ball_x = None
                if reference_at_startup and reference_x is None:
                    reference_sum = 0.0
                    reference_samples = 0

            pipeline.osd_img.clear()
            draw_position_overlay(
                pipeline.osd_img, raw_width, raw_height, display_width, display_height,
                selection, stable_frames, reference_x, reference_samples,
                reference_at_startup, osd=True, left_x=rod_left_x,
                right_x=rod_right_x, task_flag=task_flag,
            )
            if not communication_started:
                _draw_overlay_text(
                    pipeline.osd_img, 8, 62, "GPIO27 start UART",
                    (0, 255, 255, 0), True,
                )
            yolo_service_ide_interrupt()
            pipeline.show_image()
            yolo_service_ide_interrupt()

            now_ms = time.ticks_ms()
            if (communication_started and
                    time.ticks_diff(now_ms, last_report_ms) >= REPORT_INTERVAL_MS):
                payload = pack_rod_position(offset_mm, flags, confidence_permille)
                yolo_service_ide_interrupt()
                if not uart_link.send(TYPE_ROD_POSITION, payload):
                    raise RuntimeError("UART send failed: " + uart_link.error)
                yolo_service_ide_interrupt()
                last_report_ms = now_ms
            frame_count += 1
            if frame_count % yolo_gc_interval_frames == 0:
                gc.collect()
    except Exception as error:
        print("[ROD] failed:", error)
        print_exception = getattr(sys, "print_exception", None)
        if print_exception is not None:
            print_exception(error)
    finally:
        if detector is not None:
            detector.deinit()
        if pipeline is not None:
            pipeline.destroy()
        gc.collect()


if __name__ == "__main__":
    main()
