import sys


def _append_import_paths():
    for candidate in (
        ".",
        "/flash",
        "/flash/app",
        "/flash/lib",
        "/sdcard",
        "/sdcard/app",
        "/sdcard/lib",
    ):
        try:
            if candidate not in sys.path:
                sys.path.append(candidate)
        except Exception:
            pass


_append_import_paths()

from libs.PipeLine import PipeLine
from libs.AIBase import AIBase
from libs.AI2D import Ai2d
import gc
import os
import time
import nncase_runtime as nn
import ulab.numpy as np

try:
    from steelball_protocol import (
        ACK_BAD_PAYLOAD,
        K230UartLink,
        SteelBallVisionController,
        TYPE_MISSION_COMMAND,
        TYPE_TI_STATUS,
        TYPE_VISION_REPORT,
        unpack_mission_command,
        unpack_ti_status,
    )
except ImportError:
    raise ImportError(
        "steelball_protocol not found; copy steelball_protocol.py with yolo.py "
        "to /flash, /flash/app, /flash/lib, /sdcard, /sdcard/app, or /sdcard/lib."
    )


KMODEL_PATH = "/sdcard/app/steel_ball_detection_320_topk_uint8.kmodel"
MODEL_INPUT_SIZE = [320, 320]
RGB888P_SIZE = [640, 360]
DETECTION_ROIS = [(0, 0, 360, 360), (280, 0, 360, 360)]
DISPLAY_MODE = "virt"
DISPLAY_SIZE = [640, 360]
# The camera is installed 180 degrees out of orientation.  Apply both sensor
# flips so the YOLO input and the displayed image stay aligned.
CAMERA_VFLIP = True
CAMERA_HMIRROR = True
LABELS = ["steel_ball"]
CONFIDENCE_THRESHOLD = 0.20
NMS_THRESHOLD = 0.45
TOPK_CANDIDATES = 32
MAX_DETECTIONS = 8
BOX_COLOR = (255, 0, 255, 0)
TEXT_COLOR = (255, 255, 255, 0)
CAMERA_FPS = 30
FRAME_RETRY_COUNT = 5
GC_INTERVAL_FRAMES = 10
ROI_INFERENCES_PER_FRAME = 1
# Keep this disabled during normal detection.  Recreating PipeLine refreshes
# the LCD and should be reserved for an actual, repeated capture failure.
CAMERA_RESTART_INTERVAL_MS = 0
CAMERA_RESTART_SETTLE_MS = 250

# K230 header: pin 22 is IO28/UART3_TXD and pin 28 is IO33/UART3_RXD.
# Wire TX->RX, RX->TX, plus GND.
# Change only these IO numbers if the harness differs.
UART_ENABLED = True
UART_ID = 3
UART_TX_IO = 28
UART_RX_IO = 33
UART_BAUDRATE = 115200
VISION_REPORT_INTERVAL_MS = 50

# Set this from a real measurement at 70 mm from the camera.  Its default is
# intentionally visible here rather than hidden in the detector implementation.
NEAR_BALL_DIAMETER_PX = 76.5
TARGET_STABLE_FRAMES = 3
TARGET_LOST_FRAMES = 3


def align_up(value, alignment):
    return (value + alignment - 1) // alignment * alignment


def service_ide_interrupt():
    exitpoint = getattr(os, "exitpoint", None)
    if exitpoint is not None:
        exitpoint()


def center_pad_params(input_size, output_size):
    scale = min(
        output_size[0] / input_size[0],
        output_size[1] / input_size[1],
    )
    resized_width = int(input_size[0] * scale)
    resized_height = int(input_size[1] * scale)
    horizontal_padding = (output_size[0] - resized_width) / 2
    vertical_padding = (output_size[1] - resized_height) / 2
    top = int(round(vertical_padding - 0.1))
    bottom = int(round(vertical_padding + 0.1))
    left = int(round(horizontal_padding - 0.1))
    right = int(round(horizontal_padding + 0.1))
    return top, bottom, left, right


def apply_camera_orientation(pipeline):
    if CAMERA_VFLIP:
        pipeline.sensor.set_vflip(True)
    if CAMERA_HMIRROR:
        pipeline.sensor.set_hmirror(True)


def create_camera_pipeline():
    pipeline = PipeLine(
        rgb888p_size=RGB888P_SIZE,
        display_mode=DISPLAY_MODE,
        display_size=DISPLAY_SIZE,
    )
    pipeline.create(fps=CAMERA_FPS)
    apply_camera_orientation(pipeline)
    return pipeline


def rebuild_camera_pipeline(pipeline, reason):
    """Recreate the VICAP channels after sensor stop/run cannot recover."""
    print("[CAMERA] rebuilding pipeline:", reason)
    try:
        pipeline.destroy()
    except Exception as error:
        print("[CAMERA] previous pipeline cleanup failed:", error)
    gc.collect()
    time.sleep_ms(CAMERA_RESTART_SETTLE_MS)
    return create_camera_pipeline()


def get_frame_with_retry(pipeline):
    last_error = None
    for attempt in range(1, FRAME_RETRY_COUNT + 1):
        try:
            return pipeline.get_frame()
        except RuntimeError as error:
            last_error = error
            print(
                "[CAMERA] snapshot retry %d/%d: %s"
                % (attempt, FRAME_RETRY_COUNT, str(error))
            )
            if attempt < FRAME_RETRY_COUNT:
                gc.collect()
                time.sleep_ms(CAMERA_RESTART_SETTLE_MS)
    raise last_error


def service_ti_frames(uart_link, vision_controller, now_ms):
    """Apply received TI control data and ACK every valid mission command."""
    for frame in uart_link.poll():
        if frame.type == TYPE_MISSION_COMMAND:
            command = -1
            try:
                mission_id, command = unpack_mission_command(frame.payload)
                result = vision_controller.handle_command(mission_id, command, now_ms)
            except ValueError:
                mission_id = vision_controller.mission_id
                result = ACK_BAD_PAYLOAD
            ack_sent = uart_link.send_ack(frame, result, mission_id)
            print(
                "[UART] mission seq=%d mid=%d cmd=%d ack=%d sent=%s"
                % (frame.sequence, mission_id, command, result, str(ack_sent))
            )
        elif frame.type == TYPE_TI_STATUS:
            try:
                vision_controller.update_ti_status(unpack_ti_status(frame.payload), now_ms)
            except ValueError:
                # Bad status telemetry is non-critical and has no ACK contract.
                pass


class YoloV8TopKApp(AIBase):
    def __init__(
        self,
        kmodel_path,
        model_input_size,
        rgb888p_size,
        display_size,
        labels,
        confidence_threshold=0.20,
        nms_threshold=0.45,
        debug_mode=0,
    ):
        aligned_rgb_size = [align_up(rgb888p_size[0], 16), rgb888p_size[1]]
        super().__init__(
            kmodel_path, model_input_size, aligned_rgb_size, debug_mode
        )
        self.model_input_size = model_input_size
        self.rgb888p_size = aligned_rgb_size
        self.display_size = [align_up(display_size[0], 16), display_size[1]]
        self.labels = labels
        self.confidence_threshold = confidence_threshold
        self.nms_threshold = nms_threshold
        self.debug_mode = debug_mode
        self.roi_ai2ds = {}
        self.active_roi = None
        self.ai2d = self.create_ai2d()

    def create_ai2d(self):
        ai2d = Ai2d(self.debug_mode)
        ai2d.set_ai2d_dtype(
            nn.ai2d_format.NCHW_FMT,
            nn.ai2d_format.NCHW_FMT,
            np.uint8,
            np.uint8,
        )
        return ai2d

    def config_preprocess(self, detection_rois=None):
        if detection_rois is not None:
            self.roi_ai2ds = {}
            for roi in detection_rois:
                crop_x, crop_y, crop_width, crop_height = roi
                if (
                    crop_x < 0
                    or crop_y < 0
                    or crop_width <= 0
                    or crop_height <= 0
                    or crop_x + crop_width > self.rgb888p_size[0]
                    or crop_y + crop_height > self.rgb888p_size[1]
                ):
                    raise ValueError("invalid detection ROI: %s" % str(roi))
                ai2d = self.create_ai2d()
                ai2d.crop(crop_x, crop_y, crop_width, crop_height)
                ai2d.resize(
                    nn.interp_method.tf_bilinear,
                    nn.interp_mode.half_pixel,
                )
                ai2d.build(
                    [1, 3, self.rgb888p_size[1], self.rgb888p_size[0]],
                    [1, 3, self.model_input_size[1], self.model_input_size[0]],
                )
                self.roi_ai2ds[tuple(roi)] = ai2d
            self.set_active_roi(detection_rois[0])
            return

        top, bottom, left, right = center_pad_params(
            self.rgb888p_size, self.model_input_size
        )
        self.ai2d.pad(
            [0, 0, 0, 0, top, bottom, left, right],
            0,
            [114, 114, 114],
        )
        self.ai2d.resize(
            nn.interp_method.tf_bilinear,
            nn.interp_mode.half_pixel,
        )
        self.ai2d.build(
            [1, 3, self.rgb888p_size[1], self.rgb888p_size[0]],
            [1, 3, self.model_input_size[1], self.model_input_size[0]],
        )

    def set_active_roi(self, roi):
        roi_key = tuple(roi)
        if roi_key not in self.roi_ai2ds:
            raise ValueError("ROI preprocessing is not configured: %s" % str(roi))
        self.active_roi = roi_key
        self.ai2d = self.roi_ai2ds[roi_key]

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

        if self.active_roi is None:
            input_width, input_height = self.rgb888p_size
            offset_x = 0
            offset_y = 0
        else:
            offset_x, offset_y, input_width, input_height = self.active_roi
        scale = min(
            self.model_input_size[0] / input_width,
            self.model_input_size[1] / input_height,
        )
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
            x1 = (center_x - width / 2 - pad_x) / scale + offset_x
            y1 = (center_y - height / 2 - pad_y) / scale + offset_y
            x2 = (center_x + width / 2 - pad_x) / scale + offset_x
            y2 = (center_y + height / 2 - pad_y) / scale + offset_y
            x1 = max(0.0, min(float(self.rgb888p_size[0] - 1), x1))
            y1 = max(0.0, min(float(self.rgb888p_size[1] - 1), y1))
            x2 = max(0.0, min(float(self.rgb888p_size[0] - 1), x2))
            y2 = max(0.0, min(float(self.rgb888p_size[1] - 1), y2))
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
        first_area = max(0.0, first[4] - first[2]) * max(
            0.0, first[5] - first[3]
        )
        second_area = max(0.0, second[4] - second[2]) * max(
            0.0, second[5] - second[3]
        )
        union = first_area + second_area - intersection
        if union <= 0.0:
            return 0.0
        return intersection / union

    def draw_result(self, pipeline, detections, fps):
        pipeline.osd_img.clear()
        detection_count = 0 if detections is None else len(detections)
        pipeline.osd_img.draw_string_advanced(
            8,
            8,
            24,
            "balls=%d  fps=%.1f" % (detection_count, fps),
            color=TEXT_COLOR,
        )
        if detections is None:
            return

        for detection in detections:
            class_index = int(detection[0])
            score = float(detection[1])
            x1 = float(detection[2])
            y1 = float(detection[3])
            x2 = float(detection[4])
            y2 = float(detection[5])
            screen_x = int(x1 * self.display_size[0] / self.rgb888p_size[0])
            screen_y = int(y1 * self.display_size[1] / self.rgb888p_size[1])
            screen_width = max(
                2,
                int(
                    (x2 - x1)
                    * self.display_size[0]
                    / self.rgb888p_size[0]
                ),
            )
            screen_height = max(
                2,
                int(
                    (y2 - y1)
                    * self.display_size[1]
                    / self.rgb888p_size[1]
                ),
            )
            pipeline.osd_img.draw_rectangle(
                screen_x,
                screen_y,
                screen_width,
                screen_height,
                color=BOX_COLOR,
                thickness=4,
            )
            label_y = max(34, screen_y) - 34
            pipeline.osd_img.draw_string_advanced(
                screen_x,
                label_y,
                28,
                "%s %.2f" % (self.labels[class_index], score),
                color=BOX_COLOR,
            )


def main():
    pipeline = None
    detector = None
    uart_link = None
    try:
        print("[YOLO] initializing TopK pipeline without aicube...")
        pipeline = create_camera_pipeline()
        display_size = pipeline.get_display_size()

        detector = YoloV8TopKApp(
            KMODEL_PATH,
            MODEL_INPUT_SIZE,
            RGB888P_SIZE,
            display_size,
            LABELS,
            confidence_threshold=CONFIDENCE_THRESHOLD,
            nms_threshold=NMS_THRESHOLD,
            debug_mode=0,
        )
        detector.config_preprocess(DETECTION_ROIS)
        print("[YOLO] ready, model:", KMODEL_PATH)
        print("[YOLO] ROIs:", DETECTION_ROIS)

        vision_controller = SteelBallVisionController(
            RGB888P_SIZE[0],
            RGB888P_SIZE[1],
            stable_frame_count=TARGET_STABLE_FRAMES,
            lost_frame_count=TARGET_LOST_FRAMES,
            near_ball_diameter_px=NEAR_BALL_DIAMETER_PX,
        )
        if UART_ENABLED:
            uart_link = K230UartLink(
                uart_id=UART_ID,
                tx_pin=UART_TX_IO,
                rx_pin=UART_RX_IO,
                baudrate=UART_BAUDRATE,
            )
            if uart_link.ready:
                print(
                    "[UART] ready: UART%d TX=IO%d RX=IO%d %d/8N1"
                    % (UART_ID, UART_TX_IO, UART_RX_IO, UART_BAUDRATE)
                )
            else:
                print("[UART] unavailable:", uart_link.error)
        else:
            print("[UART] disabled by configuration")

        frame_count = 0
        fps = 0.0
        fps_start = time.ticks_ms()
        last_report_ms = time.ticks_ms()
        last_camera_restart_ms = time.ticks_ms()
        uart_receive_error_reported = False
        roi_index = 0
        roi_detections = [[] for _ in DETECTION_ROIS]
        while True:
            service_ide_interrupt()
            frame_start = time.ticks_ms()
            if uart_link is not None and uart_link.ready:
                service_ti_frames(uart_link, vision_controller, frame_start)
                if not uart_link.ready and not uart_receive_error_reported:
                    print("[UART] receive failed:", uart_link.error)
                    uart_receive_error_reported = True
                if vision_controller.check_ti_timeout(frame_start):
                    print("[UART] TI status timeout")
            if (
                CAMERA_RESTART_INTERVAL_MS > 0
                and
                time.ticks_diff(frame_start, last_camera_restart_ms)
                >= CAMERA_RESTART_INTERVAL_MS
            ):
                pipeline = rebuild_camera_pipeline(
                    pipeline, "periodic refresh"
                )
                last_camera_restart_ms = time.ticks_ms()
            try:
                image_np = get_frame_with_retry(pipeline)
            except RuntimeError as error:
                print("[CAMERA] frame unavailable, rebuilding:", error)
                pipeline = rebuild_camera_pipeline(
                    pipeline, "repeated snapshot failure"
                )
                last_camera_restart_ms = time.ticks_ms()
                continue

            detections = []
            for _ in range(ROI_INFERENCES_PER_FRAME):
                service_ide_interrupt()
                roi = DETECTION_ROIS[roi_index]
                detector.set_active_roi(roi)
                roi_detections[roi_index] = detector.run(image_np)
                roi_index = (roi_index + 1) % len(DETECTION_ROIS)
            for roi_detection in roi_detections:
                detections.extend(roi_detection)
            detections = detector.apply_nms(detections)
            # snapshot(chn=2) uses a finite VICAP buffer pool.  Drop the
            # camera image as soon as inference is complete before drawing.
            del image_np
            vision_controller.update_detections(detections)

            detector.draw_result(pipeline, detections, fps)
            pipeline.show_image()

            frame_count += 1
            if frame_count % GC_INTERVAL_FRAMES == 0:
                gc.collect()
            now = time.ticks_ms()
            if (
                uart_link is not None
                and uart_link.ready
                and time.ticks_diff(now, last_report_ms) >= VISION_REPORT_INTERVAL_MS
            ):
                if not uart_link.send(TYPE_VISION_REPORT, vision_controller.vision_payload()):
                    vision_controller.set_fault()
                    print("[UART] send failed:", uart_link.error)
                last_report_ms = now
            elapsed = time.ticks_diff(now, fps_start)
            if elapsed >= 1000:
                fps = frame_count * 1000.0 / elapsed
                max_score = 0.0
                if detections is not None and len(detections) > 0:
                    max_score = float(detections[0][1])
                print(
                    "[YOLO] balls=%d max=%.3f fps=%.1f"
                    % (
                        0 if detections is None else len(detections),
                        max_score,
                        fps,
                    )
                )
                frame_count = 0
                fps_start = now
    except KeyboardInterrupt:
        print("[YOLO] stopped")
    except Exception as error:
        print("[YOLO] failed:", error)
        sys.print_exception(error)
    finally:
        if detector is not None:
            detector.deinit()
        if pipeline is not None:
            pipeline.destroy()
        gc.collect()


if __name__ == "__main__":
    main()
