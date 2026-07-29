"""Offline five-button tuning program for the rod position applications.

The program saves detection values to steelball_tuning.json.  Both mode_2.py
and mode_3.py load that same file at startup.
"""

import gc
import sys
import time


def _append_import_paths():
    """Support both main.py boot and running this file directly from IDE."""
    for candidate in (".", "/flash", "/flash/app", "/flash/lib", "/sdcard",
                      "/sdcard/app", "/sdcard/lib"):
        if candidate not in sys.path:
            sys.path.append(candidate)


_append_import_paths()

try:
    import ujson as json_mod
except ImportError:
    import json as json_mod


TUNING_CONFIG_PATH = "/sdcard/app/steelball_tuning.json"
BUTTON_CONFIGS = (
    ("MODE", 20, 20),
    ("ENTER_SAVE", 27, 27),
    ("SELECT", 29, 29),
    ("INCREASE", 30, 30),
    ("DECREASE", 31, 31),
)
SAVE_LONG_PRESS_MS = 1500
ADJUST_REPEAT_DELAY_MS = 500
ADJUST_REPEAT_MS = 120

DEFAULT_TUNING = {
    "confidence_threshold": 0.20,
    "track_confidence_threshold": 0.15,
    "near_ball_diameter_px": 30.0,
    "stable_frame_count": 3,
    "lost_frame_count": 3,
    "nms_threshold": 0.45,
    "rod_left_x_px": 80,
    "rod_right_x_px": 560,
}

ROD_TUNING_ITEMS = (
    ("confidence_threshold", "ACQ", 0.20, 0.10, 0.70, 0.02, 2),
    ("track_confidence_threshold", "TRK", 0.15, 0.05, 0.50, 0.02, 2),
    ("near_ball_diameter_px", "NEAR PX", 30.0, 30.0, 180.0, 1.0, 0),
    ("stable_frame_count", "STABLE", 3, 1, 8, 1, 0),
    ("lost_frame_count", "LOST", 3, 1, 10, 1, 0),
    ("nms_threshold", "NMS", 0.45, 0.20, 0.70, 0.05, 2),
    ("rod_left_x_px", "ROD L", 80, 0, 638, 1, 0),
    ("rod_right_x_px", "ROD R", 560, 1, 639, 1, 0),
)

# Focus on the horizontal pipe band instead of stretching the full 640x360
# frame.  Each 240x240 crop is enlarged to the 320x320 model input.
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


def select_detected_ball(detections, confidence_threshold):
    """Pick the strongest detection inside the focused pipe band."""
    candidates = []
    for detection in detections or ():
        if len(detection) < 6 or float(detection[1]) < confidence_threshold:
            continue
        x1, y1, x2, y2 = [float(value) for value in detection[2:6]]
        if x2 <= x1 or y2 <= y1:
            continue
        center_x = (x1 + x2) / 2.0
        center_y = (y1 + y2) / 2.0
        if 60 <= center_y <= 299:
            candidates.append((-float(detection[1]), center_x))
    candidates.sort()
    return candidates[0] if candidates else None


class RodTuning:
    """Self-contained persistent menu, compatible with old offline_tuning.py."""
    def __init__(self, path, defaults):
        self.path = path
        self.items = ROD_TUNING_ITEMS
        self.values = {}
        for key, _, default, _, _, _, _ in self.items:
            self.values[key] = self._normalise(key, defaults.get(key, default))
        self.selected_index = 0
        self.menu_active = False
        self._edit_start_values = None

    def _item(self, key):
        for item in self.items:
            if item[0] == key:
                return item
        raise KeyError(key)

    def _normalise(self, key, value):
        _, _, default, lower, upper, _, decimals = self._item(key)
        try:
            value = float(value)
        except (TypeError, ValueError):
            value = default
        value = max(lower, min(upper, value))
        return int(round(value)) if decimals == 0 else round(value, decimals)

    def load(self):
        try:
            with open(self.path, "r") as stream:
                loaded = json_mod.load(stream)
            if not isinstance(loaded, dict):
                raise ValueError("configuration must be an object")
            for key in self.values:
                if key in loaded:
                    self.values[key] = self._normalise(key, loaded[key])
            return True
        except Exception as error:
            print("[TUNE] defaults used:", error)
            return False

    def save(self):
        try:
            with open(self.path, "w") as stream:
                json_mod.dump(self.values, stream)
            return True
        except Exception as error:
            print("[TUNE] save failed:", error)
            return False

    def selected_item(self):
        return self.items[self.selected_index]

    def selected_text(self):
        key, label, _, _, _, _, decimals = self.selected_item()
        value = self.values[key]
        return label, str(int(value)) if decimals == 0 else ("%%.%df" % decimals) % value

    def select(self, direction):
        self.selected_index = (self.selected_index + direction) % len(self.items)

    def adjust(self, direction):
        key, _, _, _, _, step, _ = self.selected_item()
        self.values[key] = self._normalise(key, self.values[key] + direction * step)

    def enter_editing(self):
        self._edit_start_values = dict(self.values)
        self.menu_active = True

    def discard_editing(self):
        if self._edit_start_values is not None:
            self.values = dict(self._edit_start_values)
        self._edit_start_values = None
        self.menu_active = False

    def finish_editing(self):
        self._edit_start_values = None
        self.menu_active = False


def apply_tuning(detector, tuning):
    """Apply the saved detector thresholds immediately after a key event."""
    values = tuning.values
    detector.confidence_threshold = min(
        float(values["confidence_threshold"]),
        float(values["track_confidence_threshold"]),
    )
    detector.nms_threshold = float(values["nms_threshold"])


def _draw_text(image, x, y, text, size=20):
    image.draw_string_advanced(x, y, size, text, color=(255, 255, 255, 0))


def _display_x(raw_x, raw_width, display_width):
    return int(float(raw_x) * int(display_width) / int(raw_width))


def _draw_rod_endpoints(pipeline, values, raw_width, display_width,
                        display_height):
    """Show the calibrated endpoints while tuning their pixel coordinates."""
    left_x = _display_x(values["rod_left_x_px"], raw_width, display_width)
    right_x = _display_x(values["rod_right_x_px"], raw_width, display_width)
    pipeline.osd_img.draw_line(
        left_x, 0, left_x, display_height - 1, color=(255, 255, 0, 0), thickness=4
    )
    pipeline.osd_img.draw_line(
        right_x, 0, right_x, display_height - 1, color=(255, 0, 0, 0), thickness=4
    )
    _draw_text(pipeline.osd_img, max(0, left_x - 8), 4, "L")
    _draw_text(pipeline.osd_img, max(0, right_x - 8), 4, "R")


def _draw_focus_rois(pipeline, raw_width, raw_height, display_width,
                     display_height):
    for x, y, width, height in ROD_FOCUS_ROIS:
        display_x = _display_x(x, raw_width, display_width)
        display_y = int(y * display_height / raw_height)
        display_roi_width = _display_x(width, raw_width, display_width)
        display_roi_height = int(height * display_height / raw_height)
        pipeline.osd_img.draw_rectangle(
            display_x, display_y, display_roi_width, display_roi_height,
            color=(0, 128, 255, 0), thickness=1
        )


def _adjust_selected_value(tuning, direction):
    """Adjust an item and keep the two endpoint coordinates ordered."""
    tuning.adjust(direction)
    selected_key = tuning.selected_item()[0]
    if selected_key == "rod_left_x_px":
        tuning.values[selected_key] = min(
            tuning.values[selected_key], tuning.values["rod_right_x_px"] - 1
        )
    elif selected_key == "rod_right_x_px":
        tuning.values[selected_key] = max(
            tuning.values[selected_key], tuning.values["rod_left_x_px"] + 1
        )


def handle_tuning_event(tuning, key_name, event_name):
    """GPIO27 enters/saves; GPIO29 selects; GPIO30/31 adjust the item."""
    if key_name == "ENTER_SAVE" and event_name == "long":
        tuning.save()
        tuning.finish_editing()
        print("[TUNE] saved; adjustment mode exited")
        return True
    if key_name == "ENTER_SAVE" and event_name == "short":
        if tuning.menu_active:
            tuning.discard_editing()
            print("[TUNE] discarded changes; adjustment mode exited")
        else:
            tuning.enter_editing()
            print("[TUNE] adjustment mode entered")
        return True
    if not tuning.menu_active:
        return False
    if key_name == "SELECT" and event_name == "short":
        tuning.select(1)
        return True
    if key_name == "INCREASE" and event_name in ("press", "repeat"):
        _adjust_selected_value(tuning, 1)
        return True
    if key_name == "DECREASE" and event_name in ("press", "repeat"):
        _adjust_selected_value(tuning, -1)
        return True
    return False


def draw_tuning_overlay(pipeline, tuning, detection_count, fps, raw_width,
                        raw_height, display_width, display_height,
                        current_flag=0):
    """Display the rod-specific four-button menu without mission/UART logic."""
    values = tuning.values
    _draw_rod_endpoints(
        pipeline, values, raw_width, display_width, display_height
    )
    _draw_focus_rois(
        pipeline, raw_width, raw_height, display_width, display_height
    )
    _draw_text(pipeline.osd_img, 8, 36, "FLAG=%d" % int(current_flag))
    if tuning.menu_active:
        label, value = tuning.selected_text()
        _, _, _, lower, upper, step, decimals = tuning.selected_item()
        if decimals == 0:
            range_text = "%d..%d step=%d" % (lower, upper, step)
        else:
            range_text = ("%%.%df..%%.%df step=%%.%df" %
                          (decimals, decimals, decimals)) % (
                              lower, upper, step
                          )
        _draw_text(pipeline.osd_img, 8, 72, "SET %s = %s" % (label, value), 28)
        _draw_text(pipeline.osd_img, 8, 106, range_text)
        _draw_text(pipeline.osd_img, 8, 132, "GPIO29 select  GPIO30+ GPIO31-")
        _draw_text(pipeline.osd_img, 8, 158, "Short GPIO27: discard/exit")
        _draw_text(pipeline.osd_img, 8, 184, "Hold GPIO27: save/exit")
        return

    _draw_text(
        pipeline.osd_img,
        8,
        72,
        "ACQ=%.2f TRK=%.2f NMS=%.2f" % (
            values["confidence_threshold"],
            values["track_confidence_threshold"],
            values["nms_threshold"],
        ),
    )
    _draw_text(
        pipeline.osd_img,
        8,
        98,
        "stable=%d lost=%d balls=%d fps=%.1f" % (
            values["stable_frame_count"],
            values["lost_frame_count"],
            detection_count,
            fps,
        ),
    )
    _draw_text(pipeline.osd_img, 8, 124, "Short GPIO27: enter tuning")


def main(return_on_mode=False, buttons=None, current_flag=0):
    """Run the detector tuning screen; never creates or uses UART."""
    from yolo import (
        CAMERA_REBUILD_AFTER_FAILURES,
        DISPLAY_SIZE,
        GC_INTERVAL_FRAMES,
        KMODEL_PATH,
        LABELS,
        MODEL_INPUT_SIZE,
        RGB888P_SIZE,
        YoloV8TopKApp,
        create_camera_pipeline,
        get_frame_with_retry,
        rebuild_camera_pipeline,
        service_ide_interrupt,
    )

    pipeline = None
    detector = None
    try:
        tuning = RodTuning(TUNING_CONFIG_PATH, DEFAULT_TUNING)
        tuning.load()
        if buttons is None:
            from common_hw import MultiButton
            buttons = MultiButton(
                BUTTON_CONFIGS,
                long_press_ms=SAVE_LONG_PRESS_MS,
                repeat_delay_ms=ADJUST_REPEAT_DELAY_MS,
                repeat_ms=ADJUST_REPEAT_MS,
                repeat_names=("DECREASE", "INCREASE"),
            )
        if not buttons.is_ready():
            raise RuntimeError("tuning button initialization failed")

        detector = YoloV8TopKApp(
            KMODEL_PATH,
            MODEL_INPUT_SIZE,
            RGB888P_SIZE,
            DISPLAY_SIZE,
            LABELS,
            debug_mode=0,
        )
        detector.config_preprocess(ROD_FOCUS_ROIS)
        apply_tuning(detector, tuning)
        pipeline = create_camera_pipeline()
        display_width, display_height = pipeline.get_display_size()
        print("[TUNE] ready")

        frame_count = 0
        fps = 0.0
        fps_start_ms = time.ticks_ms()
        roi_index = 0
        consecutive_frame_failures = 0
        while True:
            service_ide_interrupt()
            for key_name, event_name in buttons.poll_events():
                if (return_on_mode and key_name == "MODE" and
                        event_name == "press"):
                    print("[TUNE] GPIO20: leave flag=0 and select next flag")
                    return "next_mode"
                if handle_tuning_event(tuning, key_name, event_name):
                    apply_tuning(detector, tuning)

            try:
                image = get_frame_with_retry(pipeline)
            except Exception as error:
                if "ide interrupt" in str(error).lower():
                    print("[TUNE] stopped by IDE")
                    break
                consecutive_frame_failures += 1
                if consecutive_frame_failures < CAMERA_REBUILD_AFTER_FAILURES:
                    time.sleep_ms(50)
                    continue
                print("[TUNE] rebuilding camera:", error)
                pipeline = rebuild_camera_pipeline(pipeline, "snapshot failure")
                consecutive_frame_failures = 0
                continue

            consecutive_frame_failures = 0

            detections = []
            for _ in range(ROD_FOCUS_INFERENCES_PER_FRAME):
                roi = ROD_FOCUS_ROIS[roi_index]
                detector.set_active_roi(roi)
                detections.extend(detector.run(image))
                roi_index = (roi_index + 1) % len(ROD_FOCUS_ROIS)
            detections = detector.apply_nms(detections)
            selected = select_detected_ball(
                detections, min(
                    tuning.values["confidence_threshold"],
                    tuning.values["track_confidence_threshold"],
                )
            )
            if selected is not None:
                roi_index = roi_index_for_x(selected[1])

            detector.draw_result(pipeline, detections, fps)
            draw_tuning_overlay(
                pipeline, tuning, len(detections), fps, RGB888P_SIZE[0],
                RGB888P_SIZE[1], display_width, display_height, current_flag
            )
            pipeline.show_image()

            frame_count += 1
            now_ms = time.ticks_ms()
            elapsed_ms = time.ticks_diff(now_ms, fps_start_ms)
            if elapsed_ms >= 1000:
                fps = frame_count * 1000.0 / elapsed_ms
                frame_count = 0
                fps_start_ms = now_ms
            if frame_count % GC_INTERVAL_FRAMES == 0:
                gc.collect()
    except Exception as error:
        print("[TUNE] failed:", error)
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
