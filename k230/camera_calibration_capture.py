"""Capture checkerboard images on K230 for host-side OpenCV calibration."""

import gc
import os
import sys
import time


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

try:
    from common_hw import (Display, MultiButton, camera_deinit, camera_init,
                           camera_snapshot, camera_start, display_init, draw_text)
except ImportError:
    raise ImportError(
        "common_hw not found; copy common_hw.py to /sdcard/app with this script."
    )


CAMERA_ID = 2
FRAME_WIDTH = 640
FRAME_HEIGHT = 360
SENSOR_HMIRROR = True
SENSOR_VFLIP = True
SAMPLE_DIR = "/sdcard/app/camera_calibration_samples"
FILE_PREFIX = "calib_"
FILE_EXTENSION = ".jpg"
JPEG_QUALITY = 95
SNAPSHOT_RETRY_DELAY_MS = 8


BUTTON_CONFIGS = (
    ("KEY1", 28, 28),
    ("KEY2", 29, 29),
    ("KEY3", 30, 30),
    ("KEY4", 31, 31),
)


def _ensure_sample_dir():
    try:
        os.stat(SAMPLE_DIR)
    except OSError:
        os.mkdir(SAMPLE_DIR)


def _sample_names():
    try:
        names = os.listdir(SAMPLE_DIR)
    except OSError:
        return []
    return sorted(
        name for name in names
        if name.startswith(FILE_PREFIX) and name.endswith(FILE_EXTENSION)
    )


def _next_sample_name():
    max_index = 0
    for name in _sample_names():
        number_text = name[len(FILE_PREFIX):-len(FILE_EXTENSION)]
        try:
            max_index = max(max_index, int(number_text))
        except ValueError:
            pass
    return "{}{:03d}{}".format(FILE_PREFIX, max_index + 1, FILE_EXTENSION)


def _save_frame(frame):
    filename = _next_sample_name()
    path = SAMPLE_DIR + "/" + filename
    try:
        frame.save(path, quality=JPEG_QUALITY)
    except TypeError:
        frame.save(path)
    return filename


def _delete_last_sample():
    names = _sample_names()
    if not names:
        return None
    filename = names[-1]
    os.remove(SAMPLE_DIR + "/" + filename)
    return filename


def _draw_status(frame, count, status):
    frame.draw_rectangle(0, 0, FRAME_WIDTH, 46, color=(0, 0, 0), fill=True)
    draw_text(frame, 8, 6, "CALIB CAPTURE  {} saved".format(count),
              color=(255, 255, 0), scale=1)
    draw_text(frame, 8, 25, "K1 save | K2 delete | K2 hold exit",
              color=(255, 255, 255), scale=1)
    if status:
        frame.draw_rectangle(0, FRAME_HEIGHT - 26, FRAME_WIDTH, 26,
                             color=(0, 0, 0), fill=True)
        draw_text(frame, 8, FRAME_HEIGHT - 23, status,
                  color=(0, 255, 0), scale=1)


def main():
    print("K230 camera calibration capture")
    print("image size: {}x{}".format(FRAME_WIDTH, FRAME_HEIGHT))
    print("save path:", SAMPLE_DIR)
    print("KEY1 short: save; KEY2 short: delete last; KEY2 long: exit")

    _ensure_sample_dir()
    keys = MultiButton(BUTTON_CONFIGS)
    display_init(FRAME_WIDTH, FRAME_HEIGHT)
    sensor = camera_init(CAMERA_ID)
    camera_start(
        sensor,
        camera_id=CAMERA_ID,
        width=FRAME_WIDTH,
        height=FRAME_HEIGHT,
        hmirror=SENSOR_HMIRROR,
        vflip=SENSOR_VFLIP,
    )
    status = "Aim at board, then press KEY1"
    status_until_ms = 0
    running = True

    try:
        while running:
            os.exitpoint()
            try:
                frame = camera_snapshot(sensor)
            except RuntimeError as error:
                print("[Sensor] snapshot failed:", error)
                gc.collect()
                time.sleep_ms(SNAPSHOT_RETRY_DELAY_MS)
                continue

            for key_name, event_name in keys.poll_events():
                if key_name == "KEY1" and event_name == "short":
                    try:
                        saved_name = _save_frame(frame)
                        status = "Saved " + saved_name
                    except Exception as error:
                        status = "Save failed: " + str(error)
                    status_until_ms = time.ticks_add(time.ticks_ms(), 1600)
                elif key_name == "KEY2" and event_name == "short":
                    try:
                        deleted_name = _delete_last_sample()
                        status = ("Deleted " + deleted_name) if deleted_name else "No sample to delete"
                    except Exception as error:
                        status = "Delete failed: " + str(error)
                    status_until_ms = time.ticks_add(time.ticks_ms(), 1600)
                elif key_name == "KEY2" and event_name == "long":
                    running = False

            if status_until_ms and time.ticks_diff(status_until_ms, time.ticks_ms()) < 0:
                status = ""
                status_until_ms = 0
            _draw_status(frame, len(_sample_names()), status)
            Display.show_image(frame)
            time.sleep_ms(20)
    except KeyboardInterrupt:
        print("Capture stopped by terminal")
    except Exception as error:
        print("[Capture] error:", error)
        sys.print_exception(error)
    finally:
        camera_deinit(sensor)
        print("Saved images:", len(_sample_names()))


if __name__ == "__main__":
    main()
