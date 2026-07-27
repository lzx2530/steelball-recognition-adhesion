"""K230 offline boot entry for the steel-ball YOLO application.

Copy this file, yolo.py, steelball_protocol.py, common_hw.py, offline_tuning.py,
and the .kmodel file to the same application directory on the board.  CanMV
runs /flash/main.py at boot.
"""

import sys


BOOT_MARKER_PATH = "/sdcard/app/offline_boot_marker.txt"


def record_boot_attempt():
    count = 0
    try:
        with open(BOOT_MARKER_PATH, "r") as stream:
            count = int(stream.read().strip())
    except Exception:
        pass
    try:
        with open(BOOT_MARKER_PATH, "w") as stream:
            stream.write(str(count + 1))
    except Exception:
        pass


def add_application_paths():
    """Find yolo.py whether main.py boots from flash or the SD card."""
    for path in (
        ".",
        "/flash",
        "/flash/app",
        "/flash/lib",
        "/sdcard",
        "/sdcard/app",
        "/sdcard/lib",
    ):
        if path not in sys.path:
            sys.path.append(path)


record_boot_attempt()
add_application_paths()

import yolo


# K230 board-mounted LCD panel.  The detector's camera frame is scaled to this
# resolution for display, while inference continues to use the 640x360 input.
yolo.DISPLAY_MODE = "lcd"
yolo.DISPLAY_SIZE = [800, 480]


if __name__ == "__main__":
    yolo.main()
