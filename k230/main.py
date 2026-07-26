"""K230 offline boot entry for the steel-ball YOLO application.

Copy this file, yolo.py, steelball_protocol.py, and the .kmodel file to the
same application directory on the board.  CanMV runs /flash/main.py at boot.
"""

import sys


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


add_application_paths()

import yolo


# K230 board-mounted LCD panel.  The detector's camera frame is scaled to this
# resolution for display, while inference continues to use the 640x360 input.
yolo.DISPLAY_MODE = "lcd"
yolo.DISPLAY_SIZE = [800, 480]


if __name__ == "__main__":
    yolo.main()
