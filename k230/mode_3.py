"""Send steel-ball displacement relative to its stable position at startup.

Copy this file and mode_2.py to /sdcard/app with the KModel file, then
run this file.  During startup, keep the ball still until the display changes
from ``locking ref`` to ``delta``.  UART type 0x12 remains unchanged; bit 0x08
in flags confirms that the initial reference point has been captured.
"""

import sys


APP_PATH = "/sdcard/app"
try:
    sys.path.remove(APP_PATH)
except ValueError:
    pass
sys.path.insert(0, APP_PATH)
from mode_2 import IMPLEMENTATION_ID, main

if IMPLEMENTATION_ID != "yolo-pipeline":
    raise RuntimeError("mode_2.py is not the yolo-pipeline version")


if __name__ == "__main__":
    main(reference_at_startup=True)
