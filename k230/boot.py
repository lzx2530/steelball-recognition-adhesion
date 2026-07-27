"""K230 SD-card boot entry.

Place this file in /sdcard together with main.py and its dependencies.
"""

import os
import sys

APP_ROOT = "/sdcard"

try:
    os.chdir(APP_ROOT)
except OSError:
    pass

for path in (APP_ROOT, APP_ROOT + "/app", APP_ROOT + "/lib"):
    if path not in sys.path:
        sys.path.append(path)

with open(APP_ROOT + "/main.py") as source:
    exec(source.read(), {"__name__": "__main__", "__file__": APP_ROOT + "/main.py"})
