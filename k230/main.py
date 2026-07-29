"""K230 GPIO mode selector and task-start notifier."""

import sys
import time


FLAG_DEBUG = 0
FLAG_IDLE_1 = 1
FLAG_IDLE_2 = 2
FLAG_ROD_ALTERNATE = 3
FLAG_ROD_POSITION_1 = 4
FLAG_ROD_POSITION_2 = 5
FLAG_ROD_INITIAL_POSITION = 6
FLAG_COUNT = 7

MODE_BUTTON_PIN = 20
MODE_BUTTON_GPIO = 20
START_BUTTON_PIN = 27
START_BUTTON_GPIO = 27

def add_application_paths():
    """Find application modules when main.py is started from flash or SD."""
    for path in (
        "/flash/lib",
        "/flash/app",
        "/flash",
        "/sdcard/lib",
        "/sdcard",
        ".",
        "/sdcard/app",
    ):
        try:
            sys.path.remove(path)
        except ValueError:
            pass
        sys.path.insert(0, path)


def next_flag(flag):
    """Return the next mode flag, wrapping after flag 6."""
    return (int(flag) + 1) % FLAG_COUNT


def _sleep_ms(milliseconds):
    try:
        time.sleep_ms(milliseconds)
    except AttributeError:
        time.sleep(milliseconds / 1000.0)


def _service_ide_interrupt():
    try:
        import os
        exitpoint = getattr(os, "exitpoint", None)
        if exitpoint is not None:
            exitpoint()
    except (AttributeError, ImportError):
        pass


def _print_mode(flag):
    if flag == FLAG_DEBUG:
        print("[MODE] flag=0 rod_tuning; camera starts now, GPIO20 selects flag 1")
    elif flag in (FLAG_IDLE_1, FLAG_IDLE_2):
        print("[MODE] flag=%d ready; press GPIO27 to notify task start" % flag)
    elif flag == FLAG_ROD_ALTERNATE:
        print("[MODE] flag=3 ready mode_1; press GPIO27 to start")
    elif flag in (FLAG_ROD_POSITION_1, FLAG_ROD_POSITION_2):
        print("[MODE] flag=%d ready mode_2; press GPIO27 to start" % flag)
    else:
        print("[MODE] flag=6 ready mode_3; press GPIO27 to start")


def _notify_task_start(flag):
    """Send the start notification for modes without a K230 vision task."""
    print("[MODE] GPIO27 starts communication for flag=%d" % flag)
    import mode_2

    mode_2.send_task_start(flag)
    print("[MODE] flag=%d start notification sent; no K230 vision task" % flag)


def _open_selected_task(flag, buttons):
    """Open and initialize vision now; its GPIO27 handler starts UART later."""
    print("[MODE] opening flag=%d; initializing camera and model" % flag)
    if flag == FLAG_ROD_ALTERNATE:
        import mode_1
        return mode_1.main(task_flag=flag, wait_for_start=True,
                           buttons=buttons)
    if flag in (FLAG_ROD_POSITION_1, FLAG_ROD_POSITION_2):
        import mode_2
        return mode_2.main(task_flag=flag, wait_for_start=True,
                           buttons=buttons)
    if flag == FLAG_ROD_INITIAL_POSITION:
        import mode_3
        return mode_3.main(reference_at_startup=True, task_flag=flag,
                           wait_for_start=True, buttons=buttons)


def _create_input_keys():
    from common_hw import MultiButton

    keys = MultiButton(
        (
            ("MODE", MODE_BUTTON_PIN, MODE_BUTTON_GPIO),
            ("ENTER_SAVE", START_BUTTON_PIN, START_BUTTON_GPIO),
            ("SELECT", 29, 29),
            ("INCREASE", 30, 30),
            ("DECREASE", 31, 31),
        ),
        repeat_names=("INCREASE", "DECREASE"),
    )
    if not keys.is_ready():
        raise RuntimeError("GPIO20/GPIO27 button initialization failed")
    return keys


def main():
    add_application_paths()

    flag = FLAG_DEBUG
    keys = _create_input_keys()
    print("[MODE] GPIO20 selects/opens mode; GPIO27 starts communication")
    while True:
        _service_ide_interrupt()
        if flag == FLAG_DEBUG:
            _print_mode(flag)
            import rod_tuning
            action = rod_tuning.main(
                return_on_mode=True, buttons=keys, current_flag=flag
            )
            if action != "next_mode":
                return
            flag = next_flag(flag)
            continue

        if flag >= FLAG_ROD_ALTERNATE:
            _print_mode(flag)
            action = _open_selected_task(flag, keys)
            if action == "next_mode":
                flag = next_flag(flag)
                continue
            return

        _print_mode(flag)
        communication_started = False
        while flag in (FLAG_IDLE_1, FLAG_IDLE_2):
            _service_ide_interrupt()
            mode_changed = False
            for key_name, event_name in keys.poll_events():
                if event_name != "press":
                    continue
                if key_name == "MODE":
                    flag = next_flag(flag)
                    communication_started = False
                    _print_mode(flag)
                    mode_changed = True
                    break
                if key_name == "ENTER_SAVE":
                    if communication_started:
                        print("[MODE] flag=%d communication already started" % flag)
                    else:
                        print("[MODE] GPIO27 confirmed flag=%d" % flag)
                        _notify_task_start(flag)
                        communication_started = True
                    break
            if mode_changed:
                if flag >= FLAG_ROD_ALTERNATE:
                    break
                continue
            _sleep_ms(10)


if __name__ == "__main__":
    main()
