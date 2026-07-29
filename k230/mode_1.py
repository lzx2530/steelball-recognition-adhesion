"""Alternate a steel-ball target from +5 cm to -5 cm.

This program reports the error relative to +50 mm at startup.  As soon as the
ball reaches +50 mm within the configured tolerance, it changes its reported
reference to -50 mm.  The UART frame is the existing TYPE_ROD_POSITION 0x12.
At -50 mm +/- 2 mm, flags bit 0x10 (STOP_REQUEST) is latched for the lower
controller to stop the motor.
"""

import gc
import sys
import time


def _append_import_paths():
    for candidate in (".", "/flash", "/flash/app", "/flash/lib", "/sdcard",
                      "/sdcard/app", "/sdcard/lib"):
        if candidate not in sys.path:
            sys.path.append(candidate)


_append_import_paths()

TARGET_POSITIVE_MM = 50.0
TARGET_NEGATIVE_MM = -50.0
ARRIVAL_TOLERANCE_MM = 2.0


def _draw_text(image, x, y, text, color):
    if hasattr(image, "draw_string_advanced"):
        image.draw_string_advanced(x, y, 20, text, color=color)
    else:
        image.draw_string(x, y, text, color=color, scale=1)


def draw_alternate_overlay(image, raw_width, raw_height, display_width,
                           display_height, selection, stable_frames,
                           target, rod_left_x, rod_right_x, task_flag=None):
    """Draw pipe endpoints, ball box, and the currently active target."""
    import mode_2 as rod

    rod.draw_position_overlay(
        image, raw_width, raw_height, display_width, display_height,
        selection, stable_frames, osd=True, left_x=rod_left_x,
        right_x=rod_right_x, task_flag=task_flag,
    )
    target_x = rod_left_x + (
        (target.target_mm / rod.ROD_LENGTH_MM + 0.5) *
        (rod_right_x - rod_left_x)
    )
    display_target_x = int(target_x * display_width / raw_width)
    image.draw_line(display_target_x, 0, display_target_x, display_height - 1,
                    color=(0, 255, 0, 0), thickness=2)
    phase = "-5cm" if target.switched else "+5cm"
    if target.completed:
        phase = "STOP"
    _draw_text(image, 8, 62, "target=%s tol=%dmm" % (
        phase, int(ARRIVAL_TOLERANCE_MM)), (0, 255, 0, 0))


def main(task_flag=None, uart_link=None, wait_for_start=False, buttons=None):
    """Run the +5 cm then -5 cm target-reference position sender."""
    import mode_2 as rod
    from yolo import (
        CAMERA_REBUILD_AFTER_FAILURES,
        CAMERA_RESTART_INTERVAL_MS,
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

    tuning_values = rod.load_position_tuning()
    confidence_threshold = float(tuning_values["confidence_threshold"])
    track_confidence_threshold = float(
        tuning_values["track_confidence_threshold"])
    nms_threshold = float(tuning_values["nms_threshold"])
    stable_frame_requirement = int(tuning_values["stable_frame_count"])
    lost_frame_limit = int(tuning_values["lost_frame_count"])
    rod_left_x = int(tuning_values["rod_left_x_px"])
    rod_right_x = int(tuning_values["rod_right_x_px"])
    raw_width, raw_height = RGB888P_SIZE
    if not (0 <= rod_left_x < rod_right_x < raw_width):
        raise ValueError("invalid calibrated rod endpoints")

    pipeline = None
    detector = None
    communication_started = uart_link is not None
    try:
        gc.collect()
        detector = YoloV8TopKApp(
            KMODEL_PATH, MODEL_INPUT_SIZE, RGB888P_SIZE, DISPLAY_SIZE, LABELS,
            confidence_threshold=min(confidence_threshold,
                                     track_confidence_threshold),
            nms_threshold=nms_threshold, debug_mode=0,
        )
        detector.config_preprocess(rod.ROD_FOCUS_ROIS)
        pipeline = create_camera_pipeline()
        display_width, display_height = pipeline.get_display_size()
        if buttons is None:
            buttons = rod.create_task_buttons()
        if uart_link is None:
            if wait_for_start:
                if task_flag is None:
                    raise ValueError("task_flag is required when waiting for GPIO27")
                print("[TASK] vision ready; GPIO20=next flag, GPIO27=UART start")
            elif task_flag is not None:
                uart_link = rod.send_task_start(task_flag)
                communication_started = True
            else:
                uart_link = rod.K230UartLink(
                    uart_id=rod.UART_ID, tx_pin=rod.UART_TX_IO,
                    rx_pin=rod.UART_RX_IO, baudrate=rod.UART_BAUDRATE,
                )
                communication_started = True
        if communication_started and not uart_link.ready:
            raise RuntimeError("UART unavailable: " + uart_link.error)

        target = rod.AlternatingTarget(
            TARGET_POSITIVE_MM, TARGET_NEGATIVE_MM, ARRIVAL_TOLERANCE_MM
        )
        print("[ALT] target +50 mm")

        stable_frames = 0
        last_ball_x = None
        lost_frames = 0
        roi_index = 0
        last_report_ms = time.ticks_ms()
        last_camera_restart_ms = time.ticks_ms()
        frame_count = 0
        consecutive_frame_failures = 0
        while True:
            service_ide_interrupt()
            for key_name, event_name in buttons.poll_events():
                if key_name == "MODE" and event_name == "press":
                    print("[ALT] GPIO20: select next flag")
                    return "next_mode"
                if (key_name == "ENTER_SAVE" and event_name == "press" and
                        not communication_started):
                    uart_link = rod.send_task_start(task_flag)
                    communication_started = True
                    stable_frames = 0
                    last_ball_x = None
                    lost_frames = 0
                    target = rod.AlternatingTarget(
                        TARGET_POSITIVE_MM, TARGET_NEGATIVE_MM,
                        ARRIVAL_TOLERANCE_MM,
                    )
            frame_start_ms = time.ticks_ms()
            if (CAMERA_RESTART_INTERVAL_MS > 0 and
                    time.ticks_diff(frame_start_ms, last_camera_restart_ms) >=
                    CAMERA_RESTART_INTERVAL_MS):
                pipeline = rebuild_camera_pipeline(pipeline, "periodic refresh")
                last_camera_restart_ms = time.ticks_ms()
            try:
                image = get_frame_with_retry(pipeline)
            except Exception as error:
                if "ide interrupt" in str(error).lower():
                    print("[ALT] stopped by IDE")
                    break
                consecutive_frame_failures += 1
                if consecutive_frame_failures < CAMERA_REBUILD_AFTER_FAILURES:
                    time.sleep_ms(50)
                    continue
                print("[ALT] rebuilding camera:", error)
                pipeline = rebuild_camera_pipeline(pipeline, "snapshot failure")
                last_camera_restart_ms = time.ticks_ms()
                consecutive_frame_failures = 0
                continue

            consecutive_frame_failures = 0

            roi = rod.ROD_FOCUS_ROIS[roi_index]
            detector.set_active_roi(roi)
            detections = detector.apply_nms(detector.run(image))
            roi_index = (roi_index + 1) % len(rod.ROD_FOCUS_ROIS)
            selection_threshold = (track_confidence_threshold if last_ball_x is not None
                                   else confidence_threshold)
            selection = rod.select_rod_ball(
                detections, left_x=rod_left_x, right_x=rod_right_x,
                confidence_threshold=selection_threshold,
            )

            flags = 0
            offset_mm = rod.INVALID_OFFSET_MM
            confidence_permille = 0
            if selection is not None:
                _, _, ball_x, _, score, _, _, _, _ = selection
                roi_index = rod.roi_index_for_x(ball_x)
                lost_frames = 0
                confidence_permille = int(round(score * 1000.0))
                stable_frames = (
                    stable_frames + 1 if last_ball_x is not None and
                    abs(ball_x - last_ball_x) <= 96 else 1
                )
                last_ball_x = ball_x
                ball_position_mm = rod.ball_offset_mm(
                    ball_x, rod_left_x, rod_right_x
                )
                was_switched = target.switched
                was_completed = target.completed
                offset_mm = target.update(ball_position_mm)
                if not was_switched and target.switched:
                    print("[ALT] reached +5cm; target switched to -5cm")
                flags = rod.ROD_POSITION_VALID | rod.ROD_POSITION_IN_ROD
                if stable_frames >= stable_frame_requirement:
                    flags |= rod.ROD_POSITION_STABLE
                if target.completed:
                    # Latch bit 0x10 so the lower controller can stop safely.
                    flags |= rod.ROD_POSITION_STOP_REQUEST
                    if not was_completed:
                        print("[ALT] reached -5cm; STOP_REQUEST sent")
            else:
                stable_frames = 0
                lost_frames += 1
                if lost_frames >= lost_frame_limit:
                    last_ball_x = None

            pipeline.osd_img.clear()
            draw_alternate_overlay(
                pipeline.osd_img, raw_width, raw_height, display_width,
                display_height, selection, stable_frames, target, rod_left_x,
                rod_right_x, task_flag,
            )
            if not communication_started:
                _draw_text(
                    pipeline.osd_img, 8, 88, "GPIO27 start UART",
                    (0, 255, 255, 0),
                )
            pipeline.show_image()

            now_ms = time.ticks_ms()
            if (communication_started and
                    time.ticks_diff(now_ms, last_report_ms) >= rod.REPORT_INTERVAL_MS):
                payload = rod.pack_rod_position(offset_mm, flags,
                                                 confidence_permille)
                if not uart_link.send(rod.TYPE_ROD_POSITION, payload):
                    raise RuntimeError("UART send failed: " + uart_link.error)
                last_report_ms = now_ms
            frame_count += 1
            if frame_count % GC_INTERVAL_FRAMES == 0:
                gc.collect()
    except Exception as error:
        print("[ALT] failed:", error)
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
