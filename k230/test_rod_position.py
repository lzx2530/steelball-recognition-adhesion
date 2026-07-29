import json
from pathlib import Path
import unittest

import mode_2
from rod_tuning import (
    ROD_FOCUS_ROIS as TUNING_FOCUS_ROIS,
    RodTuning,
    handle_tuning_event,
    roi_index_for_x as tuning_roi_index_for_x,
)


class RodPositionMathTest(unittest.TestCase):
    def test_center_and_end_offsets(self):
        self.assertEqual(mode_2.ball_offset_mm(320, 80, 560), 0.0)
        self.assertEqual(mode_2.ball_offset_mm(80, 80, 560), -125.0)
        self.assertEqual(mode_2.ball_offset_mm(560, 80, 560), 125.0)

    def test_direction_can_be_reversed(self):
        self.assertEqual(
            mode_2.ball_offset_mm(440, 80, 560, position_sign=-1),
            -62.5,
        )

    def test_relative_offset_uses_startup_position_as_zero(self):
        self.assertEqual(
            mode_2.relative_offset_mm(416, 320, 80, 560),
            50.0,
        )
        self.assertEqual(
            mode_2.relative_offset_mm(224, 320, 80, 560),
            -50.0,
        )

    def test_selects_highest_confidence_ball_in_rod(self):
        detections = [
            [0, 0.95, 600, 100, 620, 120],
            [0, 0.40, 280, 150, 300, 170],
            [0, 0.70, 320, 150, 340, 170],
        ]
        selection = mode_2.select_rod_ball(
            detections, left_x=80, right_x=560, y_min=100, y_max=200,
        )
        self.assertIsNotNone(selection)
        self.assertEqual(selection[4], 0.70)

    def test_packet_layout(self):
        packet = mode_2.pack_rod_position(-25, 0x03, 876)
        self.assertEqual(packet, bytes((0x03, 0xE7, 0xFF, 0x6C, 0x03)))

    def test_task_start_payload_contains_the_selected_flag(self):
        self.assertEqual(mode_2.TYPE_TASK_START, 0x13)
        self.assertEqual(mode_2.pack_task_start(3), bytes((3,)))
        with self.assertRaises(ValueError):
            mode_2.pack_task_start(0)

    def test_loads_shared_tuning_values(self):
        path = Path("_test_rod_tuning.json")
        try:
            path.write_text(json.dumps({
                "confidence_threshold": 0.22,
                "track_confidence_threshold": 0.12,
                "nms_threshold": 0.50,
                "stable_frame_count": 4,
                "lost_frame_count": 6,
                "rod_left_x_px": 96,
                "rod_right_x_px": 544,
            }))
            values = mode_2.load_position_tuning(str(path))
            self.assertEqual(values["confidence_threshold"], 0.22)
            self.assertEqual(values["track_confidence_threshold"], 0.12)
            self.assertEqual(values["nms_threshold"], 0.50)
            self.assertEqual(values["stable_frame_count"], 4)
            self.assertEqual(values["lost_frame_count"], 6)
            self.assertEqual(values["rod_left_x_px"], 96)
            self.assertEqual(values["rod_right_x_px"], 544)
        finally:
            path.unlink(missing_ok=True)

    def test_rod_tuning_persists_endpoints_without_offline_tuning(self):
        path = Path("_test_self_contained_rod_tuning.json")
        try:
            tuning = RodTuning(str(path), {
                "rod_left_x_px": 88,
                "rod_right_x_px": 552,
            })
            self.assertTrue(tuning.save())
            values = mode_2.load_position_tuning(str(path))
            self.assertEqual(values["rod_left_x_px"], 88)
            self.assertEqual(values["rod_right_x_px"], 552)
        finally:
            path.unlink(missing_ok=True)

    def test_tuning_short_discards_and_long_saves_then_exits(self):
        path = Path("_test_tuning_exit.json")
        try:
            tuning = RodTuning(str(path), {"confidence_threshold": 0.20})
            handle_tuning_event(tuning, "ENTER_SAVE", "short")
            self.assertTrue(tuning.menu_active)
            tuning.adjust(1)
            self.assertEqual(tuning.values["confidence_threshold"], 0.22)

            handle_tuning_event(tuning, "ENTER_SAVE", "short")
            self.assertFalse(tuning.menu_active)
            self.assertEqual(tuning.values["confidence_threshold"], 0.20)

            handle_tuning_event(tuning, "ENTER_SAVE", "short")
            tuning.adjust(1)
            handle_tuning_event(tuning, "ENTER_SAVE", "long")
            self.assertFalse(tuning.menu_active)
            self.assertEqual(
                json.loads(path.read_text())["confidence_threshold"], 0.22
            )
        finally:
            path.unlink(missing_ok=True)

    def test_focused_rois_cover_the_default_rod(self):
        self.assertEqual(TUNING_FOCUS_ROIS, mode_2.ROD_FOCUS_ROIS)
        left_edge = min(roi[0] for roi in mode_2.ROD_FOCUS_ROIS)
        right_edge = max(roi[0] + roi[2] for roi in mode_2.ROD_FOCUS_ROIS)
        self.assertLessEqual(left_edge, mode_2.ROD_LEFT_X_PX)
        self.assertGreaterEqual(right_edge, mode_2.ROD_RIGHT_X_PX)
        for _, y, _, height in mode_2.ROD_FOCUS_ROIS:
            self.assertLessEqual(y, mode_2.ROD_Y_MIN_PX)
            self.assertGreaterEqual(y + height - 1, mode_2.ROD_Y_MAX_PX)

    def test_tracking_prefers_the_roi_containing_the_ball(self):
        self.assertEqual(mode_2.roi_index_for_x(100), 0)
        self.assertEqual(mode_2.roi_index_for_x(320), 1)
        self.assertEqual(mode_2.roi_index_for_x(520), 2)
        self.assertEqual(tuning_roi_index_for_x(320), 1)

    def test_alternating_target_switches_from_positive_to_negative(self):
        target = mode_2.AlternatingTarget(
            positive_mm=50, negative_mm=-50, arrival_tolerance_mm=2,
        )
        self.assertEqual(target.update(0), -50.0)
        self.assertFalse(target.switched)
        # Arrival at +5 cm immediately changes the transmitted reference.
        self.assertEqual(target.update(52), 102.0)
        self.assertTrue(target.switched)
        self.assertEqual(target.target_mm, -50.0)
        self.assertEqual(target.update(-45), 5.0)
        self.assertFalse(target.completed)
        self.assertEqual(target.update(-50), 0.0)
        self.assertTrue(target.completed)


if __name__ == "__main__":
    unittest.main()
