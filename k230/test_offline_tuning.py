from pathlib import Path
import unittest

from offline_tuning import OfflineTuning


class OfflineTuningTest(unittest.TestCase):
    def setUp(self):
        self.path = Path("_test_offline_tuning.json")
        self.path.unlink(missing_ok=True)

    def tearDown(self):
        self.path.unlink(missing_ok=True)

    def test_values_are_bounded_and_persisted(self):
        tuning = OfflineTuning(str(self.path))
        tuning.values["confidence_threshold"] = tuning._normalise(
            "confidence_threshold", 9
        )
        tuning.values["stable_frame_count"] = tuning._normalise(
            "stable_frame_count", 0
        )
        self.assertEqual(tuning.values["confidence_threshold"], 0.70)
        self.assertEqual(tuning.values["stable_frame_count"], 1)
        self.assertTrue(tuning.save())

        loaded = OfflineTuning(str(self.path))
        self.assertTrue(loaded.load())
        self.assertEqual(loaded.values, tuning.values)

    def test_menu_adjusts_immediately_and_saves_on_exit(self):
        tuning = OfflineTuning(str(self.path))
        self.assertTrue(tuning.handle_event("MENU", "long"))
        self.assertTrue(tuning.menu_active)
        self.assertTrue(tuning.handle_event("INCREASE", "press"))
        self.assertEqual(tuning.values["confidence_threshold"], 0.22)
        self.assertTrue(tuning.handle_event("MENU", "long"))
        self.assertFalse(tuning.menu_active)
        self.assertTrue(self.path.exists())


if __name__ == "__main__":
    unittest.main()
