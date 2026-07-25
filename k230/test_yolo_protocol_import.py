from pathlib import Path
import unittest


class YoloProtocolImportTest(unittest.TestCase):
    def test_protocol_paths_are_initialized_before_protocol_import(self):
        source = Path("yolo.py").read_text(encoding="utf-8")
        protocol_import = source.index("from steelball_protocol import")
        prefix = source[:protocol_import]
        self.assertIn("def _append_import_paths", prefix)
        self.assertIn("_append_import_paths()", prefix)
        self.assertIn('"/sdcard/app"', prefix)


if __name__ == "__main__":
    unittest.main()
