"""Persistent offline tuning values and five-button menu state."""

try:
    import ujson as json_mod
except ImportError:
    import json as json_mod


TUNING_ITEMS = (
    ("confidence_threshold", "ACQ", 0.25, 0.10, 0.70, 0.02, 2),
    ("track_confidence_threshold", "TRK", 0.15, 0.05, 0.50, 0.02, 2),
    ("near_ball_diameter_px", "NEAR PX", 105.0, 30.0, 180.0, 1.0, 0),
    ("stable_frame_count", "STABLE", 3, 1, 8, 1, 0),
    ("lost_frame_count", "LOST", 3, 1, 10, 1, 0),
    ("nms_threshold", "NMS", 0.45, 0.20, 0.70, 0.05, 2),
    ("exposure_us", "EXP US", 0, 0, 50000, 500, 0),
)


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


class OfflineTuning:
    def __init__(self, path, defaults=None):
        self.path = path
        self.items = TUNING_ITEMS
        self.values = {}
        for key, _, default, _, _, _, _ in self.items:
            self.values[key] = default
        if defaults is not None:
            for key in self.values:
                if key in defaults:
                    self.values[key] = self._normalise(key, defaults[key])
        self.selected_index = 0
        self.menu_active = False

    def _item(self, key):
        for item in self.items:
            if item[0] == key:
                return item
        raise KeyError(key)

    def _normalise(self, key, value):
        _, _, default, lower, upper, step, decimals = self._item(key)
        try:
            value = float(value)
        except (TypeError, ValueError):
            value = default
        value = clamp(value, lower, upper)
        if decimals == 0:
            return int(round(value))
        return round(value, decimals)

    def load(self):
        try:
            with open(self.path, "r") as stream:
                loaded_values = json_mod.load(stream)
            if not isinstance(loaded_values, dict):
                raise ValueError("configuration must be an object")
            for key in self.values:
                if key in loaded_values:
                    self.values[key] = self._normalise(key, loaded_values[key])
            return True
        except Exception as error:
            print("[TUNE] defaults used:", error)
            return False

    def save(self):
        try:
            with open(self.path, "w") as stream:
                json_mod.dump(self.values, stream)
            print("[TUNE] saved:", self.path)
            return True
        except Exception as error:
            print("[TUNE] save failed:", error)
            return False

    def selected_item(self):
        return self.items[self.selected_index]

    def selected_value(self):
        return self.values[self.selected_item()[0]]

    def selected_text(self):
        _, label, _, _, _, _, decimals = self.selected_item()
        value = self.selected_value()
        if decimals == 0:
            return label, str(int(value))
        return label, ("%%.%df" % decimals) % value

    def select(self, direction):
        self.selected_index = (self.selected_index + direction) % len(self.items)

    def adjust(self, direction):
        key, _, _, _, _, step, _ = self.selected_item()
        self.values[key] = self._normalise(
            key, self.values[key] + direction * step
        )

    def handle_event(self, key_name, event_name):
        if key_name == "MENU" and event_name == "long":
            if self.menu_active:
                self.save()
            self.menu_active = not self.menu_active
            return True
        if not self.menu_active:
            return False
        if key_name == "PREVIOUS" and event_name == "short":
            self.select(-1)
            return True
        if key_name == "NEXT" and event_name == "short":
            self.select(1)
            return True
        if key_name == "DECREASE" and event_name in ("press", "repeat"):
            self.adjust(-1)
            return True
        if key_name == "INCREASE" and event_name in ("press", "repeat"):
            self.adjust(1)
            return True
        return False
