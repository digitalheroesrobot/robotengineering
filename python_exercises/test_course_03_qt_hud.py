"""Dependency-free tests for the pure helper functions in Course 3 HUD."""

import math
import unittest

from course_03_qt_hud_helpers import clamp_percent, format_metric


class HudHelperTests(unittest.TestCase):
    def test_progress_is_clamped(self):
        self.assertEqual(clamp_percent(-10), 0)
        self.assertEqual(clamp_percent(35.4), 35)
        self.assertEqual(clamp_percent(150), 100)

    def test_progress_rejects_nan_and_infinity(self):
        with self.assertRaises(ValueError):
            clamp_percent(math.nan)
        with self.assertRaises(ValueError):
            clamp_percent(math.inf)

    def test_metric_formatting(self):
        self.assertEqual(format_metric(12.345, "mm/s"), "12.3 mm/s")
        self.assertEqual(format_metric(4, "°", decimals=0), "4 °")

    def test_nonfinite_metric_is_unknown(self):
        self.assertEqual(format_metric(math.nan, "mm/s"), "--")

    def test_decimal_precision_is_validated(self):
        with self.assertRaises(ValueError):
            format_metric(1.0, "m", decimals=-1)
        with self.assertRaises(ValueError):
            format_metric(1.0, "m", decimals=7)


if __name__ == "__main__":
    unittest.main()
