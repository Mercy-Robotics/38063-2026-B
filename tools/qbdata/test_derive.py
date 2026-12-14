import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import derive  # noqa: E402


class DeriveTest(unittest.TestCase):
    def test_box_spans_and_extents(self):
        lo, hi = [-226.0, -226.0, 0.0], [226.2, 226.0, 455.2]
        self.assertEqual(derive.span(lo, hi), [452.2, 452.0, 455.2])
        self.assertAlmostEqual(derive.extent_front(lo, hi), 226.2)
        self.assertAlmostEqual(derive.extent_rear(lo, hi), 226.0)
        self.assertAlmostEqual(derive.extent_left(lo, hi), 226.0)
        self.assertAlmostEqual(derive.extent_right(lo, hi), 226.0)

    def test_gears_and_counts(self):
        self.assertEqual(derive.teeth_from_pitch_radius(70.4, 0.8), 176)
        self.assertEqual(derive.teeth_from_pitch_radius(25.6, 0.8), 64)
        self.assertAlmostEqual(derive.ratio(176, 64), 2.75)
        self.assertAlmostEqual(derive.counts_per_deg(8192, 2.75), 62.5777777778)
        self.assertAlmostEqual(derive.counts_per_mm(384.5, 80.0), 4.80625)
        self.assertEqual(derive.counts_through(28, 24, 16), 42)
        self.assertAlmostEqual(derive.hood_ratio(78.0, 39.0), 4.0)

    def test_pod_offsets(self):
        self.assertEqual(derive.second([-120.0, -84.0, 47.0]), -84.0)
        self.assertEqual(derive.first([-195.0, -4.75, 47.0]), -195.0)

    def test_wall_directions_and_insets(self):
        self.assertEqual(derive.wall_direction([210.0, 0.0, 256.0]), [1.0, 0.0, 0.0])
        self.assertEqual(derive.wall_direction([0.0, -205.0, 256.0]), [0.0, -1.0, 0.0])
        self.assertEqual(derive.wall_direction([-210.0, 0.0, 153.5]), [-1.0, 0.0, 0.0])
        self.assertAlmostEqual(derive.wall_inset(226.2, [210.0, 0.0, 256.0]), 16.2)

    def test_lens_with_lateral_keeps_the_side(self):
        self.assertEqual(derive.lens_with_lateral([-99.9, 95.0, 424.95], 100.0), [-99.9, 100.0, 424.95])
        self.assertEqual(derive.lens_with_lateral([-99.9, -95.0, 424.95], 100.0), [-99.9, -100.0, 424.95])

    def test_every_manifest_function_exists(self):
        import manifest
        for r in manifest.RECORDS:
            if r["kind"] == "derived":
                self.assertIn(r["src"][0], derive.FUNCS, r["key"])


if __name__ == "__main__":
    unittest.main()
