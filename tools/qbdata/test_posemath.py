"""CONFIG-GEN.md 4.8 known answers (no CAD needed)."""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import common  # noqa: E402
import extract  # noqa: E402
import posemath as pm  # noqa: E402

AXIS = (-100.0, 0.0)
LENS_T = (0.1, 95.0, 424.95)


def config_values():
    qb = common.load_json(os.path.join(common.DATA, "queen-bee.json"))
    return qb["values"]


class PosemathTest(unittest.TestCase):
    def assertPoint(self, expected, got, places=3):
        for a, b in zip(expected, got):
            self.assertAlmostEqual(a, b, places=places)

    def test_lens_rows_at_the_cad_lateral_offset(self):
        self.assertPoint((-99.9, 95.0, 424.95), pm.turret_to_robot(LENS_T, 0.0, 0.0, AXIS))
        self.assertPoint((-195.0, 0.1, 574.95), pm.turret_to_robot(LENS_T, 90.0, 150.0, AXIS))
        self.assertPoint((-132.586, -89.237, 424.95), pm.turret_to_robot(LENS_T, -200.0, 0.0, AXIS))
        self.assertPoint((-100.1, -95.0, 424.95), pm.turret_to_robot(LENS_T, 180.0, 0.0, AXIS))

    def test_lens_rows_at_the_code_constant(self):
        lens = (0.1, 100.0, 424.95)
        self.assertPoint((-99.9, 100.0, 424.95), pm.turret_to_robot(lens, 0.0, 0.0, AXIS))
        self.assertPoint((-200.0, 0.1, 574.95), pm.turret_to_robot(lens, 90.0, 150.0, AXIS))
        self.assertPoint((-134.296, -93.935, 424.95), pm.turret_to_robot(lens, -200.0, 0.0, AXIS))
        self.assertPoint((-100.1, -100.0, 424.95), pm.turret_to_robot(lens, 180.0, 0.0, AXIS))

    def test_shot_heading(self):
        self.assertAlmostEqual(pm.shot_heading_robot_deg(0.0), 180.0)
        self.assertAlmostEqual(pm.shot_heading_robot_deg(-200.0), -20.0)
        self.assertAlmostEqual(pm.shot_heading_robot_deg(180.0), 0.0)

    def test_release_centers(self):
        g = extract.release_geometry(config_values())
        r80 = pm.release(80.0, 0.0, g)
        r45 = pm.release(45.0, 0.0, g)
        self.assertPoint((-106.49, 410.54), r80["center_xz"], places=2)
        self.assertPoint((-124.96, 446.03), r45["center_xz"], places=2)
        self.assertAlmostEqual(r45["gap"], 61.04, places=2)
        n45 = pm.release(45.0, 20.4, g)
        self.assertPoint((-118.43, 453.90), n45["center_xz"], places=2)
        self.assertAlmostEqual(n45["gap"], 81.41, places=2)
        self.assertAlmostEqual(n45["elev_deg"], 44.298, places=3)

    def test_field_frames(self):
        # Synthetic numbers, not field dimensions.
        self.assertAlmostEqual(pm.center_mm_to_f_mm(-1700.0, 1800.0), 100.0, places=6)
        self.assertAlmostEqual(254.0 / pm.MM_PER_IN, 10.0, places=9)
        x, y, psi = pm.alliance_flip(10.0, 20.0, 0.0, 100.0)
        self.assertAlmostEqual(x, 90.0, places=6)
        self.assertAlmostEqual(y, 80.0, places=6)
        self.assertAlmostEqual(psi, 180.0)
        fx, fy = pm.robot_point_to_field((1000.0, 2000.0), 90.0, (210.0, 0.0))
        self.assertAlmostEqual(fx, 1000.0, places=6)
        self.assertAlmostEqual(fy, 2210.0, places=6)

    def test_counts_drive_and_caps(self):
        self.assertAlmostEqual(pm.counts_per_deg(8192, 2.75), 62.578, places=3)
        self.assertAlmostEqual(pm.wheel_free_speed_mps(312, 104), 1.699, places=3)
        self.assertAlmostEqual(pm.g_to_mps2(0.328), 3.2166, places=4)
        self.assertAlmostEqual(pm.g_to_mps2(0.284), 2.7851, places=4)

    def test_ray_range(self):
        self.assertAlmostEqual(pm.ray_range((100.0, 0.0), (-1.0, 0.0), (1.0, 0.0), 0.0), 100.0)
        self.assertIsNone(pm.ray_range((100.0, 0.0), (0.0, 1.0), (1.0, 0.0), 0.0))


if __name__ == "__main__":
    unittest.main()
