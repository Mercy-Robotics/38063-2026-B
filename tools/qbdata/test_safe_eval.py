import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import safe_eval  # noqa: E402

SRC = '''
import os
AX = (-100.0, 0.0)
STOP_DEG = 200.0
RING_PITCH_R = 0.8 * 176 / 2
PODS = dict(fwd=(-120.0, -84.0), strafe=(-195.0, -4.75))
A, B = 1.5, 2.5
TEETH = tuple(16 + 2 * k for k in range(3))
QB_LL = os.environ.get("QB_LL", "plate_l").strip().lower() or "plate_l"
BAD = make_part(3)
BUMPED = 1
BUMPED += 1
'''


class SafeEvalTest(unittest.TestCase):
    def setUp(self):
        self.t = safe_eval.evaluate_source(SRC, "turret.py")

    def test_allowed_nodes_evaluate(self):
        self.assertEqual(self.t.get("AX"), (-100.0, 0.0))
        self.assertEqual(self.t.get("STOP_DEG"), 200.0)
        self.assertAlmostEqual(self.t.get("RING_PITCH_R"), 70.4)
        self.assertEqual(self.t.get("PODS")["strafe"], (-195.0, -4.75))
        self.assertEqual((self.t.get("A"), self.t.get("B")), (1.5, 2.5))
        self.assertEqual(self.t.get("TEETH"), (16, 18, 20))
        self.assertEqual(safe_eval.lookup(self.t, "PODS", ["fwd", 1]), -84.0)

    def test_variant_pattern_returns_the_default(self):
        self.assertEqual(self.t.get("QB_LL"), "plate_l")
        self.assertEqual(self.t.variants.get("QB_LL"), "plate_l")

    def test_other_calls_are_unreachable(self):
        with self.assertRaises(safe_eval.Unreachable):
            self.t.get("BAD")
        with self.assertRaises(safe_eval.Unreachable):
            self.t.get("BUMPED")
        with self.assertRaises(KeyError):
            self.t.get("MISSING")


if __name__ == "__main__":
    unittest.main()
