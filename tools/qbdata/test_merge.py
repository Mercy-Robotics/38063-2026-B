"""emit.py merge: layer precedence, C2, C6, C7, the CONFLICT interim, and the approval gate C20."""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import emit  # noqa: E402
from testsupport import DataCopy  # noqa: E402


def measured(value, unit, **extra):
    rec = {"value": value, "unit": unit, "date": "2026-12-14", "by": "QA", "method": "caliper", "uncertainty": 0.1}
    rec.update(extra)
    return rec


class MergeTest(unittest.TestCase):
    def test_the_committed_data_merges(self):
        with DataCopy() as d:
            docs = emit.load_all(os.path.join(d.root, "data"))
            values, problems, warnings = emit.merge(docs)
            self.assertEqual(problems, [])
            self.assertEqual(values["lift.softLow"]["value"], 2.0)
            self.assertEqual(values["lift.softHigh"]["value"], 148.0)
            self.assertEqual(values["limelight.lensCode"]["value"][1], 100.0)
            self.assertEqual(values["limelight.lens"]["value"][1], 95.0)
            self.assertIs(values["shovel.flowerOnly"]["value"], True)

    def test_measured_beats_cad_and_derived_values_follow(self):
        with DataCopy() as d:
            m = d.load("measured.json")
            m["values"]["lift.motorCountsPerRev"] = measured(384.8, "count")
            d.save("measured.json", m)
            values, problems, _ = emit.merge(emit.load_all(os.path.join(d.root, "data")))
            self.assertEqual(problems, [])
            self.assertEqual(values["lift.motorCountsPerRev"]["status"], "MEASURED")
            self.assertAlmostEqual(values["lift.countsPerMm"]["value"], 384.8 / values["lift.mmPerPulleyTurn"]["value"])

    def test_c6_measured_far_from_cad_needs_ack(self):
        with DataCopy() as d:
            m = d.load("measured.json")
            m["values"]["lift.travel"] = measured(160.0, "mm")
            d.save("measured.json", m)
            problems = emit.merge(emit.load_all(os.path.join(d.root, "data")))[1]
            self.assertTrue(any(p.startswith("C6") for p in problems))
            m["values"]["lift.travel"] = measured(160.0, "mm", ack_cad=150.0)
            d.save("measured.json", m)
            problems = emit.merge(emit.load_all(os.path.join(d.root, "data")))[1]
            self.assertFalse(any(p.startswith("C6") for p in problems))

    def test_c7_a_decision_must_agree_with_the_winning_source(self):
        with DataCopy() as d:
            dec = d.load("decisions.json")
            dec["decisions"]["8b"]["values"]["limelight.pitch"] = [30.0, "deg"]
            d.save("decisions.json", dec)
            problems = emit.merge(emit.load_all(os.path.join(d.root, "data")))[1]
            self.assertTrue(any(p.startswith("C7") and "limelight.pitch" in p for p in problems))

    def test_a_conflict_needs_an_interim_value(self):
        with DataCopy() as d:
            dec = d.load("decisions.json")
            del dec["interim"]["lift.softLow"]
            d.save("decisions.json", dec)
            problems = emit.merge(emit.load_all(os.path.join(d.root, "data")))[1]
            self.assertTrue(any("lift.softLow" in p and "interim" in p for p in problems))

    def test_c2_carried_changed_since_extract(self):
        with DataCopy() as d:
            with open(d.path("carried.json"), "a", encoding="utf-8", newline="\n") as f:
                f.write("\n")
            with self.assertRaises(emit.EmitError) as ctx:
                emit.build(d.root)
            self.assertIn("C2", str(ctx.exception))

    def test_c20_the_approval_gate_lists_every_open_value(self):
        with DataCopy() as d:
            dec = d.load("decisions.json")
            dec["decisions"]["1"]["values"]["mass.cap"] = [10000.0, "g"]  # over the cap: I14
            d.save("decisions.json", dec)
            with self.assertRaises(emit.EmitError) as ctx:
                emit.build(d.root, approved=True)
            self.assertIn("C20", str(ctx.exception))
            self.assertIn("I14", str(ctx.exception))

    def test_the_shovel_must_stay_flower_only(self):
        with DataCopy() as d:
            dec = d.load("decisions.json")
            dec["decisions"]["shovel-v2"]["values"]["shovel.flowerOnly"] = [False, "bool"]
            d.save("decisions.json", dec)
            with self.assertRaises(emit.EmitError) as ctx:
                emit.build(d.root)
            self.assertIn("FLOWER ONLY", str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
