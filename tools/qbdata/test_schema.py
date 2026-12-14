import copy
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import common  # noqa: E402
import schema  # noqa: E402


def load(name):
    return common.load_json(os.path.join(common.DATA, name))


class SchemaTest(unittest.TestCase):
    def test_the_committed_files_are_well_formed(self):
        docs = {n: load(n) for n in ("queen-bee.json", "carried.json", "decisions.json", "measured.json",
                                     "field.json", "fieldlab.json")}
        self.assertEqual(schema.validate_all(docs), [])

    def test_field_json_shape_limits(self):
        f = load("field.json")
        bad = copy.deepcopy(f)
        bad["values"]["zone.poly"] = {"value": [[0.0, 1.0], [2.0, 3.0]], "unit": "mm", "source": "x"}
        errors = []
        schema.validate_field(bad, errors)
        self.assertTrue(any("nested" in e for e in errors))
        bad = copy.deepcopy(f)
        bad["values"]["zone.long"] = {"value": [0.0] * 9, "unit": "mm", "source": "x"}
        errors = []
        schema.validate_field(bad, errors)
        self.assertTrue(any("limit 8" in e for e in errors))
        bad = copy.deepcopy(f)
        for i in range(120):
            bad["values"]["n.%d" % i] = {"value": 1.0, "unit": "mm", "source": "x"}
        errors = []
        schema.validate_field(bad, errors)
        self.assertTrue(any("limit 150" in e for e in errors))

    def test_field_measure_flag(self):
        f = load("field.json")
        measured = [k for k, rec in f["values"].items() if "measure" in rec.get("flags", [])]
        self.assertTrue(measured)
        for k in measured:
            self.assertTrue(f["values"][k]["note"].startswith("[MEASURE"), k)
        bad = copy.deepcopy(f)
        bad["values"]["n.x"] = {"value": 1.0, "unit": "mm", "source": "x", "flags": ["measure"]}
        errors = []
        schema.validate_field(bad, errors)
        self.assertTrue(any("measure flag needs a note" in e for e in errors))
        bad["values"]["n.x"]["note"] = "Synthetic [MEASURE] in the middle"
        errors = []
        schema.validate_field(bad, errors)
        self.assertTrue(any("measure flag needs a note" in e for e in errors))
        bad["values"]["n.x"]["note"] = "[MEASURE] Synthetic: half of 2.0"
        errors = []
        schema.validate_field(bad, errors)
        self.assertEqual(errors, [])
        errors = []
        schema.validate_queen_bee({"schema": 1, "values": {"a.b": {
            "value": 1.0, "unit": "mm", "flags": ["measure"], "date": "d", "by": "b", "method": "m"}}}, errors)
        self.assertTrue(any("unknown flag" in e for e in errors))

    def test_measured_records_need_date_by_and_method(self):
        errors = []
        schema.validate_measured({"schema": 1, "values": {"lift.travel": {"value": 150.0, "unit": "mm"}}}, errors)
        self.assertEqual(len(errors), 3)

    def test_design_frozen_needs_approval(self):
        d = load("decisions.json")
        d["approval"]["design_frozen"] = True
        errors = []
        schema.validate_decisions(d, errors)
        self.assertTrue(any("design_frozen" in e for e in errors))


if __name__ == "__main__":
    unittest.main()
