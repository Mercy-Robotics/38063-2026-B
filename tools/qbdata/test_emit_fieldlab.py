"""emit.py and data/fieldlab.json (M2-PLAN.md 5.2, G9): only FL-10's row fit is emitted, into the three HIVE tag
row keys of FieldConfig, and only while field.json still flags them measure.

The fixture numbers are synthetic round values (400 mm rows), never field dimensions.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import common  # noqa: E402
import emit  # noqa: E402
from testsupport import DataCopy  # noqa: E402

ROW_FIT = {"tagRowUp": [400, 1200], "tagRowDown": [400, 900], "offsetAlong": [60, 180]}
META = {"date": "2027-01-03", "by": "ZZ", "field": "test", "method": "FL-10/1", "sdk": "12.0", "hub": "1.8.2",
        "fieldlab": "0000000", "samples": 2400, "raw": []}


def body(text):
    """The lines that do not carry input hashes or the config hash."""
    return [l for l in text.split("\n") if "CONFIG_HASH" not in l and "Inputs:" not in l]


def with_row_fit(d, fit=None):
    lab = d.load("fieldlab.json")
    lab["values"]["hiveTags"] = {"meta": dict(META), "rowFit": dict(fit or ROW_FIT)}
    d.save("fieldlab.json", lab)


class EmitFieldLabTest(unittest.TestCase):
    def test_the_empty_file_changes_nothing(self):
        lab = common.load_json(os.path.join(common.DATA, "fieldlab.json"))
        self.assertEqual(lab["values"], {})
        field = common.load_json(os.path.join(common.DATA, "field.json"))["values"]
        same, problems = emit.fieldlab_rows(field, lab)
        self.assertIs(same, field)
        self.assertEqual(problems, [])
        files = emit.build(common.REPO)[0]
        for rel, text in files.items():
            path = os.path.join(common.REPO, *rel.split("/"))
            self.assertEqual(common.read_text(path), text, rel + ": the empty fieldlab.json must change no output")

    def test_row_fit_replaces_the_three_rows_and_the_count_drops(self):
        with DataCopy() as d:
            before = emit.build(d.root)[0]
            with_row_fit(d)
            after = emit.build(d.root)[0]
            fc = emit.OUT_FILES["FieldConfig"]
            b, a = before[fc], after[fc]
            self.assertIn("HIVE_TAG_ROW_UP_OUT_M = 0.4;", a)
            self.assertIn("HIVE_TAG_ROW_UP_Z_M = 1.2;", a)
            self.assertIn("HIVE_TAG_ROW_DOWN_OUT_M = 0.4;", a)
            self.assertIn("HIVE_TAG_ROW_DOWN_Z_M = 0.9;", a)
            self.assertIn("TAG_OFFSET_ALONG_INNER_M = 0.06;", a)
            self.assertIn("TAG_OFFSET_ALONG_OUTER_M = 0.18;", a)
            self.assertIn("FieldLab FL-10 2027-01-03", a)
            n = len(emit.field_unmeasured(d.load("field.json")["values"]))
            self.assertIn("UNMEASURED_COUNT = %d;" % n, b)
            self.assertIn("UNMEASURED_COUNT = %d;" % (n - 3), a)
            for key in ("hive.tagRowUp", "hive.tagRowDown", "tag.offsetAlong"):
                self.assertIn('"%s"' % key, b)
                self.assertNotIn('"%s"' % key, a)
            # Only the three keys' lines and the unmeasured list change in FieldConfig.
            new_lines = set(body(a)) - set(body(b))
            gone = set(body(b)) - set(body(a))
            for line in new_lines | gone:
                self.assertTrue(any(s in line for s in ("TAG_ROW", "TAG_OFFSET", "tagRow", "offsetAlong",
                                                        "UNMEASURED_COUNT", '",')), line)
            for name in (emit.OUT_FILES["Ports"], emit.OUT_FILES["ClearanceMap"], emit.OUT_FILES["xml"]):
                self.assertEqual(body(before[name]), body(after[name]), name)
            # Deterministic.
            self.assertEqual(emit.build(d.root)[0], after)

    def test_a_partial_row_fit_replaces_only_its_keys(self):
        with DataCopy() as d:
            with_row_fit(d, {"tagRowUp": [400, 1200]})
            lab = d.load("fieldlab.json")
            field = d.load("field.json")["values"]
            out, problems = emit.fieldlab_rows(field, lab)
            self.assertEqual(problems, [])
            self.assertEqual(out["hive.tagRowUp"]["value"], [400.0, 1200.0])
            self.assertNotIn("measure", out["hive.tagRowUp"]["flags"])
            self.assertIs(out["hive.tagRowDown"], field["hive.tagRowDown"])

    def test_a_key_measured_in_both_files_fails_naming_both(self):
        with DataCopy() as d:
            f = d.load("field.json")
            rec = f["values"]["hive.tagRowUp"]
            rec["flags"] = [x for x in rec["flags"] if x != "measure"]
            rec["note"] = "Synthetic test edit"
            d.save("field.json", f)
            with_row_fit(d)
            with self.assertRaises(emit.EmitError) as ctx:
                emit.build(d.root)
            msg = str(ctx.exception)
            self.assertIn("hive.tagRowUp", msg)
            self.assertIn("data/field.json", msg)
            self.assertIn("data/fieldlab.json", msg)

    def test_nothing_else_in_fieldlab_json_is_emitted(self):
        with DataCopy() as d:
            before = emit.build(d.root)[0]
            lab = d.load("fieldlab.json")
            lab["values"]["sdStall"] = {"meta": dict(META, method="FL-15/1"),
                                        "good": {"longestMs": 120.0, "stallsPerMin": 0.5}}
            lab["values"]["hiveTags"] = {"meta": dict(META), "tapeCheckMm": {
                "n": 2, "p50": 2.0, "p95": 3.0, "p99": 3.0, "max": 3.0, "mean": 2.5, "binWidth": 1.0,
                "bins": [0, 0, 1, 1]}}
            d.save("fieldlab.json", lab)
            after = emit.build(d.root)[0]
            for name in before:
                self.assertEqual(body(before[name]), body(after[name]), name)


if __name__ == "__main__":
    unittest.main()
