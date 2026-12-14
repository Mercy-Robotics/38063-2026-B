import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import common  # noqa: E402
import emit  # noqa: E402
import manifest  # noqa: E402


class ManifestTest(unittest.TestCase):
    def test_no_duplicate_keys(self):
        keys = [r["key"] for r in manifest.RECORDS]
        self.assertEqual(len(keys), len(set(keys)))

    def test_every_record_has_unit_status_and_a_known_class(self):
        for r in manifest.RECORDS:
            self.assertIn(r["unit"], emit.UNITS, r["key"])
            if r["status"] is None:
                # derived, carried, and cad_call records take their status from their inputs or sources
                self.assertIn(r["kind"], ("derived", "carried", "cad_call"), r["key"])
            else:
                self.assertIn(r["status"], common.STATUS_ORDER, r["key"])
            if r["java"]:
                self.assertIn(r["java"].split(".")[0], manifest.CLASSES, r["key"])

    def test_no_stale_keys(self):
        stale = common.load_json(os.path.join(common.HERE, "stale.json"))
        for r in manifest.RECORDS:
            for prefix in stale["stale_value_prefixes"]:
                self.assertFalse(r["key"].split(".")[-1].startswith(prefix), r["key"])
            if r["kind"] == "json":
                self.assertFalse(any(s["file"] == r["src"][0] for s in stale["stale"]), r["key"])

    def test_carried_file_holds_exactly_the_carried_records(self):
        carried = common.load_json(os.path.join(common.DATA, "carried.json"))
        want = {r["key"] for r in manifest.RECORDS if r["kind"] == "carried"}
        self.assertEqual(want, set(carried["values"]))

    def test_decision_records_have_decisions(self):
        dec = common.load_json(os.path.join(common.DATA, "decisions.json"))["decisions"]
        for r in manifest.RECORDS:
            if r["kind"] == "decision":
                self.assertIn(r["key"], dec[r["src"][0]]["values"])

    def test_frames_match_classes(self):
        axis = [-100.0, 0.0]
        for r in manifest.RECORDS:
            if not r["java"]:
                continue
            value = [0.0] * len(r["shape"]) if r["shape"] else 0.0
            if r["unit"] in ("text", "enum", "variant"):
                value = "x"
            if r["unit"] == "bool":
                value = True
            emit.java_fields(r, {"value": value}, axis)

    def test_the_shovel_is_flower_only(self):
        rec = [r for r in manifest.RECORDS if r["key"] == "shovel.flowerOnly"]
        self.assertEqual(len(rec), 1)
        self.assertEqual(rec[0]["kind"], "decision")
        dec = common.load_json(os.path.join(common.DATA, "decisions.json"))["decisions"]
        self.assertIs(dec["shovel-v2"]["values"]["shovel.flowerOnly"][0], True)


if __name__ == "__main__":
    unittest.main()
