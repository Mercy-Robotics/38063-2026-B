"""extract.py: the allowlist and blocklist, the stale list (C3), witnesses (C4), and, when the CAD tree is present on
this machine, a full snapshot read that must equal the committed data/queen-bee.json."""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import common  # noqa: E402
import extract  # noqa: E402


class StubSources:
    def __init__(self, texts):
        self.texts = texts

    def text(self, path):
        return self.texts[path]


class PathRulesTest(unittest.TestCase):
    def code(self, path):
        try:
            extract.check_path(path)
        except extract.ExtractError as exc:
            return exc.code
        return 0

    def test_snapshots_are_allowed(self):
        self.assertEqual(self.code("cad/test/layout/clashes.json"), 0)
        self.assertEqual(self.code("cad/test/layout/wiring/queen_bee_wiring_parts.json"), 0)
        self.assertEqual(self.code("review/design-review-2026-12/DESIGN-REVIEW.md"), 0)
        self.assertEqual(self.code("cad/layout_plan.json"), 0)

    def test_field_cad_and_models_are_blocklisted(self):
        for p in ("cad/vendor/andymark/field.step", "proposal/h/field/field_official.json",
                  "render/field_model.json", "cad/test/layout/robot.glb", "x/y.STL"):
            self.assertEqual(self.code(p), 2, p)

    def test_cad_modules_are_not_read_in_m0(self):
        self.assertEqual(self.code("cad/assemblies/turret.py"), 2)

    def test_dot_dot_and_absolute_paths_are_refused(self):
        #: fnmatch's * matches '/' and '..', so a walk out of the allowlist must be refused first.
        for path in ("cad/test/layout/../../proposal/h/field/field_official.json", "/etc/a.json", "C:/a.json",
                     "cad/test/layout/x/../../../render/field_model.json"):
            with self.assertRaises(extract.ExtractError) as cm:
                extract.check_path(path)
            self.assertEqual(cm.exception.code, 2)

    def test_an_exact_blocklisted_file_is_refused_by_name_anywhere(self):
        with self.assertRaises(extract.ExtractError):
            extract.check_path("cad/test/layout/x/field_official.json")

    def test_anything_else_is_refused(self):
        self.assertEqual(self.code("concepts/concept-H.json"), 2)
        self.assertEqual(self.code("cad/assemblies_backup/turret.py"), 2)


class WitnessTest(unittest.TestCase):
    def test_a_missing_witness_is_reported(self):
        carried = {"values": {"a.b": {"value": 1.0, "unit": "mm", "file": "f.md", "witness": "AX = 1\\.0"},
                              "c.d": {"value": 2.0, "unit": "mm", "file": "f.md", "witness": "GONE"}}}
        probs = extract.check_witnesses(StubSources({"f.md": "AX = 1.0\n"}), carried)
        self.assertEqual(len(probs), 1)
        self.assertIn("c.d", probs[0])

    def test_no_witness_needs_the_verify_flag(self):
        carried = {"values": {"a.b": {"value": 1.0, "unit": "mm"}}}
        self.assertEqual(len(extract.check_witnesses(StubSources({}), carried)), 1)
        carried["values"]["a.b"]["flags"] = ["verify"]
        self.assertEqual(extract.check_witnesses(StubSources({}), carried), [])

    def test_a_carried_value_citing_a_stale_file_is_refused(self):
        stale = extract.load_stale()
        bad = stale["stale"][0]["file"]
        carried = {"values": {"x.y": {"value": 1.0, "unit": "mm", "file": bad, "witness": "1"}}}
        with self.assertRaises(extract.ExtractError) as ctx:
            extract.check_manifest_stale(stale, carried)
        self.assertEqual(ctx.exception.code, 3)


@unittest.skipIf(common.find_work_folder() is None, "the CAD snapshot is not on this machine (CI)")
class SnapshotTest(unittest.TestCase):
    def test_the_snapshot_read_equals_the_committed_data(self):
        work = common.find_work_folder()
        old = common.load_json(os.path.join(common.DATA, "queen-bee.json"))
        # Only the files outside the repo may excuse the test. With them unchanged, any difference is the extractor's.
        moved = []
        for path, info in old["inputs"]["files"].items():
            full = common.resolve(path, work)
            if not path.startswith("code/") and (not os.path.isfile(full)
                                                 or common.sha256_text_file(full) != info["sha256"]):
                moved.append(path)
        if moved:
            self.skipTest("CAD outside the repo is newer than or missing from the snapshot (run extract.py): "
                          + ", ".join(sorted(moved)))
        doc, _ = extract.build(work)
        self.assertEqual(extract.diff_docs(old, doc), [])
        for f in doc["inputs"]["files"]:
            self.assertFalse(f.startswith("cad/assemblies"), f)


if __name__ == "__main__":
    unittest.main()
