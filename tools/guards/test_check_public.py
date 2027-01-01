"""check_public.py catches each pattern. Fixtures are built by concatenation so no address or path sits in the repo."""

import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import check_public as cp  # noqa: E402

AT = "@"
USERS = "Us" + "ers"


class PathTest(unittest.TestCase):
    def test_field_cad_paths_names_and_meshes(self):
        self.assertTrue(cp.check_path("cad/vendor/andymark/part.json", 10, False))
        self.assertTrue(cp.check_path("proposal/h/field/field_official.json", 10, False))
        self.assertTrue(cp.check_path("render/field_model.json", 10, False))
        self.assertTrue(cp.check_path("sim/flower_model.json", 10, False))
        self.assertTrue(cp.check_path("sim/wall_rays.json", 10, False))
        for ext in ("step", "STP", "stl", "obj", "3mf", "gltf"):
            self.assertTrue(cp.check_path("x/part." + ext, 10, False), ext)
        self.assertEqual(cp.check_path("QueenBee/TeamCode/src/main/java/A.java", 10, False), [])

    def test_the_robot_model_waits_for_approval_and_freeze(self):
        p = "QueenBee/TeamCode/src/main/assets/kinetic/robot/queen_bee.glb"
        self.assertTrue(cp.check_path(p, 10, False))
        self.assertEqual(cp.check_path(p, 10, True), [])
        self.assertTrue(cp.check_path(p, 30 * 1024 * 1024, True))
        self.assertTrue(cp.check_path("docs/other.glb", 10, True))

    def test_large_files(self):
        self.assertTrue(cp.check_path("logs/run.csv", 6 * 1024 * 1024, False))
        self.assertEqual(cp.check_path("logs/run.csv", 4 * 1024 * 1024, False), [])


class TextTest(unittest.TestCase):
    def test_an_email_address(self):
        line = "contact: someone" + AT + "example" + ".com"
        self.assertEqual(cp.check_text("README.md", line), [(1, "email address")])

    def test_noreply_only_in_workflow_files(self):
        line = "email: 123+bot" + AT + "users.noreply.github" + ".com"
        self.assertEqual(cp.check_text(".github/workflows/ci.yml", line), [])
        self.assertTrue(cp.check_text("README.md", line))

    def test_annotations_and_packages_are_not_emails(self):
        self.assertEqual(cp.check_text("A.java", "@Test\n@Deprecated(\"x\")\n'@types/node'"), [])

    def test_local_user_paths(self):
        for p in ("C:\\" + USERS + "\\someone\\x", "c:/" + USERS + "/someone/x", "/" + USERS + "/someone/x",
                  "/ho" + "me/someone/x"):
            self.assertEqual(cp.check_text("notes.md", "path " + p), [(1, "local user path")], p)

    def test_the_pattern_table_itself_passes(self):
        # The design's pattern table names the folders without a user name after them.
        table = "| A local user path | `C:\\" + USERS + "\\`, `C:/" + USERS + "/`, `/" + USERS + "/<name>`, `/ho" \
                + "me/<name>` |"
        self.assertEqual(cp.check_text("docs/design/TEST-PLAN.md", table), [])

    def test_kinetic_requests_must_not_name_the_team(self):
        text = "# Requests\n\nOur team 38063 asks.\n\n## Gaps\n\n### G1. Thing\n\nThe Queen" + " Bee robot needs it.\n"
        found = cp.check_text(cp.KINETIC_REQUESTS, text)
        self.assertEqual(found, [(9, "Kinetic request names the team or the robot")])
        self.assertEqual(cp.check_text("docs/other.md", text), [])


class FieldJsonTest(unittest.TestCase):
    def doc(self, values):
        return json.dumps({"schema": 1, "values": values})

    def test_inside_the_limits(self):
        self.assertEqual(cp.check_field_json(self.doc({"a": {"value": [1.0, 2.0]}, "b": {"value": 3.0}})), [])

    def test_too_many_numbers(self):
        values = {"k%d" % i: {"value": [1.0] * 8} for i in range(20)}
        self.assertTrue(cp.check_field_json(self.doc(values)))

    def test_long_or_nested_arrays(self):
        self.assertTrue(cp.check_field_json(self.doc({"a": {"value": [1.0] * 9}})))
        self.assertTrue(cp.check_field_json(self.doc({"a": {"value": [[1.0, 2.0], [3.0, 4.0]]}})))


class FieldNumberTest(unittest.TestCase):
    """The field-number check against a temporary fake inventory. Every number here is synthetic, not a field value."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.inv = os.path.join(self.tmp, "inventory")
        os.makedirs(self.inv)
        with open(os.path.join(self.inv, cp.INVENTORY_FILES[0]), "w", encoding="utf-8") as f:
            f.write("| part | 9876.543 mm | 12.3456 in | 43.950 in | 1.5 short | 7.25 mm proud |\n"
                    "| arm | 613.7 mm | rod | 123.6 in | plate | 400.1 mm |\n"
                    "corner = (x_mm + 5123.4) / 25.4\n")
        with open(os.path.join(self.inv, cp.INVENTORY_FILES[2]), "w", encoding="utf-8") as f:
            json.dump({"elements": {"a": 4321.987, "n": 7}, "solids": [7777.123], "shovel_3d": {"b": 1234.5678}}, f)
        self.forms = cp.load_inventory(self.inv)

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def found(self, text, path="x.java"):
        return cp.check_field_numbers(text, self.forms, path)

    def test_no_inventory_skips(self):
        self.assertIsNone(cp.load_inventory(None))
        self.assertIsNone(cp.load_inventory(os.path.join(self.tmp, "missing")))
        os.makedirs(os.path.join(self.tmp, "repo"))
        with open(os.path.join(self.tmp, "repo", "a.md"), "w", encoding="utf-8") as f:
            f.write("size 9876.543\n")
        self.assertEqual(cp.scan(os.path.join(self.tmp, "repo"), ["a.md"]), [])

    def test_every_form_is_caught(self):
        # Rounded copies count too: a number matches at its own precision.
        for text in ("size = 9876.543;", "x 388.84 in", "9.876543 m", "-9876.54", "9876.5", "313.578 mm", "4321.987"):
            self.assertEqual(len(self.found(text)), 1, text)

    def test_short_numbers_and_other_precisions_pass(self):
        for text in ("9876.6", "1.5", "4322.01", "7 parts", "9876.5431"):
            self.assertEqual(self.found(text), [], text)

    def test_the_official_size_files_alone_may_hold_field_numbers(self):
        repo = os.path.join(self.tmp, "repo")
        paths = ["data/field.json", "QueenBee/TeamCode/src/main/java/a/config/generated/FieldConfig.java", "x.java"]
        for p in paths:
            os.makedirs(os.path.dirname(os.path.join(repo, p)), exist_ok=True)
            with open(os.path.join(repo, p), "w", encoding="utf-8") as f:
                f.write('{"values": {}, "x": 9876.543}\n')
        out = cp.scan(repo, paths, self.forms)
        self.assertEqual([line.split(":")[0] for line in out], ["x.java"])

    def test_skipped_inventory_sections(self):
        self.assertEqual(self.found("7777.123 and 1234.5678"), [])

    def test_manual_values_pass(self):
        self.assertEqual(self.found("pivot 43.95 in, 1116.33 mm, 1.11633 m"), [])

    def test_line_numbers_and_one_finding_per_line(self):
        self.assertEqual([n for n, _ in self.found("a\n9876.543 9876.543\nb\n4321.987")], [2, 4])

    def test_glued_and_thousands_separated_numbers(self):
        for text in ("x_9876.543", "v9876.54", "9,876.543 mm", "-9,876.5"):
            self.assertEqual(len(self.found(text)), 1, text)
        self.assertEqual(self.found("a,9,876.5", "log.csv"), [])

    def test_corner_frame_forms(self):
        # The synthetic inventory's half size is 5123.4; 4321.987 sits at 5123.4 +/- 4321.987, 2 x 5123.4 - 4321.987.
        for text in ("9445.387", "801.413", "5924.813", "2160.9935", "371.866 in", "9.44539 m"):
            self.assertEqual(len(self.found(text)), 1, text)
        self.assertEqual(len(self.found("x 31.55 in")), 1)  # 801.413 mm in inches, 4 digits with a unit
        self.assertEqual(self.found("x 31.55 parts"), [])

    def test_the_field_size_as_an_integer_or_three_digits(self):
        for text in ("5123", "size 10247 mm", "a 403 in field", "202 inch", "5.12 m", "10.247 m"):
            self.assertEqual(len(self.found(text)), 1, text)
        for text in ("403 parts", "L403", "2026", "4206"):
            self.assertEqual(self.found(text), [], text)

    def test_centimeters_and_feet_when_written(self):
        for text in ("987.65 cm", "32.403 ft", "31.36 cm", "1.029 ft"):
            self.assertEqual(len(self.found(text)), 1, text)
        for text in ("987.65 parts", "32.403 s"):
            self.assertEqual(self.found(text), [], text)

    def test_integers_with_a_length_unit(self):
        # 4 or more digits, to the nearest unit, in every form (9445 is the corner frame of 4321.987).
        for text in ("9877 mm", "size 9445 mm", "4322mm"):
            self.assertEqual(len(self.found(text)), 1, text)
        # "in" or a quote after a 4-digit integer is too often a preposition or a quote.
        for text in ("9877 parts", "team 9877 in 2026", "9877\" said", "9876 mm"):
            self.assertEqual(self.found(text), [], text)

    def test_three_digit_integers_with_a_unit(self):
        # Named dimensions that are not whole numbers, rounded to the nearest unit: 613.7 mm, 123.6 in, 9876.543 mm.
        for text in ("arm 614 mm", "614mm", "rod 124 in.", "rod 124 in)", "988 cm", "x = 124 in"):
            self.assertEqual(len(self.found(text)), 1, text)
        # No unit, a preposition, another unit, and a round named dimension (400.1 mm) pass.
        for text in ("614", "614 parts", "614 in 2026", "124 in FTC", "124 in the", "614 ms", "400 mm", "615 mm"):
            self.assertEqual(self.found(text), [], text)

    def test_scientific_notation(self):
        for text in ("9.876543e3", "x = 9.876543E+03;", "-9.87654e3 mm", "4.321987e3"):
            self.assertEqual(len(self.found(text)), 1, text)
        # Other precisions, hex digests, and version strings pass.
        for text in ("9.8766e3", "commit ab9876543e3f", "v1.2e3x", "1e-05"):
            self.assertEqual(self.found(text), [], text)

    def test_three_digit_roundings_of_named_dimensions(self):
        # The Markdown file's named dimensions (unit-aware) and their corner-frame forms, in mm, cm, or in.
        for text in ("12.3 in", "7.25 mm", "0.725 cm", "0.285 in"):
            self.assertEqual(len(self.found(text)), 1, text)
        for text in ("12.3 parts", "12.3 m", "7.25", "7.25 in"):
            self.assertEqual(self.found(text), [], text)

    def test_allowed_numbers_are_scoped_to_their_file_and_context(self):
        saved = dict(cp.ALLOWED_IN_CONTEXT)
        try:
            cp.ALLOWED_IN_CONTEXT[cp.number_hash("9876.543")] = [(("a.md",), r"robot arm", "a synthetic robot number")]
            self.assertEqual(self.found("robot arm 9876.543", "a.md"), [])
            self.assertEqual(self.found('"robot arm": {\n "value": 9876.543', "a.md"), [])
            self.assertEqual(len(self.found("field 9876.543", "a.md")), 1)
            self.assertEqual(len(self.found("robot arm 9876.543", "b.md")), 1)
            self.assertEqual(len(self.found("robot arm 9876.54", "a.md")), 1)  # another token, another hash
        finally:
            cp.ALLOWED_IN_CONTEXT.clear()
            cp.ALLOWED_IN_CONTEXT.update(saved)

    def test_pinned_kinetic_warns(self):
        repo = os.path.join(self.tmp, "repo")
        kin = "QueenBee/TeamCode/src/main/java/com/kinetic/A.java"
        for rel in ("a.md", kin):
            os.makedirs(os.path.dirname(os.path.join(repo, rel)), exist_ok=True)
            with open(os.path.join(repo, rel), "w", encoding="utf-8") as f:
                f.write("double S = 9876.543;\n")
        warnings = []
        out = cp.scan(repo, ["a.md", kin], self.forms, warnings)
        self.assertEqual(len(out), 1)
        self.assertTrue(out[0].startswith("a.md:1: number 9876.543"))
        self.assertEqual(len(warnings), 1)
        self.assertTrue(warnings[0].startswith(kin + ":1:"))
        self.assertIn("a Kinetic upstream item", warnings[0])

    def write(self, repo, rel, text):
        os.makedirs(os.path.dirname(os.path.join(repo, rel)), exist_ok=True)
        with open(os.path.join(repo, rel), "w", encoding="utf-8", newline="\n") as f:
            f.write(text)

    def test_fieldlab_kinetic_copy_is_skipped_while_byte_equal(self):
        # FieldLab's copy is checked through its QueenBee twin, so the one warning is not doubled.
        repo = os.path.join(self.tmp, "repo")
        kin = "QueenBee/TeamCode/src/main/java/com/kinetic/auto/A.java"
        lab = "FieldLab/TeamCode/src/main/java/com/kinetic/auto/A.java"
        self.assertEqual(cp.kinetic_twin(lab), kin)
        self.assertIsNone(cp.kinetic_twin(kin))
        self.assertIsNone(cp.kinetic_twin("FieldLab/TeamCode/src/main/java/org/firstinspires/ftc/fieldlab/A.java"))
        for rel in (kin, lab):
            self.write(repo, rel, "double S = 9876.543;\n")
        warnings = []
        self.assertEqual(cp.scan(repo, [kin, lab], self.forms, warnings), [])
        self.assertEqual(len(warnings), 1)
        self.assertTrue(warnings[0].startswith(kin + ":1:"))

    def test_fieldlab_kinetic_copy_that_differs_is_warned_never_failed(self):
        repo = os.path.join(self.tmp, "repo")
        kin = "QueenBee/TeamCode/src/main/java/com/kinetic/B.java"
        lab = "FieldLab/TeamCode/src/main/java/com/kinetic/B.java"
        self.write(repo, kin, "double S = 1.0;\n")
        self.write(repo, lab, "double S = 9876.543;\n")
        warnings = []
        self.assertEqual(cp.scan(repo, [kin, lab], self.forms, warnings), [])
        self.assertEqual(len(warnings), 2)
        self.assertIn("FieldLab Kinetic copy differs from " + kin, warnings[0])
        self.assertTrue(warnings[1].startswith(lab + ":1: number 9876.543"))
        # A FieldLab file with no QueenBee twin is warned too, and the address and path checks still fail it.
        orphan = "FieldLab/TeamCode/src/main/java/com/kinetic/C.java"
        self.write(repo, orphan, "// someone" + AT + "example" + ".com\n")
        warnings = []
        out = cp.scan(repo, [orphan], None, warnings)
        self.assertEqual(out, [orphan + ":1: email address"])
        self.assertEqual(len(warnings), 1)
        self.assertIn("differs from", warnings[0])

    def test_other_fieldlab_files_are_checked_like_any_file(self):
        repo = os.path.join(self.tmp, "repo")
        lab = "FieldLab/TeamCode/src/main/java/org/firstinspires/ftc/fieldlab/D.java"
        self.write(repo, lab, "double S = 9876.543;\n")
        warnings = []
        out = cp.scan(repo, [lab], self.forms, warnings)
        self.assertEqual(len(out), 1)
        self.assertTrue(out[0].startswith(lab + ":1: number 9876.543"))
        self.assertEqual(warnings, [])


class AllowlistTest(unittest.TestCase):
    """The allowlists publish no inventory numbers: manual values are the manual's, the rest are hashed."""

    def test_the_manual_table_holds_every_value_field_json_cites(self):
        with open(os.path.join(cp.REPO, "data", "field.json"), "r", encoding="utf-8") as f:
            values = json.load(f)["values"]
        number = re.compile(r"(?<!\+/- )(?<![\d.])(\d+(?:\.\d+)?)(?=(?:\s*x\s*\d+(?:\.\d+)?)*"
                            r"(?:\s*\+/-\s*[\d.]+)?\s*in\b)")
        cited = set(float(m.group(1)) for rec in values.values() for m in number.finditer(rec["source"]))
        self.assertTrue(cited)
        self.assertEqual(sorted(cited - set(cp.MANUAL_VALUES_IN)), [])

    def test_allowed_entries_are_hashed_and_say_what_the_number_is(self):
        for key, entries in cp.ALLOWED_IN_CONTEXT.items():
            self.assertRegex(key, r"^[0-9a-f]{16}$")
            for paths, context, why in entries:
                self.assertTrue(paths and why, key)
                re.compile(context)
                self.assertNotRegex(why.lower(), r"inventory|\bcad\b", key)
        for why in cp.MANUAL_VALUES_IN.values():
            self.assertNotRegex(why.lower(), r"inventory|\bcad\b")

    def test_hash_cli(self):
        self.assertEqual(cp.number_hash("12.5"), cp.number_hash("12.5"))
        self.assertNotEqual(cp.number_hash("12.5"), cp.number_hash("12.50"))


class StagedCopyTest(unittest.TestCase):
    """A number staged and then removed only from the working copy is still caught (it would be committed)."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def git(self, *args):
        subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t" + AT + "example.invalid"] + list(args),
                       cwd=self.tmp, check=True, capture_output=True)

    def test_the_staged_copy_is_scanned(self):
        self.git("init", "-q")
        path = os.path.join(self.tmp, "a.md")
        with open(path, "w", encoding="utf-8") as f:
            f.write("ok\n")
        self.git("add", "a.md")
        self.git("commit", "-q", "-m", "x")
        with open(path, "w", encoding="utf-8") as f:
            f.write("contact someone" + AT + "example" + ".com\n")
        self.git("add", "a.md")
        with open(path, "w", encoding="utf-8") as f:
            f.write("ok\n")
        staged = cp.staged_differs(self.tmp)
        self.assertEqual(staged, {"a.md"})
        self.assertEqual(cp.scan(self.tmp, ["a.md"]), [])
        self.assertEqual(cp.scan(self.tmp, ["a.md"], staged=staged), ["a.md:1: email address (staged copy)"])


class CommitScanTest(unittest.TestCase):
    """--commits scans each commit as it holds a file: content removed by a later commit is still caught."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def git(self, *args):
        return subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t" + AT + "example.invalid"] + list(args),
                               cwd=self.tmp, check=True, capture_output=True).stdout.decode("utf-8").strip()

    def commit(self, text):
        with open(os.path.join(self.tmp, "a.md"), "w", encoding="utf-8") as f:
            f.write(text)
        self.git("add", "a.md")
        self.git("commit", "-q", "-m", "x")
        return self.git("rev-parse", "HEAD")

    def test_an_earlier_commit_is_caught(self):
        self.git("init", "-q")
        base = self.commit("ok\n")
        bad = self.commit("contact someone" + AT + "example" + ".com\n")
        self.commit("ok again\n")
        self.assertEqual(cp.scan(self.tmp, ["a.md"]), [])
        found, count = cp.scan_commits(self.tmp, [base + "..HEAD"])
        self.assertEqual(count, 2)
        self.assertEqual(found, [bad[:7] + " a.md:1: email address"])
        self.assertEqual(cp.scan_commits(self.tmp, ["HEAD", "--not", "HEAD"]), ([], 0))

    def test_a_committed_fieldlab_kinetic_copy_is_compared_with_the_commits_twin(self):
        self.git("init", "-q")
        kin = "QueenBee/TeamCode/src/main/java/com/kinetic/A.java"
        lab = "FieldLab/TeamCode/src/main/java/com/kinetic/A.java"
        for rel, text in ((kin, "a\n"), (lab, "a\n")):
            os.makedirs(os.path.dirname(os.path.join(self.tmp, rel)), exist_ok=True)
            with open(os.path.join(self.tmp, rel), "w", encoding="utf-8", newline="\n") as f:
                f.write(text)
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "x")
        warnings = []
        self.assertEqual(cp.scan_commits(self.tmp, ["HEAD"], None, warnings), ([], 1))
        self.assertEqual(warnings, [])
        with open(os.path.join(self.tmp, lab), "w", encoding="utf-8", newline="\n") as f:
            f.write("b\n")
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "y")
        warnings = []
        found, count = cp.scan_commits(self.tmp, ["HEAD~1..HEAD"], None, warnings)
        self.assertEqual((found, count), ([], 1))
        self.assertEqual(len(warnings), 1)
        self.assertIn(lab + ": FieldLab Kinetic copy differs", warnings[0])


if __name__ == "__main__":
    unittest.main()
