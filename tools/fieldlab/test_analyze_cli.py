"""tools/fieldlab/analyze.py end to end (M2-PLAN.md 1.1, 5.3): javac shared/fieldmath, run one card on its synthetic
fixture folder, and check the result with schema.py. Skipped when no JDK 17 is found."""

import io
import os
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import analyze  # noqa: E402

FIXTURES = os.path.join(analyze.REPO, "shared", "fieldmath", "src", "test", "resources", "fieldlab", "cards")
HAVE_SOURCES = os.path.isfile(os.path.join(analyze.SRC, "org", "firstinspires", "ftc", "shared", "fieldmath",
                                           "FieldLabJson.java"))
JDK = analyze.find_jdk() if HAVE_SOURCES else None


@unittest.skipUnless(JDK, "no JDK 17 (JAVA_HOME) or no shared/fieldmath sources")
class AnalyzeCliTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="fieldlab-cli-test-")
        self.data = os.path.join(self.tmp, "fieldlab.json")
        shutil.copyfile(os.path.join(analyze.REPO, "data", "fieldlab.json"), self.data)
        with open(self.data, "rb") as f:
            self.before = f.read()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def run_cli(self, *extra):
        buf = io.StringIO()
        code = analyze.main(["--card", "FL-03", "--runs", os.path.join(FIXTURES, "FL-03"), "--date", "2027-01-10",
                             "--by", "ZZ", "--field", "test", "--data", self.data] + list(extra), out=buf)
        return code, buf.getvalue()

    def test_dry_run_prints_the_section_and_writes_nothing(self):
        code, text = self.run_cli("--dry-run")
        self.assertEqual(code, 0, text)
        self.assertIn('"cpuFactor": {', text)
        self.assertIn('"hubNsPerCall"', text)
        self.assertIn("WARN K2: run spread 20% is over 10%", text)
        self.assertIn("dry run:", text)
        self.assertIn("schema: ok", text)
        with open(self.data, "rb") as f:
            self.assertEqual(f.read(), self.before)
        self.assertTrue(os.path.isdir(os.path.join(analyze.OUT, "classes")))

    def test_a_real_run_writes_a_schema_clean_section(self):
        code, text = self.run_cli()
        self.assertEqual(code, 0, text)
        self.assertIn("wrote cpuFactor", text)
        self.assertEqual(analyze.check_file(self.data), [])
        with open(self.data, "rb") as f:
            self.assertNotEqual(f.read(), self.before)

    def test_bad_initials_fail_before_anything_is_written(self):
        buf = io.StringIO()
        code = analyze.main(["--card", "FL-03", "--runs", os.path.join(FIXTURES, "FL-03"), "--date", "2027-01-10",
                             "--by", "Zz", "--field", "test", "--data", self.data], out=buf)
        self.assertEqual(code, 1)
        self.assertIn("initials", buf.getvalue())
        with open(self.data, "rb") as f:
            self.assertEqual(f.read(), self.before)


class FindJdkTest(unittest.TestCase):
    def test_no_java_home_and_no_path_gives_none(self):
        saved = os.environ.get("PATH")
        try:
            os.environ["PATH"] = ""
            self.assertIsNone(analyze.find_jdk({}))
        finally:
            if saved is not None:
                os.environ["PATH"] = saved

    def test_help_prints_the_usage(self):
        buf = io.StringIO()
        self.assertEqual(analyze.main(["--help"], out=buf), 0)
        self.assertIn("--dry-run", buf.getvalue())


if __name__ == "__main__":
    unittest.main()
