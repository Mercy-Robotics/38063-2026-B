import os
import tempfile
import unittest

import sim_shards
import test_summary

XML = """<testsuite><testcase classname="a.BTest" name="ok"/>
<testcase classname="a.BTest" name="off"><skipped/></testcase>
<testcase classname="a.BTest" name="bad"><failure message="x"/></testcase>
<system-out>noise
EHLOSS probe loops 3</system-out></testsuite>"""
SOURCE = """class BTest {
    @Ignore("first "
            + "second")
    @Test
    public void off() {}
}"""


def write(folder, name, text):
    os.makedirs(folder, exist_ok=True)
    with open(os.path.join(folder, name), "w", encoding="utf-8") as f:
        f.write(text)


class SummaryTest(unittest.TestCase):
    def test_counts_reasons_and_ehloss(self):
        with tempfile.TemporaryDirectory() as tmp:
            write(tmp, "TEST-a.BTest.xml", XML)
            write(os.path.join(tmp, "src", "a"), "BTest.java", SOURCE)
            text, ok = test_summary.summarize(tmp, os.path.join(tmp, "src"))
            self.assertTrue(ok)
            self.assertIn("total 3, failed 1, skipped 1", text)
            self.assertIn("SKIPPED a.BTest.off: first second", text)
            self.assertIn("EHLOSS probe loops 3", text)

    def test_a_failure_shows_its_message_and_own_stack_line(self):
        xml = ('<testsuite><testcase classname="a.B" name="bad"><failure message="R7 seed 3">R7 seed 3\n'
               '\tat org.junit.Assert.fail(Assert.java:89)\n\tat org.firstinspires.ftc.XTest.run(XTest.java:48)'
               '</failure></testcase><testcase classname="a.B" name="long"><error message="%s"/></testcase>'
               '</testsuite>' % ("line&#10;" * 100))
        with tempfile.TemporaryDirectory() as tmp:
            write(tmp, "TEST-a.B.xml", xml)
            text, _ = test_summary.summarize(tmp, tmp)
        self.assertIn("FAILED a.B.bad\n    R7 seed 3\n    at org.firstinspires.ftc.XTest.run(XTest.java:48)", text)
        self.assertNotIn("org.junit", text)
        self.assertEqual(40, text.count("    line"))
        self.assertIn("(cut;", text)

    def test_every_failure_shows_its_message_past_the_first_ten(self):
        case = '<testcase classname="a.B" name="t%d"><failure message="seed %d&#10;two&#10;three&#10;four"/></testcase>'
        with tempfile.TemporaryDirectory() as tmp:
            write(tmp, "TEST-a.B.xml", "<testsuite>%s</testsuite>" % "".join(case % (i, i) for i in range(12)))
            text, _ = test_summary.summarize(tmp, tmp)
        self.assertIn("FAILED a.B.t11\n    seed 11\n    two\n    three\n    ... (cut;", text)
        self.assertEqual(10, text.count("    four"))

    def test_missing_empty_or_broken_xml_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertFalse(test_summary.summarize(tmp, tmp)[1])
            for text in ("", "<testsuite>", "<testsuite/>"):
                write(tmp, "TEST-x.xml", text)
                self.assertFalse(test_summary.summarize(tmp, tmp)[1], text)


class ShardTest(unittest.TestCase):
    def test_every_shard_has_classes_and_each_class_is_in_one(self):
        found = sim_shards.classes()
        by_shard = [sim_shards.shard_of(c) for c in found]
        self.assertEqual(set(by_shard), set(sim_shards.SHARDS) | {sim_shards.REST})
        for name, pattern in sim_shards.SHARDS.items():
            matching = [c for c in found if sim_shards.shard_of(c) == name]
            self.assertTrue(matching, pattern)


if __name__ == "__main__":
    unittest.main()
