"""Prints a short summary of Gradle's JUnit XML: counts, skipped tests with their reasons, and the EHLOSS and KEY
lines that tests print.

    python tools/ci/test_summary.py RESULTS_DIR TEST_SOURCE_DIR

Exit 1 if there is no XML file, or one is empty or unparsable. Appends to $GITHUB_STEP_SUMMARY when set.
"""

import glob
import os
import re
import sys
import xml.etree.ElementTree as ET

STRING = r'"(?:\\.|[^"\\])*"'
# @Ignore("a" + "b"), any further annotations, then the method or class it is on.
IGNORE = re.compile(r"@Ignore\b(?:\s*\(\s*(%s(?:\s*\+\s*%s)*)\s*\))?(?:\s*@\w+(?:\([^)]*\))?)*"
                    r"\s*(?:(?:public|static|final)\s+)*(?:void\s+(\w+)|class\s+(\w+))" % (STRING, STRING))
NO_REASON = "reason not in the report"


def source_reason(src_dir, classname, test):
    """The @Ignore text on the test method, else on its class."""
    path = os.path.join(src_dir, *classname.split("$")[0].split(".")) + ".java"
    if not os.path.isfile(path):
        return NO_REASON
    with open(path, encoding="utf-8") as f:
        found = {m.group(2) or m.group(3): m.group(1) for m in IGNORE.finditer(f.read())}
    text = found.get(test.split("[")[0]) or found.get(re.split(r"[.$]", classname)[-1])
    if not text:
        return NO_REASON
    return "".join(s[1:-1] for s in re.findall(STRING, text)).replace('\\"', '"')


def failure_detail(node):
    """The assertion message (cut short) and the first stack line in the team's code, indented."""
    lines = (node.get("message") or "").strip().splitlines()
    shown = [x[:400] for x in lines[:40]]
    if shown != lines:
        shown.append("... (cut; the full text is in the test XML artifact)")
    stack = (s.strip() for s in (node.text or "").splitlines())
    shown.append(next((s for s in stack if s.startswith("at org.firstinspires.")), "(no stack line in team code)"))
    return ["    " + x for x in shown]


def summarize(results_dir, src_dir):
    """(text, ok)."""
    total, failed, skipped, ehloss, bad = 0, [], [], [], []
    files = sorted(glob.glob(os.path.join(results_dir, "*.xml")))
    for path in files:
        try:
            root = ET.parse(path).getroot()
        except (ET.ParseError, OSError):
            bad.append(os.path.basename(path))
            continue
        cases = list(root.iter("testcase"))
        if not cases:
            bad.append(os.path.basename(path))
        total += len(cases)
        for case in cases:
            classname, name = case.get("classname", ""), case.get("name", "")
            label = "%s.%s" % (classname, name)
            node = case.find("failure")
            if node is None:
                node = case.find("error")
            if node is not None:
                failed.append((label, node))
            skip = case.find("skipped")
            if skip is not None:
                reason = skip.get("message") or (skip.text or "").strip() or source_reason(src_dir, classname, name)
                skipped.append("%s: %s" % (label, reason))
        for out in root.iter("system-out"):
            ehloss += [line.strip() for line in (out.text or "").splitlines() if "EHLOSS" in line or line.startswith("KEY ")]
    lines = ["total %d, failed %d, skipped %d" % (total, len(failed), len(skipped))]
    for i, (label, node) in enumerate(failed):
        lines.append("FAILED " + label)
        if i < 10:  # the rest by name only, so a broken build does not flood the log
            lines += failure_detail(node)
    lines += ["SKIPPED " + x for x in skipped] + ehloss
    lines += ["BAD XML (empty or unparsable) " + x for x in bad]
    if not files:
        lines.append("NO XML FILES in " + results_dir)
    return "\n".join(lines), bool(files) and not bad


def main(argv):
    text, ok = summarize(argv[1], argv[2])
    print(text)
    step = os.environ.get("GITHUB_STEP_SUMMARY")
    if step:
        with open(step, "a", encoding="utf-8") as f:
            f.write("### %s\n\n```\n%s\n```\n" % (argv[1], text))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
