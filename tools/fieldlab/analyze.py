"""Turn FieldLab card files into a data/fieldlab.json section (M2-PLAN.md 5.2, G22; FIELDLAB-RUNBOOK.md 7).
Standard library only.

    python tools/fieldlab/analyze.py --card FL-01 --runs fieldlab-runs/<date>/cards --date <date> --by <initials> \\
        --field <label> [--runs <another folder>] [--data data/fieldlab.json] [--dry-run]

Finds JDK 17 (JAVA_HOME, else javac on the PATH), compiles shared/fieldmath/src/main/java into build/fieldlab-analyze/
with javac, runs org.firstinspires.ftc.shared.fieldmath.analyze.FieldLabAnalyze with the same arguments, then checks
the result with tools/qbdata/schema.py (validate_fieldlab). --dry-run prints the section and writes nothing (the
would-be file is checked from a temporary copy). Exit 0 on success, 1 on any error or schema problem.
"""

import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
SRC = os.path.join(REPO, "shared", "fieldmath", "src", "main", "java")
OUT = os.path.join(REPO, "build", "fieldlab-analyze")
MAIN = "org.firstinspires.ftc.shared.fieldmath.analyze.FieldLabAnalyze"
JDK_MAJOR = 17

sys.path.insert(0, os.path.join(REPO, "tools", "qbdata"))

import schema  # noqa: E402


def _exe(folder, name):
    for candidate in (name + ".exe", name):
        path = os.path.join(folder, candidate)
        if os.path.isfile(path):
            return path
    return None


def java_major(java):
    """The major version `java -version` reports (17 for "17.0.x"), or None."""
    try:
        proc = subprocess.run([java, "-version"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
    except (OSError, subprocess.SubprocessError):
        return None
    m = re.search(r'version "(\d+)(?:\.(\d+))?', proc.stdout.decode("utf-8", "replace"))
    if not m:
        return None
    major = int(m.group(1))
    return int(m.group(2)) if major == 1 and m.group(2) else major


def find_jdk(env=None):
    """(javac, java) of a JDK 17 from JAVA_HOME, else from the PATH; None when there is none."""
    env = os.environ if env is None else env
    homes = []
    if env.get("JAVA_HOME"):
        homes.append(os.path.join(env["JAVA_HOME"], "bin"))
    javac_on_path = shutil.which("javac")
    if javac_on_path:
        homes.append(os.path.dirname(os.path.realpath(javac_on_path)))
    for bin_dir in homes:
        javac, java = _exe(bin_dir, "javac"), _exe(bin_dir, "java")
        if javac and java and java_major(java) == JDK_MAJOR:
            return javac, java
    return None


def sources():
    out = []
    for root, _, files in os.walk(SRC):
        out += [os.path.join(root, f) for f in files if f.endswith(".java")]
    return sorted(out)


def compile_analyzer(javac, out=OUT):
    """javac shared/fieldmath/src/main/java into <out>/classes (Java 8 language level, as the APK)."""
    classes = os.path.join(out, "classes")
    if os.path.isdir(classes):
        shutil.rmtree(classes)
    os.makedirs(classes)
    listing = os.path.join(out, "sources.txt")
    with open(listing, "w", encoding="utf-8", newline="\n") as f:
        for s in sources():
            f.write('"%s"\n' % s.replace("\\", "/"))
    proc = subprocess.run([javac, "-encoding", "UTF-8", "--release", "8", "-nowarn", "-Xlint:-options", "-d", classes,
                           "@" + listing], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if proc.returncode != 0:
        raise RuntimeError("javac failed:\n" + proc.stdout.decode("utf-8", "replace"))
    return classes


def _value(args, flag):
    for i, a in enumerate(args):
        if a == flag and i + 1 < len(args):
            return args[i + 1]
    return None


def check_file(path):
    """schema.py's fieldlab check on a file: a list of problems (empty when clean)."""
    with open(path, "r", encoding="utf-8") as f:
        doc = json.load(f)
    errors = []
    schema.validate_fieldlab(doc, errors)
    return errors


def main(argv=None, out=None):
    args = list(sys.argv[1:] if argv is None else argv)
    out = out or sys.stdout
    if not args or args[0] in ("-h", "--help"):
        out.write(__doc__)
        return 0 if args else 1
    jdk = find_jdk()
    if jdk is None:
        out.write("error: no JDK %d found (set JAVA_HOME, as in FIELDLAB-RUNBOOK.md 1)\n" % JDK_MAJOR)
        return 1
    javac, java = jdk
    try:
        classes = compile_analyzer(javac)
    except RuntimeError as exc:
        out.write("error: %s\n" % exc)
        return 1
    if _value(args, "--data") is None:
        args += ["--data", os.path.join(REPO, "data", "fieldlab.json")]
    data = _value(args, "--data")
    dry = "--dry-run" in args
    tmp = None
    if dry:
        tmp = tempfile.mkdtemp(prefix="fieldlab-preview-")
        args += ["--preview", os.path.join(tmp, "fieldlab.json")]
    try:
        proc = subprocess.run([java, "-cp", classes, MAIN] + args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        out.write(proc.stdout.decode("utf-8", "replace").replace("\r\n", "\n"))
        if proc.returncode != 0:
            return 1
        checked = os.path.join(tmp, "fieldlab.json") if dry else data
        errors = check_file(checked)
        for e in errors:
            out.write("schema: %s\n" % e)
        if errors:
            if not dry:
                out.write("schema problems in %s: fix the card files or ask the coding session\n" % data)
            return 1
        out.write("schema: ok (%s)\n" % ("the would-be file" if dry else data))
        return 0
    finally:
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
