#!/usr/bin/env python3
"""Kinetic pin helper for Queen Bee (standard library only).

The Kinetic library is a pinned source copy in QueenBee/TeamCode/src/main/java/com/kinetic. Its record is
QueenBee/kinetic.pin (commit=, tree=, the VERSION line, sha256=). See docs/design/KINETIC-PLAN.md 3.

  python tools/kinetic/pin.py --write   add or replace the sha256= line from the copy on disk, and set the log
                                        header's LogMetadata.KINETIC_PIN to commit=
  python tools/kinetic/pin.py --check   recompute and compare with sha256=; inside a git checkout, also compare
                                        git rev-parse HEAD:QueenBee/TeamCode/src/main/java/com/kinetic with tree=;
                                        and check LogMetadata.KINETIC_PIN equals commit=

The digest is the one KineticManifestTest.copyMatchesPin() computes: files sorted by relative path with '/', and for
each file the UTF-8 path, then the UTF-8 content with every carriage return removed; SHA-256; 64 lowercase hex.

Exit codes: 0 equal (or written), 1 different, 2 usage or missing files.
FieldLab (M2) gets the same copy and an equal kinetic.pin; until FieldLab/ exists that step does nothing.
"""

import argparse
import hashlib
import os
import re
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PROJECT = os.path.join(REPO, "QueenBee")
COPY_REL = "TeamCode/src/main/java/com/kinetic"
COPY = os.path.join(PROJECT, *COPY_REL.split("/"))
PIN = os.path.join(PROJECT, "kinetic.pin")
FIELDLAB = os.path.join(REPO, "FieldLab")
# Every log header names the Kinetic pin it was built with (LogMetadataTest checks the constant against commit=).
LOG_METADATA = os.path.join(PROJECT, "TeamCode", "src", "main", "java", "org", "firstinspires", "ftc", "teamcode",
                            "logging", "LogMetadata.java")
PIN_CONSTANT = re.compile(r'(public static final String KINETIC_PIN = ")([0-9a-f]*)(";)')

HEX40 = re.compile(r"^[0-9a-f]{40}$")


def copy_digest(root):
    """SHA-256 over the sorted relative paths and CR-stripped contents of every file under root."""
    files = []
    for dirpath, _dirs, names in os.walk(root):
        for name in names:
            full = os.path.join(dirpath, name)
            rel = os.path.relpath(full, root).replace(os.sep, "/")
            files.append((rel, full))
    # Java sorts the relative path strings by UTF-16 code unit; for these ASCII paths that equals Python's order.
    files.sort(key=lambda item: item[0])
    md = hashlib.sha256()
    for rel, full in files:
        md.update(rel.encode("utf-8"))
        with open(full, "rb") as handle:
            text = handle.read().decode("utf-8")
        md.update(text.replace("\r", "").encode("utf-8"))
    return md.hexdigest(), len(files)


def read_pin(path):
    with open(path, "r", encoding="utf-8", newline="") as handle:
        return handle.read().replace("\r\n", "\n").split("\n")


def pin_value(lines, key):
    for line in lines:
        if line.startswith(key + "="):
            return line[len(key) + 1:].strip()
    return None


def log_pin():
    """The KINETIC_PIN constant in LogMetadata.java, or None when the file or the constant is missing."""
    if not os.path.isfile(LOG_METADATA):
        return None
    with open(LOG_METADATA, "r", encoding="utf-8", newline="") as handle:
        m = PIN_CONSTANT.search(handle.read())
    return m.group(2) if m else None


def write_log_pin(commit):
    """Sets LogMetadata.KINETIC_PIN to commit; returns True when the constant was found."""
    if commit is None or not os.path.isfile(LOG_METADATA):
        return False
    with open(LOG_METADATA, "r", encoding="utf-8", newline="") as handle:
        text = handle.read()
    new, n = PIN_CONSTANT.subn(lambda m: m.group(1) + commit + m.group(3), text, count=1)
    if n != 1:
        return False
    if new != text:
        with open(LOG_METADATA, "w", encoding="utf-8", newline="") as handle:
            handle.write(new)
    return True


def write(args):
    if not os.path.isdir(COPY) or not os.path.isfile(PIN):
        print("pin.py: missing %s or %s; run the INTEGRATION.md 2.4 copy steps first" % (COPY_REL, "kinetic.pin"))
        return 2
    digest, count = copy_digest(COPY)
    lines = [line for line in read_pin(PIN) if line and not line.startswith("sha256=")]
    lines.append("sha256=" + digest)
    with open(PIN, "w", encoding="utf-8", newline="\n") as handle:
        handle.write("\n".join(lines) + "\n")
    print("pin.py: %d files, sha256=%s written to QueenBee/kinetic.pin" % (count, digest))
    commit = pin_value(lines, "commit")
    if write_log_pin(commit):
        print("pin.py: LogMetadata.KINETIC_PIN set to %s" % commit)
    else:
        print("pin.py: LogMetadata.KINETIC_PIN not found; set it to commit= by hand")
    if os.path.isdir(FIELDLAB):
        print("pin.py: FieldLab/ exists but its copy step is not written yet (M2)")
    return 0


def git_tree():
    """The committed tree of the copy, or None outside a git checkout or before the first commit."""
    try:
        out = subprocess.run(
            ["git", "-C", REPO, "rev-parse", "HEAD:QueenBee/" + COPY_REL],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, check=False, universal_newlines=True)
    except OSError:
        return None
    value = out.stdout.strip()
    return value if out.returncode == 0 and HEX40.match(value) else None


def check(args):
    if not os.path.isdir(COPY) or not os.path.isfile(PIN):
        print("pin.py: missing %s or QueenBee/kinetic.pin" % COPY_REL)
        return 2
    lines = read_pin(PIN)
    ok = True
    for key in ("commit", "tree"):
        value = pin_value(lines, key)
        if value is None or not HEX40.match(value):
            print("pin.py: kinetic.pin %s= is missing or not 40 hex characters" % key)
            ok = False
    if not any(re.match(r'^VERSION = "[^"]+"$', line) for line in lines):
        print('pin.py: kinetic.pin has no VERSION = "..." line')
        ok = False
    expected = pin_value(lines, "sha256")
    digest, count = copy_digest(COPY)
    if expected != digest:
        print("pin.py: Kinetic copy DIFFERS from the pin: sha256 %s, kinetic.pin says %s (%d files)"
              % (digest, expected, count))
        ok = False
    else:
        print("pin.py: sha256 matches (%d files)" % count)
    tree = git_tree()
    pinned_tree = pin_value(lines, "tree")
    if tree is None:
        print("pin.py: tree check skipped (no commit holds the copy yet, or git is not available)")
    elif tree != pinned_tree:
        print("pin.py: committed tree %s differs from kinetic.pin tree=%s" % (tree, pinned_tree))
        ok = False
    else:
        print("pin.py: committed tree matches kinetic.pin")
    commit = pin_value(lines, "commit")
    logged = log_pin()
    if logged is None:
        print("pin.py: LogMetadata.KINETIC_PIN not found (log headers name the pin)")
        ok = False
    elif logged != commit:
        print("pin.py: LogMetadata.KINETIC_PIN %s differs from kinetic.pin commit=%s (run --write)" % (logged, commit))
        ok = False
    else:
        print("pin.py: log header pin matches")
    if os.path.isdir(FIELDLAB):
        fieldlab_pin = os.path.join(FIELDLAB, "kinetic.pin")
        if not os.path.isfile(fieldlab_pin) or read_pin(fieldlab_pin) != lines:
            print("pin.py: FieldLab/kinetic.pin is missing or differs from QueenBee/kinetic.pin")
            ok = False
    return 0 if ok else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description="Write or check the Kinetic pin's sha256 line.")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--write", action="store_true", help="add or replace sha256= in QueenBee/kinetic.pin")
    mode.add_argument("--check", action="store_true", help="compare the copy with kinetic.pin (CI guard)")
    args = parser.parse_args(argv)
    return write(args) if args.write else check(args)


if __name__ == "__main__":
    sys.exit(main())
