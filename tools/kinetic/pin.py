#!/usr/bin/env python3
"""Kinetic pin helper for Queen Bee (standard library only).

The Kinetic library is a pinned source copy in QueenBee/TeamCode/src/main/java/com/kinetic. Its record is
QueenBee/kinetic.pin (commit=, tree=, the VERSION line, sha256=). See docs/design/KINETIC-PLAN.md 3.

  python tools/kinetic/pin.py --write   add or replace the sha256= line from the copy on disk, and set the log
                                        header's LogMetadata.KINETIC_PIN to commit=
  python tools/kinetic/pin.py --check   recompute and compare with sha256=; inside a git checkout, also compare
                                        git rev-parse HEAD:QueenBee/TeamCode/src/main/java/com/kinetic with tree=;
                                        and check LogMetadata.KINETIC_PIN equals commit=; when FieldLab/ exists, also
                                        check FieldLab/kinetic.pin equals QueenBee/kinetic.pin and FieldLab's copy
                                        digest equals sha256=
  python tools/kinetic/pin.py --copy-fieldlab
                                        mirror the QueenBee copy into FieldLab/TeamCode/src/main/java/com/kinetic
                                        (removing only files inside that FieldLab folder that the source lacks) and
                                        write FieldLab/kinetic.pin equal to QueenBee/kinetic.pin (M2-PLAN.md 4.4)

The digest is the one KineticManifestTest.copyMatchesPin() computes: files sorted by relative path with '/', and for
each file the UTF-8 path, then the UTF-8 content with every carriage return removed; SHA-256; 64 lowercase hex.

Exit codes: 0 equal (or written), 1 different, 2 usage or missing files.
FieldLab (M2, a separate Gradle root) gets the same copy and an equal kinetic.pin through --copy-fieldlab; the re-pin
procedure (KINETIC-PLAN.md 3) runs it after --write. Until FieldLab/ exists the FieldLab steps do nothing.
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
FIELDLAB_COPY = os.path.join(FIELDLAB, *COPY_REL.split("/"))
FIELDLAB_PIN = os.path.join(FIELDLAB, "kinetic.pin")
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
        print("pin.py: FieldLab/ exists: run python tools/kinetic/pin.py --copy-fieldlab to refresh its copy and pin")
    return 0


def _files(root):
    """Relative paths ('/' separated) of every file under root."""
    out = set()
    for dirpath, _dirs, names in os.walk(root):
        for name in names:
            out.add(os.path.relpath(os.path.join(dirpath, name), root).replace(os.sep, "/"))
    return out


def copy_fieldlab(args, source=None, target=None, pin=None, target_pin=None):
    """Mirrors the QueenBee copy into FieldLab's: copies every source file byte for byte, removes only files inside the
    FieldLab copy folder that the source lacks (and folders left empty there), and writes FieldLab/kinetic.pin equal to
    QueenBee/kinetic.pin."""
    source = source or COPY
    target = target or FIELDLAB_COPY
    pin = pin or PIN
    target_pin = target_pin or FIELDLAB_PIN
    fieldlab = os.path.dirname(target_pin)
    if not os.path.isdir(source) or not os.path.isfile(pin):
        print("pin.py: missing %s or QueenBee/kinetic.pin" % COPY_REL)
        return 2
    if not os.path.isdir(fieldlab):
        print("pin.py: FieldLab/ does not exist; nothing to copy")
        return 2
    wanted = _files(source)
    have = _files(target) if os.path.isdir(target) else set()
    removed = 0
    for rel in sorted(have - wanted):
        os.remove(os.path.join(target, *rel.split("/")))
        removed += 1
    for dirpath, dirs, names in os.walk(target, topdown=False):
        if dirpath != target and not os.listdir(dirpath):
            os.rmdir(dirpath)
    written = 0
    for rel in sorted(wanted):
        src = os.path.join(source, *rel.split("/"))
        dst = os.path.join(target, *rel.split("/"))
        with open(src, "rb") as handle:
            data = handle.read()
        if os.path.isfile(dst):
            with open(dst, "rb") as handle:
                if handle.read() == data:
                    continue
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        with open(dst, "wb") as handle:
            handle.write(data)
        written += 1
    with open(pin, "rb") as handle:
        pin_bytes = handle.read()
    with open(target_pin, "wb") as handle:
        handle.write(pin_bytes)
    digest, count = copy_digest(target)
    print("pin.py: FieldLab copy refreshed (%d files, %d written, %d removed), sha256=%s; FieldLab/kinetic.pin written"
          % (count, written, removed, digest))
    return 0


def check_fieldlab(lines, fieldlab=None):
    """FieldLab's pin equals QueenBee's and its copy digest equals sha256=; True when both hold (or no FieldLab/)."""
    fieldlab = fieldlab or FIELDLAB
    if not os.path.isdir(fieldlab):
        return True
    ok = True
    fieldlab_pin = os.path.join(fieldlab, "kinetic.pin")
    if not os.path.isfile(fieldlab_pin) or read_pin(fieldlab_pin) != lines:
        print("pin.py: FieldLab/kinetic.pin is missing or differs from QueenBee/kinetic.pin (run --copy-fieldlab)")
        ok = False
    copy = os.path.join(fieldlab, *COPY_REL.split("/"))
    expected = pin_value(lines, "sha256")
    if not os.path.isdir(copy):
        print("pin.py: FieldLab/%s is missing (run --copy-fieldlab)" % COPY_REL)
        return False
    digest, count = copy_digest(copy)
    if digest != expected:
        print("pin.py: FieldLab's Kinetic copy DIFFERS from the pin: sha256 %s, kinetic.pin says %s (%d files); never "
              "edit it, run --copy-fieldlab" % (digest, expected, count))
        ok = False
    else:
        print("pin.py: FieldLab copy sha256 matches (%d files)" % count)
    return ok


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
    if not check_fieldlab(lines):
        ok = False
    return 0 if ok else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description="Write or check the Kinetic pin's sha256 line.")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--write", action="store_true", help="add or replace sha256= in QueenBee/kinetic.pin")
    mode.add_argument("--check", action="store_true", help="compare the copy with kinetic.pin (CI guard)")
    mode.add_argument("--copy-fieldlab", action="store_true",
                      help="mirror the QueenBee copy and kinetic.pin into FieldLab/ (M2)")
    args = parser.parse_args(argv)
    if args.write:
        return write(args)
    if args.copy_fieldlab:
        return copy_fieldlab(args)
    return check(args)


if __name__ == "__main__":
    sys.exit(main())
