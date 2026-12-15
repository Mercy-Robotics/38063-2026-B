"""Back up, check, and restore the Control Hub files FieldLab must leave exactly as it found them. Standard library only.

    python tools/fieldlab/hub_snapshot.py backup --out fieldlab-runs/<date>/before
    python tools/fieldlab/hub_snapshot.py pull-cards --out fieldlab-runs/<date>/cards
    python tools/fieldlab/hub_snapshot.py restore --from fieldlab-runs/<date>/before [--cards <folder>] [--discard-cards]
    python tools/fieldlab/hub_snapshot.py check --against fieldlab-runs/<date>/before

M2-PLAN.md 5.2, FIELDLAB-RUNBOOK.md sections 2, 4, and 6, TEST-PLAN.md 8.2 FL-00, and Kinetic's K8 rules: the files
are the robot configurations (/sdcard/FIRST/*.xml), Kinetic's storage folder (/sdcard/FIRST/kinetic/), and the
competition flag file (/sdcard/FIRST/kinetic.competition, which may be absent: deleting it turns competition mode off,
so it is restored exactly, present or absent). Kinetic's tunables.json and server.json are never written except as the
byte copy from the backup; a restore that gave an old file a new modification time could make it win over a newer
APK copy, so every restored file gets its time back.

The hub side uses only `adb pull -a`, `adb push`, and `adb shell` with sha256sum, stat -c, ls, find, rm, and touch -d
(toybox on the Control Hub). Times are whole seconds (stat %Y); `touch -d @<seconds>` [VERIFY on the hub: toybox
touch accepts the @seconds form].
"""

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys

FIRST = "/sdcard/FIRST"
KINETIC_DIR = FIRST + "/kinetic"
FLAG_FILE = FIRST + "/kinetic.competition"
FIELDLAB_DIR = FIRST + "/fieldlab"
FIELDLAB_XML = FIRST + "/FieldLab.xml"
NEVER_WRITTEN = ("tunables.json", "server.json")  # Kinetic K8: only ever the byte copy from the backup
SNAPSHOT = "snapshot.json"
FILES = "files"
CONFIRM_WORD = "RESTORE"
# A card file name, as CardFormat names them: FL-xx_<yyyymmdd>_<run>.csv. Anything else in the card folder (FL-15's
# scratch file after a crash, for example) is left on the hub and removed by restore.
CARD_FILE = re.compile(r"^FL-\d\d_\d{8}_\d+\.csv$")


class SnapshotError(Exception):
    pass


def quote(path):
    """Single-quote a hub path for adb shell. Paths with a quote or a newline are refused (none are expected)."""
    if "'" in path or "\n" in path:
        raise SnapshotError("unsupported character in hub path %r" % path)
    return "'%s'" % path


def run_adb(argv):
    """The real runner: argv without the leading 'adb'; returns (exit code, stdout text)."""
    proc = subprocess.run(["adb"] + list(argv), stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    return proc.returncode, proc.stdout.decode("utf-8", "replace").replace("\r\n", "\n")


class Hub:
    """The adb commands this tool uses. `runner(argv) -> (code, text)` is run_adb, or a fake in the tests."""

    def __init__(self, runner=run_adb):
        self.runner = runner
        self.log = []

    def _run(self, argv, ok_codes=(0,)):
        self.log.append(list(argv))
        code, out = self.runner(list(argv))
        if code not in ok_codes:
            raise SnapshotError("adb %s failed (%d): %s" % (" ".join(argv), code, out.strip()))
        return out

    def shell(self, command, ok_codes=(0,)):
        return self._run(["shell", command], ok_codes)

    def list_files(self):
        """Every file the snapshot covers that is on the hub now: sorted hub paths, and whether the flag is there."""
        paths = []
        out = self.shell("ls -1 %s" % quote(FIRST + "/"))
        for name in out.split("\n"):
            name = name.strip()
            if name.endswith(".xml") and "/" not in name:
                paths.append(FIRST + "/" + name)
        out = self.shell("if [ -d %s ]; then find %s -type f; fi" % (quote(KINETIC_DIR), quote(KINETIC_DIR)))
        paths += [p.strip() for p in out.split("\n") if p.strip()]
        flag = self.shell("if [ -f %s ]; then echo present; else echo absent; fi" % quote(FLAG_FILE)).strip()
        if flag not in ("present", "absent"):
            raise SnapshotError("cannot tell whether the flag file is there: %r" % flag)
        if flag == "present":
            paths.append(FLAG_FILE)
        return sorted(set(paths)), flag == "present"

    def facts(self, paths):
        """{path: {"sha256", "mtime", "size"}} from the hub's own sha256sum and stat -c."""
        if not paths:
            return {}
        args = " ".join(quote(p) for p in paths)
        hashes = {}
        for line in self.shell("sha256sum %s" % args).split("\n"):
            if line.strip():
                digest, path = line.strip().split(None, 1)
                hashes[path.strip()] = digest.lower()
        out = {}
        for line in self.shell("stat -c '%%Y %%s %%n' %s" % args).split("\n"):
            if not line.strip():
                continue
            mtime, size, path = line.strip().split(" ", 2)
            if path not in hashes:
                raise SnapshotError("stat named %s but sha256sum did not" % path)
            out[path] = {"sha256": hashes[path], "mtime": int(mtime), "size": int(size)}
        missing = [p for p in paths if p not in out]
        if missing:
            raise SnapshotError("no hash or time for %s" % ", ".join(missing))
        return out

    def pull(self, remote, local):
        os.makedirs(os.path.dirname(local), exist_ok=True)
        self._run(["pull", "-a", remote, local])

    def push(self, local, remote):
        self._run(["push", local, remote])

    def remove(self, path, recursive=False):
        self.shell("rm %s %s" % ("-rf" if recursive else "-f", quote(path)))

    def touch(self, path, mtime):
        self.shell("touch -d @%d %s" % (int(mtime), quote(path)))

    def mkdirs(self, path):
        self.shell("mkdir -p %s" % quote(path))


def local_path(folder, hub_path):
    """Where a hub file lives in a backup folder: files/<path under /sdcard/FIRST>."""
    if not hub_path.startswith(FIRST + "/"):
        raise SnapshotError("not under %s: %s" % (FIRST, hub_path))
    return os.path.join(folder, FILES, *hub_path[len(FIRST) + 1:].split("/"))


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def load_snapshot(folder):
    path = os.path.join(folder, SNAPSHOT)
    if not os.path.isfile(path):
        raise SnapshotError("no %s in %s: run backup first" % (SNAPSHOT, folder))
    with open(path, "r", encoding="utf-8") as f:
        snap = json.load(f)
    if snap.get("schema") != 1 or not isinstance(snap.get("files"), dict):
        raise SnapshotError("%s is not a hub snapshot" % path)
    return snap


def compare(snap_files, snap_flag, now_files, now_flag):
    """Differences between a snapshot and the hub now, as plain lines (empty when equal)."""
    lines = []
    if snap_flag != now_flag:
        lines.append("flag file %s: %s in the backup, %s now" % (FLAG_FILE, "present" if snap_flag else "absent",
                                                                  "present" if now_flag else "absent"))
    for p in sorted(set(snap_files) | set(now_files)):
        if p == FLAG_FILE and not (p in snap_files and p in now_files):
            continue  # presence is the line above
        a, b = snap_files.get(p), now_files.get(p)
        if a is None:
            lines.append("extra: %s" % p)
        elif b is None:
            lines.append("missing: %s" % p)
        else:
            if a["sha256"] != b["sha256"]:
                lines.append("changed contents: %s" % p)
            if a["mtime"] != b["mtime"]:
                lines.append("changed time: %s (%d in the backup, %d now)" % (p, a["mtime"], b["mtime"]))
    return lines


def backup(hub, out, echo=print):
    if os.path.exists(os.path.join(out, SNAPSHOT)):
        raise SnapshotError("%s already holds a snapshot: pick a new folder (a backup is never overwritten)" % out)
    paths, flag = hub.list_files()
    facts = hub.facts(paths)
    for p in paths:
        dest = local_path(out, p)
        hub.pull(p, dest)
        got = sha256_file(dest)
        if got != facts[p]["sha256"]:
            raise SnapshotError("pulled %s does not match the hub's sha256 (%s vs %s)" % (p, got, facts[p]["sha256"]))
    snap = {"schema": 1, "tool": "tools/fieldlab/hub_snapshot.py", "flag": flag, "files": facts}
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, SNAPSHOT), "w", encoding="utf-8", newline="\n") as f:
        f.write(json.dumps(snap, indent=1, sort_keys=True) + "\n")
    for p in paths:
        echo("  %s  %s  %d" % (facts[p]["sha256"][:12], p, facts[p]["mtime"]))
    echo("flag file %s: %s" % (FLAG_FILE, "present" if flag else "absent"))
    echo("backup complete: %d files in %s" % (len(paths), out))
    return snap


def pull_cards(hub, out, before=None, echo=print):
    """The FieldLab card files, and any Kinetic file that is new or changed since the backup (session recordings)."""
    os.makedirs(out, exist_ok=True)
    listing = hub.shell("if [ -d %s ]; then find %s -type f; fi" % (quote(FIELDLAB_DIR), quote(FIELDLAB_DIR)))
    found = sorted(p.strip() for p in listing.split("\n") if p.strip())
    cards = [p for p in found if CARD_FILE.match(p.rsplit("/", 1)[1])]
    for p in cards:
        hub.pull(p, os.path.join(out, p.rsplit("/", 1)[1]))
    echo("%d card files pulled into %s" % (len(cards), out))
    for p in found:
        if p not in cards:
            echo("not a card file, left on the hub: %s" % p)
    if before is None:
        candidate = os.path.join(os.path.dirname(os.path.abspath(out)), "before")
        before = candidate if os.path.isfile(os.path.join(candidate, SNAPSHOT)) else None
    if before is None:
        echo("no backup snapshot found beside %s: Kinetic session files not pulled" % out)
        return cards, []
    snap = load_snapshot(before)
    paths, _ = hub.list_files()
    now = hub.facts([p for p in paths if p.startswith(KINETIC_DIR + "/")])
    session = [p for p in sorted(now) if p not in snap["files"] or snap["files"][p]["sha256"] != now[p]["sha256"]]
    for p in session:
        hub.pull(p, os.path.join(out, "kinetic-session", *p[len(KINETIC_DIR) + 1:].split("/")))
    echo("%d Kinetic files new or changed since the backup pulled into %s" % (
        len(session), os.path.join(out, "kinetic-session")))
    return cards, session


def unpulled_cards(hub, cards):
    """The hub's card files that are not in the local folder ``cards`` (by name and size)."""
    listing = hub.shell("if [ -d %s ]; then find %s -type f; fi" % (quote(FIELDLAB_DIR), quote(FIELDLAB_DIR)))
    found = [p.strip() for p in listing.split("\n") if p.strip()]
    on_hub = sorted(p for p in found if CARD_FILE.match(p.rsplit("/", 1)[1]))
    if not on_hub:
        return []
    facts = hub.facts(on_hub)
    missing = []
    for p in on_hub:
        local = os.path.join(cards, p.rsplit("/", 1)[1]) if cards else None
        if not local or not os.path.isfile(local) or os.path.getsize(local) != facts[p]["size"]:
            missing.append(p)
    return missing


def restore(hub, src, confirm=input, echo=print, cards=None, discard_cards=False):
    """Puts the backup back. Refuses to remove the hub's card folder while a card file there is not in the local
    ``cards`` folder (default: ``<src>/../cards``, where pull-cards puts them), unless ``discard_cards``."""
    snap = load_snapshot(src)
    files, flag = snap["files"], snap["flag"]
    for p in files:
        if not os.path.isfile(local_path(src, p)):
            raise SnapshotError("the backup is missing its copy of %s" % p)
        if sha256_file(local_path(src, p)) != files[p]["sha256"]:
            raise SnapshotError("the backup copy of %s does not match its recorded hash" % p)
    echo("This puts /sdcard/FIRST/kinetic/, the *.xml configurations, and the flag file back as in %s," % src)
    echo("and removes /sdcard/FIRST/fieldlab/ and FieldLab.xml from the hub.")
    if confirm("Type %s to continue: " % CONFIRM_WORD).strip() != CONFIRM_WORD:
        echo("not restored")
        return False
    if cards is None:
        cards = os.path.join(os.path.dirname(os.path.abspath(src)), "cards")
    missing = [] if discard_cards else unpulled_cards(hub, cards)
    if missing:
        raise SnapshotError("%d card file(s) on the hub are not in %s (run pull-cards first, or pass --discard-cards):"
                            " %s" % (len(missing), cards, ", ".join(p.rsplit("/", 1)[1] for p in missing)))
    hub.remove(KINETIC_DIR, recursive=True)
    for p in sorted(files):
        if p == FLAG_FILE:
            continue
        hub.mkdirs(p.rsplit("/", 1)[0])
        hub.push(local_path(src, p), p)
    if flag:
        hub.push(local_path(src, FLAG_FILE), FLAG_FILE)
    else:
        hub.remove(FLAG_FILE)
    hub.remove(FIELDLAB_DIR, recursive=True)
    if FIELDLAB_XML not in files:
        hub.remove(FIELDLAB_XML)
    now = hub.facts(sorted(files))
    for p in sorted(files):
        if now[p]["mtime"] != files[p]["mtime"]:
            hub.touch(p, files[p]["mtime"])
    lines = check(hub, src, echo=lambda *_: None)
    for line in lines:
        echo("  " + line)
    echo("restore complete" if not lines else "restore done, but the hub still differs from the backup (above)")
    return not lines


def check(hub, against, echo=print):
    snap = load_snapshot(against)
    paths, flag = hub.list_files()
    lines = compare(snap["files"], snap["flag"], hub.facts(paths), flag)
    for line in lines:
        echo("  " + line)
    echo("snapshot equal" if not lines else "snapshot differs: %d items" % len(lines))
    return lines


def pushed_targets(log):
    """The hub paths a command log pushed to (the tests check that tunables.json and server.json come only from the
    backup)."""
    return [(argv[1], argv[2]) for argv in log if argv and argv[0] == "push"]


def main(argv=None, hub=None, confirm=input):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("backup", help="pull the configurations, kinetic/, and the flag file with times and hashes")
    b.add_argument("--out", required=True)
    pc = sub.add_parser("pull-cards", help="pull /sdcard/FIRST/fieldlab/ and the session's Kinetic files")
    pc.add_argument("--out", required=True)
    pc.add_argument("--before", help="the backup folder (default: <out>/../before when it holds a snapshot)")
    r = sub.add_parser("restore", help="put the backup back exactly (asks for RESTORE)")
    r.add_argument("--from", dest="src", required=True)
    r.add_argument("--cards", help="the pull-cards folder (default: <from>/../cards)")
    r.add_argument("--discard-cards", action="store_true",
                   help="restore even if the hub holds card files that were never pulled (they are lost)")
    c = sub.add_parser("check", help="compare the hub with a backup")
    c.add_argument("--against", required=True)
    args = ap.parse_args(argv)
    hub = hub or Hub()
    try:
        if args.cmd == "backup":
            backup(hub, args.out)
            return 0
        if args.cmd == "pull-cards":
            pull_cards(hub, args.out, args.before)
            return 0
        if args.cmd == "restore":
            return 0 if restore(hub, args.src, confirm=confirm, cards=args.cards,
                                discard_cards=args.discard_cards) else 1
        return 0 if not check(hub, args.against) else 1
    except SnapshotError as exc:
        print("error: %s" % exc)
        return 1


if __name__ == "__main__":
    sys.exit(main())
