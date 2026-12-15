"""hub_snapshot.py against a fake adb (no hub, no real adb call): command lists, parsing, comparison, and the K8 rules
(restore exactly, file times back, the flag file present or absent as it was, tunables.json and server.json only ever
the byte copy from the backup)."""

import hashlib
import io
import json
import os
import shlex
import shutil
import sys
import tempfile
import unittest
from contextlib import redirect_stdout

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import hub_snapshot as hs  # noqa: E402


class FakeHub:
    """A fake Control Hub file system driven by the argv lists hub_snapshot sends to adb."""

    def __init__(self, files):
        self.files = {p: (data, mtime) for p, (data, mtime) in files.items()}
        self.clock = 2000000000  # what a push stamps (adb push does not keep the time)
        self.calls = []

    def _paths(self, cmd):
        return shlex.split(cmd)[1:]

    def __call__(self, argv):
        self.calls.append(list(argv))
        if argv[0] == "pull":
            assert argv[1] == "-a", argv
            data, mtime = self.files[argv[2]]
            with open(argv[3], "wb") as f:
                f.write(data)
            os.utime(argv[3], (mtime, mtime))
            return 0, "1 file pulled\n"
        if argv[0] == "push":
            with open(argv[1], "rb") as f:
                self.files[argv[2]] = (f.read(), self.clock)
            return 0, "1 file pushed\n"
        assert argv[0] == "shell" and len(argv) == 2, argv
        cmd = argv[1]
        if cmd.startswith("ls -1 "):
            root = shlex.split(cmd)[2].rstrip("/") + "/"
            names = sorted({p[len(root):].split("/")[0] for p in self.files if p.startswith(root)})
            return 0, "".join(n + "\n" for n in names)
        if cmd.startswith("if [ -d "):
            d = shlex.split(cmd)[3]
            return 0, "".join(p + "\n" for p in sorted(self.files) if p.startswith(d + "/"))
        if cmd.startswith("if [ -f "):
            f = shlex.split(cmd)[3]
            return 0, "present\n" if f in self.files else "absent\n"
        if cmd.startswith("sha256sum "):
            return 0, "".join("%s  %s\n" % (hashlib.sha256(self.files[p][0]).hexdigest(), p)
                              for p in self._paths(cmd))
        if cmd.startswith("stat -c "):
            parts = shlex.split(cmd)
            assert parts[2] == "%Y %s %n", parts
            return 0, "".join("%d %d %s\n" % (self.files[p][1], len(self.files[p][0]), p) for p in parts[3:])
        if cmd.startswith("rm "):
            flag, path = shlex.split(cmd)[1:]
            for p in list(self.files):
                if p == path or (flag == "-rf" and p.startswith(path + "/")):
                    del self.files[p]
            return 0, ""
        if cmd.startswith("mkdir -p "):
            return 0, ""
        if cmd.startswith("touch -d @"):
            parts = shlex.split(cmd)
            sec = int(parts[2][1:])
            self.files[parts[3]] = (self.files[parts[3]][0], sec)
            return 0, ""
        raise AssertionError("unexpected adb command %r" % argv)


def team_hub(flag=False):
    files = {
        "/sdcard/FIRST/Competition.xml": (b"<Robot/>\n", 1700000001),
        "/sdcard/FIRST/kinetic/tunables.json": (b'{"kP": 1}\n', 1700000002),
        "/sdcard/FIRST/kinetic/server.json": (b'{"port": 1}\n', 1700000003),
        "/sdcard/FIRST/kinetic/autos/a b.json": (b"[]\n", 1700000004),
        "/sdcard/FIRST/matchlogs/x.txt": (b"not covered\n", 1700000005),
    }
    if flag:
        files["/sdcard/FIRST/kinetic.competition"] = (b"", 1700000006)
    return FakeHub(files)


def session(fake):
    """What a FieldLab session does to the hub."""
    fake.files["/sdcard/FIRST/fieldlab/FL-01_20270103_1.csv"] = (b"# card=FL-01\n", 1800000000)
    fake.files["/sdcard/FIRST/FieldLab.xml"] = (b"<Robot/>\n", 1800000001)
    fake.files["/sdcard/FIRST/kinetic/tunables.json"] = (b'{"kP": 2}\n', 1800000002)
    fake.files["/sdcard/FIRST/kinetic/layout.json"] = (b"{}\n", 1800000003)
    fake.files["/sdcard/FIRST/kinetic/server.json"] = (fake.files["/sdcard/FIRST/kinetic/server.json"][0],
                                                       1800000004)


def quiet(fn, *args, **kw):
    buf = io.StringIO()
    with redirect_stdout(buf):
        result = fn(*args, **kw)
    return result, buf.getvalue()


class HubSnapshotTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="hub-snapshot-test-")
        self.before = os.path.join(self.tmp, "2027-01-03", "before")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_backup_pulls_with_times_and_records_hub_hashes(self):
        fake = team_hub()
        hub = hs.Hub(fake)
        _, out = quiet(hs.backup, hub, self.before)
        self.assertIn("backup complete: 4 files", out)
        self.assertIn("kinetic.competition: absent", out)
        snap = hs.load_snapshot(self.before)
        self.assertFalse(snap["flag"])
        self.assertEqual(sorted(snap["files"]), ["/sdcard/FIRST/Competition.xml",
                                                 "/sdcard/FIRST/kinetic/autos/a b.json",
                                                 "/sdcard/FIRST/kinetic/server.json",
                                                 "/sdcard/FIRST/kinetic/tunables.json"])
        rec = snap["files"]["/sdcard/FIRST/kinetic/tunables.json"]
        self.assertEqual(rec["mtime"], 1700000002)
        self.assertEqual(rec["sha256"], hashlib.sha256(b'{"kP": 1}\n').hexdigest())
        with open(hs.local_path(self.before, "/sdcard/FIRST/kinetic/autos/a b.json"), "rb") as f:
            self.assertEqual(f.read(), b"[]\n")
        pulls = [c for c in fake.calls if c[0] == "pull"]
        self.assertEqual(len(pulls), 4)
        self.assertTrue(all(c[1] == "-a" for c in pulls))
        self.assertIn(["shell", "sha256sum '/sdcard/FIRST/Competition.xml' '/sdcard/FIRST/kinetic/autos/a b.json' "
                                "'/sdcard/FIRST/kinetic/server.json' '/sdcard/FIRST/kinetic/tunables.json'"],
                      fake.calls)
        self.assertTrue(any(c[1].startswith("stat -c '%Y %s %n' ") for c in fake.calls if c[0] == "shell"))
        self.assertFalse(any(c[0] == "push" or (c[0] == "shell" and c[1].startswith(("rm", "touch")))
                             for c in fake.calls), "a backup never writes to the hub")

    def test_backup_records_a_present_flag_and_never_overwrites(self):
        hub = hs.Hub(team_hub(flag=True))
        _, out = quiet(hs.backup, hub, self.before)
        self.assertIn("kinetic.competition: present", out)
        self.assertTrue(hs.load_snapshot(self.before)["flag"])
        with self.assertRaises(hs.SnapshotError):
            quiet(hs.backup, hub, self.before)

    def test_check_lists_every_session_change(self):
        fake = team_hub()
        hub = hs.Hub(fake)
        quiet(hs.backup, hub, self.before)
        lines, out = quiet(hs.check, hub, self.before)
        self.assertEqual(lines, [])
        self.assertIn("snapshot equal", out)
        session(fake)
        fake.files["/sdcard/FIRST/kinetic.competition"] = (b"", 1800000005)
        lines, out = quiet(hs.check, hub, self.before)
        self.assertIn("snapshot differs", out)
        joined = "\n".join(lines)
        self.assertIn("extra: /sdcard/FIRST/FieldLab.xml", joined)
        self.assertIn("extra: /sdcard/FIRST/kinetic/layout.json", joined)
        self.assertIn("changed contents: /sdcard/FIRST/kinetic/tunables.json", joined)
        self.assertIn("changed time: /sdcard/FIRST/kinetic/server.json", joined)
        self.assertIn("absent in the backup, present now", joined)
        self.assertNotIn("server.json changed contents", joined)

    def run_restore(self, flag_before, flag_after):
        fake = team_hub(flag=flag_before)
        hub = hs.Hub(fake)
        quiet(hs.backup, hub, self.before)
        original = dict(fake.files)
        session(fake)
        if flag_after:
            fake.files["/sdcard/FIRST/kinetic.competition"] = (b"", 1800000005)
        else:
            fake.files.pop("/sdcard/FIRST/kinetic.competition", None)
        quiet(hs.pull_cards, hub, os.path.join(os.path.dirname(self.before), "cards"))
        hub.log = []
        fake.calls = []
        ok, out = quiet(hs.restore, hub, self.before, confirm=lambda prompt: "RESTORE")
        self.assertTrue(ok, out)
        self.assertIn("restore complete", out)
        self.assertEqual(fake.files, original)
        self.assertEqual(quiet(hs.check, hub, self.before)[0], [])
        # K8: tunables.json and server.json are written only as the byte copy from the backup.
        for local, remote in hs.pushed_targets(hub.log):
            self.assertEqual(os.path.normcase(os.path.abspath(local)),
                             os.path.normcase(os.path.abspath(hs.local_path(self.before, remote))))
        self.assertIn(["shell", "rm -rf '/sdcard/FIRST/kinetic'"], fake.calls)
        self.assertIn(["shell", "rm -rf '/sdcard/FIRST/fieldlab'"], fake.calls)
        self.assertIn(["shell", "rm -f '/sdcard/FIRST/FieldLab.xml'"], fake.calls)
        touched = [c[1] for c in fake.calls if c[0] == "shell" and c[1].startswith("touch -d @")]
        self.assertIn("touch -d @1700000002 '/sdcard/FIRST/kinetic/tunables.json'", touched)
        return fake

    def test_restore_puts_everything_back_with_the_flag_absent(self):
        fake = self.run_restore(flag_before=False, flag_after=True)
        self.assertNotIn("/sdcard/FIRST/kinetic.competition", fake.files)
        self.assertIn(["shell", "rm -f '/sdcard/FIRST/kinetic.competition'"], fake.calls)

    def test_restore_puts_the_flag_back_when_it_was_present(self):
        fake = self.run_restore(flag_before=True, flag_after=False)
        self.assertEqual(fake.files["/sdcard/FIRST/kinetic.competition"][1], 1700000006)

    def test_restore_needs_the_word(self):
        fake = team_hub()
        hub = hs.Hub(fake)
        quiet(hs.backup, hub, self.before)
        session(fake)
        fake.calls = []
        ok, out = quiet(hs.restore, hub, self.before, confirm=lambda prompt: "restore")
        self.assertFalse(ok)
        self.assertIn("not restored", out)
        self.assertEqual(fake.calls, [])

    def test_restore_refuses_while_cards_were_not_pulled(self):
        fake = team_hub()
        hub = hs.Hub(fake)
        quiet(hs.backup, hub, self.before)
        session(fake)
        with self.assertRaises(hs.SnapshotError) as err:
            quiet(hs.restore, hub, self.before, confirm=lambda prompt: "RESTORE")
        self.assertIn("FL-01_20270103_1.csv", str(err.exception))
        self.assertIn("/sdcard/FIRST/fieldlab/FL-01_20270103_1.csv", fake.files)
        self.assertNotIn(["shell", "rm -rf '/sdcard/FIRST/fieldlab'"], fake.calls)
        ok, out = quiet(hs.restore, hub, self.before, confirm=lambda prompt: "RESTORE", discard_cards=True)
        self.assertTrue(ok, out)
        self.assertNotIn("/sdcard/FIRST/fieldlab/FL-01_20270103_1.csv", fake.files)

    def test_restore_refuses_a_damaged_backup(self):
        fake = team_hub()
        hub = hs.Hub(fake)
        quiet(hs.backup, hub, self.before)
        with open(hs.local_path(self.before, "/sdcard/FIRST/kinetic/server.json"), "wb") as f:
            f.write(b"hand edited\n")
        fake.calls = []
        with self.assertRaises(hs.SnapshotError):
            quiet(hs.restore, hub, self.before, confirm=lambda prompt: "RESTORE")
        self.assertEqual(fake.calls, [])

    def test_pull_cards_takes_the_cards_and_the_session_kinetic_files(self):
        fake = team_hub()
        hub = hs.Hub(fake)
        quiet(hs.backup, hub, self.before)
        session(fake)
        # FL-15's scratch file, left behind by a crash: never pulled.
        fake.files["/sdcard/FIRST/fieldlab/fl15-scratch-600.bin"] = (b"x" * 16, 1800000000)
        cards_dir = os.path.join(self.tmp, "2027-01-03", "cards")
        (cards, kinetic), out = quiet(hs.pull_cards, hub, cards_dir)
        self.assertEqual(cards, ["/sdcard/FIRST/fieldlab/FL-01_20270103_1.csv"])
        self.assertTrue(os.path.isfile(os.path.join(cards_dir, "FL-01_20270103_1.csv")))
        self.assertFalse(os.path.exists(os.path.join(cards_dir, "fl15-scratch-600.bin")))
        self.assertIn("not a card file", out)
        self.assertEqual(kinetic, ["/sdcard/FIRST/kinetic/layout.json", "/sdcard/FIRST/kinetic/tunables.json"])
        self.assertTrue(os.path.isfile(os.path.join(cards_dir, "kinetic-session", "layout.json")))
        self.assertFalse(any(c[0] == "push" for c in fake.calls))

    def test_compare_is_pure(self):
        a = {"/sdcard/FIRST/a.xml": {"sha256": "1", "mtime": 5, "size": 1}}
        self.assertEqual(hs.compare(a, False, a, False), [])
        self.assertEqual(hs.compare(a, False, {}, False), ["missing: /sdcard/FIRST/a.xml"])
        self.assertEqual(hs.compare({}, True, {}, False), [
            "flag file /sdcard/FIRST/kinetic.competition: present in the backup, absent now"])

    def test_cli_and_quoting(self):
        fake = team_hub()
        hub = hs.Hub(fake)
        code, _ = quiet(hs.main, ["backup", "--out", self.before], hub=hub)
        self.assertEqual(code, 0)
        code, out = quiet(hs.main, ["check", "--against", self.before], hub=hub)
        self.assertEqual(code, 0)
        session(fake)
        code, _ = quiet(hs.main, ["check", "--against", self.before], hub=hub)
        self.assertEqual(code, 1)
        code, out = quiet(hs.main, ["restore", "--from", self.before], hub=hub, confirm=lambda p: "RESTORE")
        self.assertEqual(code, 1, "the session's card file was never pulled")
        self.assertIn("run pull-cards first", out)
        code, _ = quiet(hs.main, ["pull-cards", "--out", os.path.join(self.tmp, "pulled")], hub=hub)
        self.assertEqual(code, 0)
        code, _ = quiet(hs.main, ["restore", "--from", self.before, "--cards", os.path.join(self.tmp, "pulled")],
                        hub=hub, confirm=lambda p: "RESTORE")
        self.assertEqual(code, 0)
        code, out = quiet(hs.main, ["check", "--against", os.path.join(self.tmp, "none")], hub=hub)
        self.assertEqual(code, 1)
        self.assertIn("run backup first", out)
        with self.assertRaises(hs.SnapshotError):
            hs.quote("/sdcard/FIRST/it's.xml")
        with open(os.path.join(self.before, "snapshot.json"), encoding="utf-8") as f:
            self.assertEqual(json.load(f)["schema"], 1)


if __name__ == "__main__":
    unittest.main()
