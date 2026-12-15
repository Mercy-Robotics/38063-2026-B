"""The public-repo guard (TEST-PLAN.md 10.2, CONFIG-GEN.md check C17). Standard library only.

    python tools/guards/check_public.py            # scans every file git tracks (git ls-files)
    python tools/guards/check_public.py FILE ...   # scans only these files (paths relative to the repo)
    python tools/guards/check_public.py --commits REV ...  # scans each commit in `git rev-list REV ...` (pre-push)
    python tools/guards/check_public.py --hash N   # prints the ALLOWED_IN_CONTEXT key of the number N as written

Fails (exit 1), naming the file and the line, when a tracked file is field CAD or a model made from it, holds an email
address, holds a local user path, is over 5 MB, breaks the data/field.json shape limits, is a Kinetic request that
names the team or the robot, or holds a number measured from the official field CAD. Exit 0 when clean.

The field-number check (decision 2026-12-14: game-manual field values only) runs only where the local field inventory
sits beside the repo (../proposal/h/field/). Its numbers are read at run time and never written into the repo; CI has no
inventory and skips the check. A number matches when it has 4 or more significant digits and equals an inventory number
(as written, in inches, in millimeters, or in meters; in centimeters or feet when "cm" or "ft" follows) at its own
precision, unless it is a game-manual value (MANUAL_VALUES_IN) or allowed in its file and context (ALLOWED_IN_CONTEXT,
keyed by a hash of the number). Numbers glued to a name (x_12.345), written with thousands separators (1,234.5), and
in scientific notation (1.2345e3, at the mantissa's precision) count. Numbers with 5 or more significant digits are
also matched in the corner frame (the inventory's center coordinates plus or minus its own half field size, its size
minus a value, and half a value), and with 4 when a length unit follows (mm, cm, m, in, ft). Integers of 4 or more
digits followed by a length unit (not "in" or a double quote) are matched in every form above to the nearest unit. The
inventory's field size is matched as an integer (millimeters, or inches when "in" follows) and at 3 significant digits.
3-digit roundings followed by "mm", "cm", or "in" are matched against the named dimensions only (the inventory's
Markdown files, unit-aware, plus their corner-frame forms). 3-digit integers followed by "mm", "cm", "m", or "in" (a
unit, not a preposition: no word or number after it) are matched, to the nearest unit, against the named dimensions
themselves that are not whole numbers in that unit (a round 100 mm says nothing about its source). Other 3-digit
roundings (in feet, or integers with no unit) are not checked: too many robot numbers equal one by chance. In
docs/research/ (third-party notes) every rule but the 3-digit ones applies. With no file arguments, a tracked file
whose staged copy differs from the working copy is scanned in both. With --commits, every file each listed commit adds or changes is scanned as that commit holds it, so a
number already removed from the tree is still caught before it is pushed. The pinned Kinetic copy is reported as a
warning: a Kinetic upstream item, filed in docs/design/kinetic-requests.md; never edit the copy, re-pin once Kinetic
fixes it. FieldLab's Kinetic copy (FieldLab/TeamCode/src/main/java/com/kinetic, made by tools/kinetic/pin.py
--copy-fieldlab; M2-PLAN.md G13) is a pinned copy of that copy: each file byte-equal to the QueenBee file of the same
relative path skips the number check (the QueenBee file is checked once), and a file that differs is warned, never
failed (pin.py --check fails it instead).
"""

import bisect
import decimal
import fnmatch
import hashlib
import json
import os
import re
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

MAX_BYTES = 5 * 1024 * 1024
ROBOT_MODEL_MAX_BYTES = 20 * 1024 * 1024
FIELD_MAX_NUMBERS = 150
FIELD_MAX_ARRAY = 8

FIELD_CAD_PATHS = ["cad/vendor/andymark/*", "*/cad/vendor/andymark/*"]
FIELD_CAD_NAMES = ["field_official*", "field_model.json", "flower_model.json", "*_rays.json"]
MODEL_EXTENSIONS = (".step", ".stp", ".stl", ".obj", ".3mf", ".glb", ".gltf")
# The one robot model path (KINETIC-PLAN.md 21, decision R1): allowed only once the CAD is approved and frozen.
ROBOT_MODEL = "*assets/kinetic/robot/*.glb"

EMAIL = re.compile(r"[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}")
NOREPLY = re.compile(r"^[A-Za-z0-9._%+-]+@users\.noreply\.github\.com$")
# N10: a user-name character must follow the Users or home folder, so the pattern table itself does not match.
LOCAL_PATH = re.compile(r"[Cc]:[\\/]+Users[\\/]+[A-Za-z0-9._-]|/Users/[A-Za-z]|/home/[a-z]")
KINETIC_REQUESTS = "docs/design/kinetic-requests.md"
TEAM_WORDS = re.compile(r"38063|queen\s*bee", re.IGNORECASE)
BINARY_EXTENSIONS = (".png", ".jpg", ".jpeg", ".gif", ".ico", ".jar", ".aar", ".so", ".apk", ".zip", ".pdf", ".webp",
                     ".ttf", ".otf", ".woff", ".woff2", ".bin", ".class", ".keystore")

# The local field inventory (outside the repo): the official field CAD's measured numbers.
INVENTORY_REL = ("proposal", "h", "field")
INVENTORY_FILES = ("FIELD-OFFICIAL.md", "FLOWER-OFFICIAL.md", "field_official.json", "flower_official.json")
# Sections of the inventory JSON that are not named field dimensions: the per-solid geometry dump (too dense to match
# by number) and the robot-side shovel studies.
SKIP_JSON_KEYS = ("solids", "shovel_3d", "shovel_2d_calc")
DECIMAL = re.compile(r"(?<![\w.])-?\d+\.\d+(?![\d.])")
# Numbers in scanned text: also glued to a name (x_12.345) or written with thousands separators (1,234.5; not in CSV).
NUMBER = re.compile(r"(?<![\d.])-?\d+\.\d+(?![\d.]|[eE][-+]?\d)")
# Scientific notation (1.2345e-3, 6.49E2): matched at the mantissa's precision, as the plain decimal it stands for.
# Standalone only, with a 1- or 2-digit exponent (so hex digests and version strings are not read as numbers).
SCIENTIFIC = re.compile(r"(?<![\w.])-?\d+(?:\.\d+)?[eE][-+]?\d{1,2}(?![\w.])")
THOUSANDS = re.compile(r"(?<![\d.,])-?\d{1,3}(?:,\d{3})+\.\d+(?![\d.])")
INTEGER = re.compile(r"(?<![\d.,])[1-9]\d{2,}(?!\d|[.,]\d|[eE][-+]?\d)")
INCH_AFTER = re.compile(r"\s*(?:in\b|inch|\")")
# "in" after a 3-digit integer is a unit only when no word or number that "in" would govern as a preposition follows
# ("140 in." and "140 in)" are units; "140 in 2024", "140 in FTC", "140 in the" are not).
INCH_UNIT_3 = re.compile(r"\s*in\b(?!\s+(?:\d|[A-Za-z]))")
# A length unit after a number: mm, cm, m, in, ft (not m/s or m^2), or inch, feet, foot, a double quote.
UNIT_AFTER = re.compile(r"\s*(?:(mm|cm|m|in|ft)(?![\w/^])|(inch|feet|foot|\"))")
UNIT_NAMES = {"inch": "in", "\"": "in", "feet": "ft", "foot": "ft"}
# The inventory's Markdown files name its dimensions; the 3-digit rule uses only these. A number there is in inches
# when "in" follows it, else in millimeters.
KEY_FILES = ("FIELD-OFFICIAL.md", "FLOWER-OFFICIAL.md")
KEY_UNIT = re.compile(r"\s*(in|mm)\b")
# The inventory states its center-to-corner shift as "(x_mm + H)"; H is half the field size.
FRAME_HALF = re.compile(r"x_mm \+ (\d+\.\d+)\)")
MIN_SIGNIFICANT = 4
MIN_SIGNIFICANT_FRAME = 5
MIN_SIGNIFICANT_INTEGER = 4
# A named dimension within this of a whole number (in the unit written) is round: its 3-digit integer is not checked.
ROUND_ENOUGH = 0.2
MM_PER_IN = 25.4
# Game-manual values (inches): every value the repo cites from Competition Manual TU13, a Team Update, or an official
# FIRST field document (FAC, EFG). Allowed everywhere, in inches, millimeters, and meters. test_check_public.py checks
# that the table holds every inch value data/field.json's sources cite.
MANUAL_VALUES_IN = {
    0.4: "Competition Manual TU13 9.7, FLOWER lower ring height",
    1.0: "Competition Manual TU13 9.1, drawing tolerance",
    1.25: "Competition Manual TU13 9.7, backstop",
    2.0: "Competition Manual TU13 9.3, GARDEN width",
    2.79: "Competition Manual TU13 9.7, lower ring hole",
    2.8: "Competition Manual TU13 9.8, POLLEN diameter",
    3.25: "Competition Manual TU13 9.9, AprilTag size",
    3.55: "Competition Manual TU13 9.7, Retrieval Opening height",
    3.57: "Competition Manual TU13 9.7, Retrieval Opening depth",
    3.6: "Competition Manual TU13 9.8, NECTAR diameter",
    4.0: "Competition Manual TU13 9.7, FLOWER top opening diameter",
    11.0: "Competition Manual TU13 9.3 and FAC 3.4, LOADING ZONE depth",
    12.0: "Competition Manual TU13 9.6, CELL depth",
    14.0: "Competition Manual TU13 9.6, CELL opening height",
    18.8: "Competition Manual TU13 9.6, CELL spacing",
    20.0: "Competition Manual TU13 9.6, CELL opening width",
    21.5: "Competition Manual TU13 9.7, FLOWER top opening height",
    23.0: "Competition Manual TU13 9.3, LOADING ZONE and GARDEN length",
    24.0: "Competition Manual TU13 9.2, TILE size",
    30.6: "Team Update TU01 Figure 9-10, lowest point of the HIVE",
    38.95: "Competition Manual TU13 9.6, HIVE frame depth",
    43.95: "Competition Manual TU13 9.6, HIVE pivot axis height",
    49.46: "Competition Manual TU13 9.6, HIVE frame width",
    53.5: "FAC 1.13, up CELL lip height",
    144.0: "Competition Manual TU13 9.2, FIELD size",
}
# Robot, derived, and third-party numbers allowed only in named files and next to a named context: the first 16 hex
# digits of the SHA-256 of the number as written (sign and separators removed; `check_public.py --hash N` prints it)
# -> list of (path patterns, context, what the number is). Hashed, which keeps the literals out of the source. An entry
# applies only where the line, or one of the CONTEXT_LINES lines above it (the key of a JSON record), matches its
# context regex, so the same digits elsewhere in the file are still checked.
CONTEXT_LINES = 12
ALLOWED_IN_CONTEXT = {
    "fa5b8f34e3e73b62": [(("data/queen-bee.json", "data/carried.json", "*/config/generated/QbConfig.java",
                           "docs/config-report.md", "docs/design/CONFIG-GEN.md"),
                          r"floatDegAtMax|FLOAT_AT_MAX|float_matrix", "shooter.floatDegAtMax, a robot angle in degrees")],
    "abd961d36499067f": [(("docs/design/CONFIG-GEN.md",), r"release center C",
                          "the shooter release center, a robot coordinate")],
    "33c54ac64dfe9853": [(("*/game/FieldPoints.java",), r"seat|SEAT_FORWARD",
                          "the shovel seat's forward offset, robot geometry")],
    "dccc7cd1fa31e0da": [(("*/config/generated/FramesKnownAnswerTest.java", "docs/design/CONFIG-GEN.md",
                           "docs/design/PORT-MAP.md", "docs/design/TEST-PLAN.md"), r"in/s\^2|ACCEL_CAP",
                          "a drive acceleration cap in in/s^2")],
    "7c0cb0832e3b1c1d": [(("docs/design/SHOT-PHYSICS.md", "docs/design/TEST-PLAN.md", "docs/design/tools/s3_pulley.*"),
                          r"kg/m\^3|rho|RHO|densityKgM3|[Aa]ir density", "sea-level air density in kg/m^3")],
    "ef80179fdea00945": [(("docs/design/SHOT-PHYSICS.md", "docs/design/tools/s3_pulley.py"), r"synthetic|pinned design shot",
                          "the synthetic height gain of the pinned flight-model test shot (SHOT-PHYSICS.md 4.3)")],
    "13ab611754797ad7": [(("docs/design/ARCHITECTURE.md", "docs/design/CHANGES-2026-12-14.md",
                           "docs/design/LOCALIZATION.md"), r"(?m)^### \S+ Auto-spin|\*\*New \S+:\*\* the ledger|\S+ \(ledger\)",
                          "a section number (ARCHITECTURE.md, the auto-spin ledger)")],
    "038c616c58034ec5": [(("docs/design/PORT-MAP.md",), r"section \S+ in one Test Day",
                          "a section number (TEST-PLAN.md, Robot Check)")],
    "dc7cbdf6d44c8907": [(("docs/design/tools/s3_pulley.json",), r"POLLEN", "a calculated pulley-study result (s3_pulley.py)")],
    "d0f5e94685307ba7": [(("docs/design/tools/s3_pulley.json",), r"stored_J", "a calculated spin-up energy in J (s3_pulley.py)")],
    "d67807dfd7e91fd5": [(("*/config/generated/QbConfig.java", "data/queen-bee.json", "data/carried.json",
                           "docs/config-report.md", "docs/design/CONFIG-GEN.md", "docs/design/TEST-PLAN.md"),
                          r"turretSweepLimit|[Tt]urret sweep", "size.turretSweepLimit, a robot clearance in mm")],
    "c1ce024cfbdc4953": [(("*/config/generated/QbConfig.java",), r"TURRET_SWEEP_LIMIT",
                          "the same turret sweep limit in meters")],
    "dc763efc8d305c11": [(("docs/design/SHOT-PHYSICS.md", "docs/design/tools/s3_pulley.json"), r"tooth",
                          "a pulley's tooth outside diameter in mm (robot part)")],
    "660a575afc9ac1e2": [(("data/queen-bee.json", "docs/config-report.md"), r"mass\.module\.shooter|mass_g",
                          "mass.module.shooter, a robot mass in grams")],
    "b6b99d5f7c211880": [(("docs/design/SHOT-PHYSICS.md",), r"Lift bias at clScale", "a modeled shot miss in mm")],
    "30457533aa77f658": [(("docs/design/SHOT-PHYSICS.md",), r"Cd 0\.50 to 0\.40", "a modeled shot miss in cm")],
    "8b23043b44c705bd": [(("docs/design/SHOT-PHYSICS.md",), r"baseball lift", "a modeled shot miss in cm")],
    "6978e2340a850359": [(("docs/m0/handoffs-m0-config.md",), r"concept says 425 mm", "a robot release-height difference")],
    "8215a15eb585f7f6": [(("docs/research/simulators/tool-frc2026sim.md",), r"stops after \S+ s",
                          "a third-party simulator's run time")],
    "fe2d99fd74205c06": [(("docs/research/championship/source-2910.md",), r"camera is mounted|in, 0\)",
                          "another team's camera offset")],
    "8e2dc3250aa927a6": [(("docs/research/simulators/tool-ftc-sims.md",), r"kg/m\^2", "a third-party chassis density")],
    "c75faa3326cf14f1": [(("docs/research/simulators/tool-ftc-sims.md",), r"Neverest40", "a third-party motor constant")],
    "51ac36052c5a989a": [(("docs/research/simulators/tool-vendor-sim.md",), r"LIFECAM", "a third-party camera intrinsic")],
    "505ac9fa0c809318": [(("docs/research/simulators/tool-vendor-sim.md",), r"LL2_640_480", "a third-party camera intrinsic")],
    "2c7d5490e6050836": [(("docs/research/simulators/topic-motion.md",), r"in FTC field", "a third-party note's rounded field")],
    "99cc75eaa09f001b": [(("docs/research/simulators/topic-physics.md",), r"Ball\.\*\* Diameter", "an FRC ball diameter")],
    "5ef6fdf32513aa7c": [(("*/config/QbTuning.java", "*/config/TuningCeilingsTest.java", "data/carried.json",
                           "data/queen-bee.json", "docs/design/CONFIG-GEN.md", "docs/m0/M0-NOTES.md"),
                          r"GripForce|wheel|FULL_POWER_SPEED", "the drive wheel diameter in mm (a vendor part)")],
    "734d0759cdb4e0d0": [(("docs/design/LOCALIZATION.md",), r"camera yaw|sideways at", "a calculated camera-yaw blur in mm"),
                         (("docs/design/TEST-PLAN.md",), r"hard stop|encoder jumps", "a synthetic over-range lift reading")],
    "3346f2bbf6c34bd2": [(("docs/design/LOCALIZATION.md",), r"vertical window", "a calculated ball-center margin in mm"),
                         (("docs/design/PORT-MAP.md",), r"ball-center margin", "a calculated ball-center margin in mm")],
    "0a2d643bfd24a028": [(("docs/design/SHOT-PHYSICS.md",), r"47T|Belt 2", "a timing-belt length in mm (a vendor part)")],
}
# Third-party research notes (other teams' and FRC values, not Queen Bee values): every rule but the 3-digit ones.
FIELD_NUMBER_SKIP_PREFIXES = ("docs/research/",)
# The pinned Kinetic copy: reported, not failed (the fix is upstream in Kinetic, then a re-pin).
WARN_ONLY_PREFIXES = ("QueenBee/TeamCode/src/main/java/com/kinetic/",)
# FieldLab's byte copy of the pinned Kinetic copy (M2 G13): checked through its QueenBee twin.
FIELDLAB_KINETIC = "FieldLab/TeamCode/src/main/java/com/kinetic/"


def kinetic_twin(path):
    """The QueenBee Kinetic path a FieldLab Kinetic copy path mirrors, or None for any other path."""
    if path.startswith(FIELDLAB_KINETIC):
        return WARN_ONLY_PREFIXES[0] + path[len(FIELDLAB_KINETIC):]
    return None


def tracked_files(repo):
    out = subprocess.run(["git", "ls-files", "-z"], cwd=repo, capture_output=True, check=True).stdout
    return [p for p in out.decode("utf-8").split("\0") if p]


def approved_and_frozen(repo):
    try:
        with open(os.path.join(repo, "data", "decisions.json"), "r", encoding="utf-8") as f:
            ap = json.load(f).get("approval", {})
    except (OSError, ValueError):
        return False
    return bool(ap.get("cad_approved")) and bool(ap.get("design_frozen"))


def _is_workflow(path):
    return path.startswith(".github/workflows/")


def check_path(path, size, frozen):
    """Findings from the path and size alone: (line, message) pairs (line 0 = the whole file)."""
    found = []
    low = path.lower()
    name = low.rsplit("/", 1)[-1]
    if fnmatch.fnmatch(low, ROBOT_MODEL):
        if not frozen:
            found.append((0, "robot model before the CAD is approved and the design frozen (decision R1)"))
        elif size > ROBOT_MODEL_MAX_BYTES:
            found.append((0, "robot model over 20 MB"))
        return found
    if any(fnmatch.fnmatch(low, p) for p in FIELD_CAD_PATHS):
        found.append((0, "field CAD path (never in the repo)"))
    if any(fnmatch.fnmatch(name, p) for p in FIELD_CAD_NAMES):
        found.append((0, "field CAD or a model made from it (never in the repo)"))
    if low.endswith(MODEL_EXTENSIONS):
        found.append((0, "CAD or mesh file (%s)" % name.rsplit(".", 1)[-1]))
    if size > MAX_BYTES:
        found.append((0, "file is %.1f MB (limit 5 MB)" % (size / 1048576.0)))
    return found


def check_text(path, text):
    """Findings in a text file's lines: emails, local user paths, Kinetic requests naming the team."""
    found = []
    in_gaps = False
    for n, line in enumerate(text.split("\n"), 1):
        for m in EMAIL.finditer(line):
            if NOREPLY.match(m.group(0)) and _is_workflow(path):
                continue
            found.append((n, "email address"))
            break
        if LOCAL_PATH.search(line):
            found.append((n, "local user path"))
        if path == KINETIC_REQUESTS:
            if line.startswith("## "):
                in_gaps = line.strip() == "## Gaps"
            elif in_gaps and TEAM_WORDS.search(line):
                found.append((n, "Kinetic request names the team or the robot"))
    return found


def check_field_json(text):
    """data/field.json shape limits (CONFIG-GEN.md 5.7): at most 150 numbers, arrays of at most 8, no nesting."""
    found = []
    try:
        doc = json.loads(text)
    except ValueError as exc:
        return [(0, "data/field.json is not JSON (%s)" % exc)]
    total = 0
    for key, rec in (doc.get("values") or {}).items():
        v = rec.get("value") if isinstance(rec, dict) else rec
        if isinstance(v, list):
            if any(isinstance(x, (list, dict)) for x in v):
                found.append((0, "data/field.json %s: nested arrays (no polygons or meshes)" % key))
            if len(v) > FIELD_MAX_ARRAY:
                found.append((0, "data/field.json %s: %d numbers in one array (limit %d)" % (key, len(v),
                                                                                         FIELD_MAX_ARRAY)))
            total += len(v)
        elif isinstance(v, (int, float)) and not isinstance(v, bool):
            total += 1
    if total > FIELD_MAX_NUMBERS:
        found.append((0, "data/field.json holds %d numbers (limit %d)" % (total, FIELD_MAX_NUMBERS)))
    return found


def _significant(token):
    digits = token.lstrip("-").replace(".", "").strip("0")
    return len(digits)


def _forms(v):
    return (v, v / MM_PER_IN, v * MM_PER_IN, v / 1000.0)


def _cm_ft_forms(v):
    """v as millimeters or as inches, in centimeters and in feet."""
    return (v / 10.0, v * MM_PER_IN / 10.0, v / MM_PER_IN / 12.0, v / 12.0)


def _frame_shifts(v, half):
    """v itself, half of it, and (with the inventory's half field size) its corner-frame forms, in v's unit (mm)."""
    out = [v, v / 2.0]
    if half:
        out += [half + v, abs(half - v)] + ([2 * half - v] if v < 2 * half else [])
    return out


def inventory_dir(repo):
    """The local inventory folder beside the main checkout (a worktree finds it too), or None."""
    roots = [os.path.dirname(repo)]
    try:
        common = subprocess.run(["git", "rev-parse", "--path-format=absolute", "--git-common-dir"], cwd=repo,
                                capture_output=True, check=True).stdout.decode("utf-8").strip()
        roots.append(os.path.dirname(os.path.dirname(common)))
    except (OSError, subprocess.CalledProcessError):
        pass
    for root in roots:
        d = os.path.join(root, *INVENTORY_REL)
        if any(os.path.isfile(os.path.join(d, f)) for f in INVENTORY_FILES):
            return d
    return None


class Inventory(object):
    """The inventory's numbers in sorted lists: plain (every form of each 4+ digit number), frame (the corner-frame
    forms of those numbers), cm_ft (both, in centimeters and feet), key_mm and key_in (the named dimensions for the
    3-digit rule, unit-aware, with their corner-frame forms), plain_key_mm and plain_key_in (the named dimensions
    alone, in both units, for 3-digit integers), and the field size and half size (from FRAME_HALF) in mm, inches, and
    meters."""

    def __init__(self, plain, frame, size_mm=(), size_in=(), size_m=(), cm_ft=(), key_mm=(), key_in=(),
                 plain_key_mm=(), plain_key_in=()):
        self.plain = plain
        self.frame = frame
        self.size_mm = sorted(size_mm)
        self.size_in = sorted(size_in)
        self.size_m = sorted(size_m)
        self.cm_ft = sorted(cm_ft)
        self.key_mm = sorted(key_mm)
        self.key_in = sorted(key_in)
        self.plain_key_mm = sorted(plain_key_mm)
        self.plain_key_in = sorted(plain_key_in)


def _key_numbers(text):
    """The named dimensions in an inventory Markdown file: (millimeters, inches). 4+ significant digits, or 3 when the
    unit is written after the number."""
    mm, inch = set(), set()
    for m in DECIMAL.finditer(text):
        unit = KEY_UNIT.match(text, m.end())
        if _significant(m.group(0)) < (3 if unit else MIN_SIGNIFICANT):
            continue
        (inch if unit and unit.group(1) == "in" else mm).add(abs(float(m.group(0))))
    return mm, inch


def load_inventory(folder):
    """The Inventory read from the folder; None when there is no inventory."""
    if not folder:
        return None
    raw = set()
    key_mm, key_in = set(), set()
    half = None
    found = False
    for name in INVENTORY_FILES:
        path = os.path.join(folder, name)
        if not os.path.isfile(path):
            continue
        found = True
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            text = f.read()
        m = FRAME_HALF.search(text)
        if m and half is None:
            half = float(m.group(1))
        if name.endswith(".json"):
            try:
                tokens = list(_json_tokens(json.loads(text)))
            except ValueError:
                tokens = [m.group(0) for m in DECIMAL.finditer(text)]
        else:
            tokens = [m.group(0) for m in DECIMAL.finditer(text)]
        for token in tokens:
            if _significant(token) >= MIN_SIGNIFICANT:
                raw.add(abs(float(token)))
        if name in KEY_FILES:
            mm, inch = _key_numbers(text)
            key_mm |= mm
            key_in |= inch
    if not found:
        return None
    plain = set()
    frame = set()
    cm_ft = set()
    for v in raw:
        plain.update(_forms(v))
        cm_ft.update(_cm_ft_forms(v))
        for w in _frame_shifts(v, half)[1:]:
            frame.update(_forms(w))
            cm_ft.update(_cm_ft_forms(w))
    named_mm = set()
    for v in key_mm | set(x * MM_PER_IN for x in key_in):
        named_mm.update(_frame_shifts(v, half))
    named_in = set(x / MM_PER_IN for x in named_mm) | key_in
    plain_mm = key_mm | set(x * MM_PER_IN for x in key_in)
    sizes = (half, 2 * half) if half else ()
    return Inventory(sorted(plain), sorted(frame), sizes, [x / MM_PER_IN for x in sizes], [x / 1000.0 for x in sizes],
                     cm_ft, named_mm, named_in, plain_mm, set(x / MM_PER_IN for x in plain_mm))


def _json_tokens(node):
    """The decimal numbers in an inventory JSON document as written, skipping SKIP_JSON_KEYS."""
    if isinstance(node, dict):
        for k, v in node.items():
            if k not in SKIP_JSON_KEYS:
                yield from _json_tokens(v)
    elif isinstance(node, list):
        for v in node:
            yield from _json_tokens(v)
    elif isinstance(node, float):
        yield repr(node)
    elif isinstance(node, str):
        for m in DECIMAL.finditer(node):
            yield m.group(0)


def _near(sorted_values, x, half):
    i = bisect.bisect_left(sorted_values, x - half)
    return i < len(sorted_values) and sorted_values[i] <= x + half


MANUAL_FORMS = sorted(f for m in MANUAL_VALUES_IN for f in (m, m * MM_PER_IN, m * MM_PER_IN / 1000.0))


def number_hash(token):
    """The ALLOWED_IN_CONTEXT key of a number as written (sign and separators removed)."""
    return hashlib.sha256(token.encode("ascii")).hexdigest()[:16]


def _allowed_in_context(path, token, lines, n):
    """True when token on line n (1-based) of lines is allowed there: an ALLOWED_IN_CONTEXT entry for its hash whose
    path and context match."""
    entries = ALLOWED_IN_CONTEXT.get(number_hash(token), ())
    if not entries:
        return False
    window = "\n".join(lines[max(0, n - 1 - CONTEXT_LINES):n])
    return any(any(fnmatch.fnmatch(path, p) for p in paths) and re.search(context, window)
               for paths, context, _ in entries)


def _plain(token):
    """A scientific-notation token as the plain decimal it stands for, keeping its precision ("1.250e-3" ->
    "0.001250"); other tokens unchanged."""
    if "e" not in token and "E" not in token:
        return token
    text = format(decimal.Decimal(token), "f")
    return text if "." in text else text + ".0"


def _unit(line, end):
    """The length unit written right after position end (mm, cm, m, in, ft), or None."""
    m = UNIT_AFTER.match(line, end)
    if not m:
        return None
    u = m.group(1) or m.group(2)
    return UNIT_NAMES.get(u, u)


def _match(token, inventory, research, unit=None):
    """The reason a decimal token (sign and separators removed) is an inventory number, or None. unit: the length unit
    written after the token, if any (a unit lets 4 significant digits match in the corner frame, cm and ft forms, and
    3-digit roundings of the named dimensions)."""
    sig = _significant(token)
    x = float(token)
    half = 0.5 * 10.0 ** -len(token.split(".")[1]) + 1e-12
    if _near(MANUAL_FORMS, x, half):
        return None
    if sig >= MIN_SIGNIFICANT and _near(inventory.plain, x, half):
        return "as written"
    if unit in ("cm", "ft") and sig >= MIN_SIGNIFICANT and _near(inventory.cm_ft, x, half):
        return "in %s" % unit
    if (sig >= MIN_SIGNIFICANT_FRAME or (unit and sig >= MIN_SIGNIFICANT)) and _near(inventory.frame, x, half):
        return "in the corner frame"
    if sig >= 3 and any(_near(s, x, half) for s in (inventory.size_mm, inventory.size_in, inventory.size_m)):
        return "the field size"
    if sig == 3 and not research and _near_key(inventory, unit, x, half):
        return "a 3-digit rounding of a named dimension"
    return None


def _near_plain_key(inventory, unit, x):
    """x (an integer in unit) is the nearest-unit rounding of a named dimension itself (not its corner-frame forms:
    integers are too coarse for those) that is not already a whole number in that unit (a round 100 mm says nothing
    about where it came from)."""
    if unit == "in":
        values, scale = inventory.plain_key_in, 1.0
    else:
        values, scale = inventory.plain_key_mm, {"mm": 1.0, "cm": 10.0, "m": 1000.0}[unit]
    i = bisect.bisect_left(values, (x - 0.5) * scale)
    while i < len(values) and values[i] <= (x + 0.5) * scale:
        v = values[i] / scale
        if abs(v - round(v)) >= ROUND_ENOUGH:
            return True
        i += 1
    return False


def _near_key(inventory, unit, x, half):
    """x (in unit) is within half of a named dimension (the 3-digit rule)."""
    scale = {"mm": 1.0, "cm": 10.0}.get(unit)
    if scale:
        return _near(inventory.key_mm, x * scale, half * scale)
    return unit == "in" and _near(inventory.key_in, x, half)


def _match_integer(token, line, end, inventory, research=False):
    """The reason an integer token is an inventory number, or None: the field size, 4+ digits with a unit, or 3 digits
    with a unit that round a named dimension."""
    x = float(token)
    unit = _unit(line, end)
    if _near(inventory.size_mm, x, 0.5) or (unit == "in" and _near(inventory.size_in, x, 0.5)):
        return "the field size"
    if len(token) == 3 and not research and not _near(MANUAL_FORMS, x, 0.5):
        u = unit if unit in ("mm", "cm", "m") else ("in" if INCH_UNIT_3.match(line, end) else None)
        if u and _near_plain_key(inventory, u, x):
            return "a 3-digit integer rounding of a named dimension"
    # "in" and a double quote after an integer are too often a preposition or a closing quote ("1678 in 2024").
    spelled = UNIT_AFTER.match(line, end)
    if spelled and (spelled.group(1) == "in" or spelled.group(2) == '"'):
        unit = None
    if not unit or _near(MANUAL_FORMS, x, 0.5):
        return None
    if len(token) >= MIN_SIGNIFICANT_INTEGER:
        lists = (inventory.cm_ft,) if unit in ("cm", "ft") else (inventory.plain, inventory.frame)
        if any(_near(v, x, 0.5) for v in lists):
            return "an integer rounding"
    return None


def check_field_numbers(text, inventory, path=""):
    """Lines holding an inventory number (module docstring: the forms and precisions checked) that is not a manual
    value or a scoped coincidence. One finding per line."""
    found = []
    research = path.startswith(FIELD_NUMBER_SKIP_PREFIXES)
    csv = path.lower().endswith((".csv", ".tsv"))
    lines = text.split("\n")
    for n, line in enumerate(lines, 1):
        matches = list(NUMBER.finditer(line)) + list(SCIENTIFIC.finditer(line)) + \
            ([] if csv else list(THOUSANDS.finditer(line)))
        hit = None
        for m in matches:
            token = m.group(0).lstrip("-").replace(",", "")
            if _allowed_in_context(path, token, lines, n):
                continue
            why = _match(_plain(token), inventory, research, _unit(line, m.end()))
            if why:
                hit = (token, why)
                break
        if hit is None:
            for m in INTEGER.finditer(line):
                if _allowed_in_context(path, m.group(0), lines, n):
                    continue
                why = _match_integer(m.group(0), line, m.end(), inventory, research)
                if why:
                    hit = (m.group(0), why)
                    break
        if hit:
            found.append((n, "number %s matches the local field CAD inventory (%s; game-manual values only; "
                             "docs/FIELD-MEASURE.md)" % hit))
    return found


def _text(data):
    """The text of a file's bytes, or None for a binary file."""
    if b"\0" in data[:8192]:
        return None
    return data.decode("utf-8", errors="replace").replace("\r\n", "\n")


def _scan_text(path, text, inventory, warnings, twin_equal=None):
    """Findings in one file's text. twin_equal applies to FieldLab's Kinetic copy only: True skips the number check
    (the byte-equal QueenBee file is checked), False turns its numbers into warnings and adds one warning."""
    found = check_text(path, text)
    if path == "data/field.json":
        found += check_field_json(text)
    twin = kinetic_twin(path)
    if twin is not None:
        if not twin_equal and warnings is not None:
            warnings.append("%s: FieldLab Kinetic copy differs from %s (never edit it; run python tools/kinetic/pin.py "
                            "--copy-fieldlab)" % (path, twin))
            if inventory:
                warnings += ["%s:%d: %s (FieldLab Kinetic copy that differs from QueenBee's)" % (path, line, msg)
                             for line, msg in check_field_numbers(text, inventory, path)]
        return found
    if inventory:
        numbers = check_field_numbers(text, inventory, path)
        if numbers and path.startswith(WARN_ONLY_PREFIXES) and warnings is not None:
            warnings += ["%s:%d: %s (pinned Kinetic copy: a Kinetic upstream item, filed in %s; never edit the copy, "
                         "re-pin once Kinetic fixes it)" % (path, line, msg, KINETIC_REQUESTS) for line, msg in numbers]
        else:
            found += numbers
    return found


def staged_differs(repo):
    """Tracked paths whose staged copy differs from the working copy (git diff, index against working tree)."""
    out = subprocess.run(["git", "diff", "--name-only", "-z"], cwd=repo, capture_output=True, check=True).stdout
    return set(p for p in out.decode("utf-8").split("\0") if p)


def staged_bytes(repo, path):
    try:
        return subprocess.run(["git", "show", ":" + path], cwd=repo, capture_output=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        return None


def _read(full):
    try:
        with open(full, "rb") as f:
            return f.read()
    except OSError:
        return None


def scan(repo, paths, inventory=None, warnings=None, staged=()):
    """All findings as 'path:line: message' strings. With an inventory, also the field-number check; findings in the
    pinned Kinetic copy go to warnings (a list) instead. Paths in staged are also scanned as staged (the index), so a
    number removed only from the working copy is still caught before it is committed."""
    frozen = approved_and_frozen(repo)
    out = []
    for path in paths:
        full = os.path.join(repo, *path.split("/"))
        found = []
        textual = not path.lower().endswith(BINARY_EXTENSIONS + MODEL_EXTENSIONS)
        twin = kinetic_twin(path)
        if os.path.isfile(full):
            found += check_path(path, os.path.getsize(full), frozen)
            # Text files over the size limit are still scanned for addresses and paths (M0 review m9).
            if textual:
                data = _read(full)
                text = _text(data)
                if text is not None:
                    equal = twin is not None and data == _read(os.path.join(repo, *twin.split("/")))
                    found += _scan_text(path, text, inventory, warnings, equal)
        if path in staged:
            data = staged_bytes(repo, path)
            if data is not None:
                more = check_path(path, len(data), frozen)
                text = _text(data) if textual else None
                if text is not None:
                    equal = twin is not None and data == staged_bytes(repo, twin)
                    more += _scan_text(path, text, inventory, warnings, equal)
                found += [(line, msg + " (staged copy)") for line, msg in more if (line, msg) not in found]
        for line, msg in found:
            out.append("%s:%d: %s" % (path, line, msg) if line else "%s: %s" % (path, msg))
    return out


def _git(repo, *args):
    return subprocess.run(["git"] + list(args), cwd=repo, capture_output=True, check=True).stdout


def commit_paths(repo, commit):
    """The paths a commit adds or changes (against its first parent; every path for a root commit)."""
    parents = _git(repo, "rev-list", "--parents", "-n", "1", commit).decode("utf-8").split()[1:]
    if parents:
        out = _git(repo, "diff", "--name-only", "-z", "--no-renames", "--diff-filter=d", parents[0], commit)
    else:
        out = _git(repo, "diff-tree", "--root", "-r", "--name-only", "-z", "--no-commit-id", commit)
    return [p for p in out.decode("utf-8").split("\0") if p]


def scan_commits(repo, revs, inventory=None, warnings=None):
    """Findings in every commit of `git rev-list revs` (the commits a push would send), each file as that commit holds
    it, as 'commit path:line: message' strings; and the number of commits scanned."""
    frozen = approved_and_frozen(repo)
    commits = _git(repo, "rev-list", *revs).decode("utf-8").split()
    out = []
    for commit in commits:
        short = commit[:7]
        for path in commit_paths(repo, commit):
            try:
                data = _git(repo, "cat-file", "blob", "%s:%s" % (commit, path))
            except subprocess.CalledProcessError:
                continue  # a submodule entry, not a blob
            found = check_path(path, len(data), frozen)
            text = None if path.lower().endswith(BINARY_EXTENSIONS + MODEL_EXTENSIONS) else _text(data)
            kept = []
            if text is not None:
                twin = kinetic_twin(path)
                equal = False
                if twin is not None:
                    try:
                        equal = data == _git(repo, "cat-file", "blob", "%s:%s" % (commit, twin))
                    except subprocess.CalledProcessError:
                        equal = False
                found += _scan_text(path, text, inventory, kept, equal)
            if warnings is not None:
                warnings += ["%s %s" % (short, w) for w in kept]
            for line, msg in found:
                out.append("%s %s:%d: %s" % (short, path, line, msg) if line else "%s %s: %s" % (short, path, msg))
    return out, len(commits)


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    if args and args[0] == "--hash":
        for token in args[1:]:
            print("%s %s" % (number_hash(token.lstrip("-").replace(",", "")), token))
        return 0
    commits = bool(args) and args[0] == "--commits"
    if commits and len(args) < 2:
        print("usage: check_public.py --commits REV ...  (git rev-list arguments, for example origin/main..HEAD)")
        return 2
    inventory = load_inventory(inventory_dir(REPO))
    if inventory is None:
        print("check_public: field-number check skipped (no local field inventory)")
    warnings = []
    if commits:
        findings, count = scan_commits(REPO, args[1:], inventory, warnings)
        scanned = "%d commits scanned" % count
    else:
        paths = [a.replace("\\", "/") for a in args] if args else tracked_files(REPO)
        findings = scan(REPO, paths, inventory, warnings, set() if args else staged_differs(REPO))
        scanned = "%d files scanned" % len(paths)
    for w in dict.fromkeys(warnings):
        print("warning: " + w)
    for f in findings:
        print(f)
    if findings:
        print("check_public: %d finding(s) in %s" % (len(findings), scanned))
        return 1
    print("check_public: clean (%s)" % scanned)
    return 0


if __name__ == "__main__":
    sys.exit(main())
