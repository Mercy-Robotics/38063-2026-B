"""Write every generated config file from the committed data/*.json (no CAD needed).

    python tools/qbdata/emit.py              # writes the generated files
    python tools/qbdata/emit.py --check      # writes nothing; exit 1 if any generated file differs (C1)
    python tools/qbdata/emit.py --approved   # also runs the approval gate (C20) as if cad_approved were true

Exit 0 ok; 1 a check failed (the message names its id) or, with --check, a file differs. Generated files carry no date,
so unchanged inputs give unchanged bytes. In kinetic.project.json only the keys emit owns are written.
"""

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import common  # noqa: E402
import devices  # noqa: E402
import extract  # noqa: E402
import manifest  # noqa: E402
import posemath  # noqa: E402
import schema  # noqa: E402

PKG = "org.firstinspires.ftc.teamcode.config.generated"
MAIN_DIR = "QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/generated"
TEST_DIR = "QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/config/generated"
OUT_FILES = {
    "QbConfig": MAIN_DIR + "/QbConfig.java",
    "Ports": MAIN_DIR + "/Ports.java",
    "ClearanceMap": MAIN_DIR + "/ClearanceMap.java",
    "FieldConfig": MAIN_DIR + "/FieldConfig.java",
    "GoldenPoses": TEST_DIR + "/GoldenPoses.java",
    "xml": "QueenBee/robot-config/QueenBee.xml",
    "hardware": "docs/HARDWARE.md",
    "report": "docs/config-report.md",
    "project": "QueenBee/TeamCode/src/main/assets/kinetic/kinetic.project.json",
}
DATA_FILES = ["queen-bee.json", "carried.json", "decisions.json", "measured.json", "field.json", "fieldlab.json"]
G0 = 9.80665
QBCONFIG_MAX_LINES = 3000

# unit -> list of (suffix, converter); a suffix without a leading "_" replaces the name (used with an empty base).
UNITS = {
    "mm": [("_M", lambda v: round(v / 1000.0, 12))],
    "deg": [("_RAD", math.radians), ("_DEG", float)],
    "g": [("_KG", lambda v: round(v / 1000.0, 12))],
    "accel_g": [("_MPS2", lambda v: round(v * G0, 12)), ("_G", float)],
    "count": [("", lambda v: int(v) if float(v).is_integer() else float(v))],
    "ratio": [("", float)],
    "rpm": [("_RAD_PER_S", lambda v: v * 2.0 * math.pi / 60.0), ("_RPM", float)],
    "count/deg": [("COUNTS_PER_DEG", float), ("COUNTS_PER_RAD", lambda v: v * 180.0 / math.pi)],
    "count/mm": [("COUNTS_PER_M", lambda v: v * 1000.0)],
    "m/s": [("_MPS", float)],
    "mm/s": [("_MPS", lambda v: round(v / 1000.0, 12))],
    "s": [("_S", float)],
    "kg_m2": [("_KG_M2", float)],
    "V": [("_V", float)],
    "deg/s": [("_RAD_PER_S", math.radians), ("_DEG_PER_S", float)],
    "unit": [("", float)],
    "servo": [("", float)],
    "text": [("", str)],
    "enum": [("", str)],
    "variant": [("", str)],
    "bool": [("", bool)],
}

CLASS_DOCS = {
    "Frame": "Frames. Robot frame: floor, footprint center, +x forward (intake), +y left, +z up. "
             "Turret frame: the robot frame turned by theta about the turret axis and raised by the lift. Read by "
             "RobotGeometry, FieldFrames.",
    "Size": "Robot size and the rule boxes (R102, R105). Robot frame. Read by KineticSetup (extents), Footprint, "
            "invariants.",
    "Mass": "Mass and center of mass (CAD, not yet weighed). Robot frame. Read by the sim, tip checks.",
    "Drive": "Mecanum drive: wheels, belts, motor, user acceleration ceilings, tip thresholds. Robot frame. Read by "
             "MecanumMath, the sim, TuningCeilingsTest.",
    "Odometry": "Pinpoint and its two pods. Robot frame. Read by the Pinpoint setup and LOCALIZATION.",
    "Imu": "Control Hub IMU orientation. Read by the IMU setup.",
    "Turret": "Turret: 176T MOD 0.8 ring, two continuous servos, hard stops at +/-200 deg (the -200 deg stop is the "
              "ZERO stop). AXIS is in the ROBOT frame; every other point is in the TURRET frame. Read by Turret, "
              "TurretZero, TurretRehome, RobotGeometry, ClearanceClamp.",
    "Shooter": "Shooter: flywheel, main shaft, floating top roller. Points: TURRET frame (x, z at lift 0). Read by the "
               "launch model and RobotGeometry.",
    "Hood": "Hood: 45 to 80 deg between hard stops. Read by Hood, the shot solver, TuningCeilingsTest.",
    "ShotGeometry": "Release tables per ball: hood 45 to 80 deg in 1 deg steps. Points: "
                    "TURRET frame at lift 0. LAYOUT, est. Read by the shot solver and RobotGeometry.",
    "Limelight": "Limelight 3A on shooter plate L (decision 8b). Points: TURRET frame at lift 0. LENS uses the user's "
                 "fixed 100 mm lateral offset (decision 8b); the CAD lens is at 95.0 mm (a note, check C13). Read by "
                 "CameraChain, RobotGeometry.",
    "Webcam": "Front UVC webcam. Robot frame. Read by the webcam pipeline.",
    "Lift": "Lift: 150 mm between hard stops. Read by Lift, ClearanceClamp, TuningCeilingsTest.",
    "Indexer": "Indexer: lane, column, gate crank, S2 beam. Robot frame. Read by IndexMachine, the sim.",
    "Intake": "Intake roller, S3. Robot frame. Read by Intake, the sim.",
    "Shovel": "FLOWER shovel v2: full robot width, front-corner pivots, FLOWER ONLY, never a floor scoop (the user, "
              "2026-12-13). Every value is a v1 placeholder [WAIT SHOVEL-SPEC-v2]. Read through ShovelIO by Shovel "
              "and ShovelMachine.",
    "WallSensors": "Four wall distance sensors on the side midlines: lens points, ray directions, insets. Robot frame. "
                   "Read by WallUpdate, RobotGeometry.",
    "Lights": "Driver LED. Read by Lights.",
    "Directions": "Motor, servo, encoder, and pod directions (data/measured.json; until measured, the conventional "
                  "defaults flagged verify). Never tuned live.",
    "Meta": "Facts about this config for HealthReport, the log header, and Robot Check.",
}

FIELD_SHAPES = {
    "flower.redWallAxis": ("X", "Y"),
    "flower.audienceAxis": ("X", "Y"),
    "hive.tagRowUp": ("OUT", "Z"),
    "hive.tagRowDown": ("OUT", "Z"),
    "zone.loadingRed": ("X_MIN", "X_MAX", "Y_MIN", "Y_MAX"),
    "zone.gardenRed": ("X_MIN", "X_MAX", "Y_MIN", "Y_MAX"),
    "tag.idFirst": ("RED_REAR", "RED_AUDIENCE", "BLUE_AUDIENCE", "BLUE_REAR"),
    "tag.offsetAlong": ("INNER", "OUTER"),
}


class EmitError(Exception):
    pass


# ------------------------------------------------------------------------------------------------ helpers


def upper_snake(name):
    out = []
    for i, ch in enumerate(name):
        prev = name[i - 1] if i > 0 else ""
        nxt = name[i + 1] if i + 1 < len(name) else ""
        if ch.isupper() and i > 0 and (prev.islower() or prev.isdigit() or (prev.isupper() and nxt.islower())):
            out.append("_")
        out.append(ch.upper())
    return "".join(out).replace(".", "_")


def jlit(v):
    """A Java literal that parses to exactly the Python value."""
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int):
        return str(v)
    if isinstance(v, float):
        if v != v or v in (float("inf"), float("-inf")):
            raise EmitError("non-finite value")
        r = repr(v)
        if "e" not in r and "." not in r:
            r += ".0"
        return r
    if isinstance(v, str):
        return '"' + v.replace("\\", "\\\\").replace('"', '\\"') + '"'
    raise EmitError("no Java literal for %r" % (v,))


def jtype(v):
    if isinstance(v, bool):
        return "boolean"
    if isinstance(v, int):
        return "int"
    if isinstance(v, float):
        return "double"
    return "String"


def fmt_cad(v, unit):
    if isinstance(v, list):
        return "(" + ", ".join(fmt_cad(x, unit) for x in v) + ")"
    if isinstance(v, float):
        return repr(v)
    return str(v)


def doc_escape(text):
    return text.replace("*/", "* /").replace("<", "&lt;").replace(">", "&gt;")


def header(kind, inputs_line, config_hash):
    c = "//" if kind == "java" else ""
    lines = [
        "GENERATED by tools/qbdata/emit.py from data/queen-bee.json, carried.json, decisions.json, measured.json,",
        "field.json, and fieldlab.json. Do not edit: change the data or the CAD, then run python tools/qbdata/emit.py.",
        inputs_line,
        "CONFIG_HASH %s." % config_hash,
    ]
    if kind == "java":
        return "\n".join(c + " " + l for l in lines) + "\n"
    return lines


# ------------------------------------------------------------------------------------------------ load and merge


def load_all(data_dir):
    docs = {}
    for name in DATA_FILES:
        path = os.path.join(data_dir, name)
        if not os.path.isfile(path):
            raise EmitError("missing data/%s" % name)
        docs[name] = common.load_json(path)
    errors = schema.validate_all(docs)
    if errors:
        raise EmitError("schema:\n  " + "\n  ".join(errors))
    return docs


def input_hashes(data_dir):
    return {name: common.sha256_text_file(os.path.join(data_dir, name))[:12] for name in DATA_FILES}


def check_c2(docs, data_dir):
    qb = docs["queen-bee.json"]
    errors = []
    if qb["inputs"]["carried_sha256"] != common.sha256_text_file(os.path.join(data_dir, "carried.json")):
        errors.append("C2: carried.json changed since the last extract: run extract.py locally (it checks the "
                      "witnesses)")
    for name in ("manifest", "devices", "posemath", "derive"):
        now = common.sha256_text_file(os.path.join(common.HERE, name + ".py"))
        if qb["generator"].get(name + "_sha256") != now:
            errors.append("C2: %s.py changed since the last extract: run extract.py locally" % name)
    return errors


def decision_values(docs):
    """Decision-only records (no CAD source) from decisions.json, status FINAL."""
    out = {}
    dec = docs["decisions.json"]["decisions"]
    for r in manifest.RECORDS:
        if r["kind"] != "decision":
            continue
        did = r["src"][0]
        if did not in dec or r["key"] not in dec[did]["values"]:
            raise EmitError("decision %s has no value for %s" % (did, r["key"]))
        value, unit = dec[did]["values"][r["key"]]
        if unit != r["unit"]:
            raise EmitError("decision %s: %s unit %s, manifest %s" % (did, r["key"], unit, r["unit"]))
        out[r["key"]] = dict(value=value, status="FINAL", flags=[], unit=unit, frame=r["frame"],
                             source={"kind": "decision", "id": did, "date": dec[did]["date"]})
    return out


def merge(docs):
    """Layer merge: measured over CAD over carried; decisions must agree (C7); derived values are
    recomputed from the merged inputs. Returns (values, problems, warnings)."""
    qb = docs["queen-bee.json"]
    problems, warnings = [], []
    values = {}
    for k, rec in qb["values"].items():
        if rec["source"]["kind"] == "derived":
            continue
        values[k] = dict(rec)
    interim = docs["decisions.json"].get("interim", {})
    for k, rec in values.items():
        if rec.get("status") == "CONFLICT":
            if k not in interim:
                problems.append("C7: %s is CONFLICT with no interim value in decisions.json" % k)
                continue
            rec["value"] = interim[k]["value"]
            rec["interim"] = interim[k]["why"]
    measured = docs["measured.json"]["values"]
    for k, m in sorted(measured.items()):
        if k.startswith("directions."):
            continue
        if k not in values:
            problems.append("C6: measured %s has no config record" % k)
            continue
        cad = values[k]
        if not _within_tolerance(m["value"], cad["value"], m["unit"]):
            if "ack_cad" not in m:
                problems.append("C6: %s measured %r against CAD %r (outside tolerance) with no ack_cad"
                                % (k, m["value"], cad["value"]))
            elif not common.is_close(m["ack_cad"], cad["value"], 1e-6):
                problems.append("C6: %s measured %r against CAD %r, but the CAD is now %r: re-measure or update "
                                "ack_cad" % (k, m["value"], m["ack_cad"], cad["value"]))
        values[k] = dict(cad, value=m["value"], status="MEASURED", flags=[],
                         source={"kind": "measured", "date": m.get("date"), "method": m.get("method"),
                                 "cad": cad["value"]})
    dvals = decision_values(docs)
    extract.compute_derived(values, decision_values=dvals, strict=True)
    # C7: every decision value agrees with the winning source.
    for did, d in sorted(docs["decisions.json"]["decisions"].items()):
        for k, (dv, unit) in sorted(d["values"].items()):
            rec = values.get(k)
            if rec is None:
                problems.append("C7: decision %s names %s, which has no config record" % (did, k))
                continue
            if rec["source"]["kind"] == "decision":
                continue
            if not common.is_close(rec["value"], dv, 1e-9):
                rec["status"] = "CONFLICT"
                problems.append("C7: %s: %s %r, decision %s %r" % (k, rec["source"]["kind"], rec["value"], did, dv))
    variants = qb.get("variants")
    if variants is None:
        warnings.append("C7 (variants): queen-bee.json has no CAD variants (snapshot mode); decided: %s"
                        % ", ".join("%s=%s" % kv for kv in sorted(docs["decisions.json"]["variants"].items())))
    else:
        for name, dv in sorted(docs["decisions.json"]["variants"].items()):
            if variants.get(name) != dv:
                problems.append("C7: CAD variant %s default %r, decided %r" % (name, variants.get(name), dv))
    # Directions: measured or the conventional default (verify).
    for k, default in manifest.DIRECTION_DEFAULTS.items():
        if k in measured:
            values[k] = dict(value=measured[k]["value"], status="MEASURED", flags=[], unit="enum", frame=None,
                             source={"kind": "measured", "date": measured[k].get("date")})
        else:
            values[k] = dict(value=default, status="LAYOUT", flags=["verify"], unit="enum", frame=None,
                             source={"kind": "default", "note": "conventional default until measured (Robot Check)"})
    return values, problems, warnings


def _within_tolerance(a, b, unit):
    if isinstance(a, list):
        return all(_within_tolerance(x, y, unit) for x, y in zip(a, b))
    if not isinstance(a, (int, float)) or not isinstance(b, (int, float)):
        return a == b
    if unit == "mm":
        return abs(a - b) <= 2.0
    if unit == "deg":
        return abs(a - b) <= 1.0
    return abs(a - b) <= 0.02 * max(abs(b), 1e-9)


# ------------------------------------------------------------------------------------------------ invariants


def invariants(values, ports, field):
    """The early Python copy of QbConfigInvariantsTest. Returns (errors, approval_warnings)."""
    v = lambda k: values[k]["value"]  # noqa: E731
    e, appr = [], []

    def need(cond, msg):
        if not cond:
            e.append(msg)
    need(v("turret.idleTrackLimit") < v("turret.softLimit") < v("turret.hardStop"),
         "I1: turret idle %r < soft %r < hard %r" % (v("turret.idleTrackLimit"), v("turret.softLimit"),
                                                     v("turret.hardStop")))
    need(v("turret.zeroStop") == -v("turret.hardStop"), "I1: zero stop %r != -hard stop" % v("turret.zeroStop"))
    need(v("hood.stopLow") <= v("hood.softLow") < v("hood.softHigh") <= v("hood.stopHigh"), "I2: hood limits")
    need(0.0 <= v("lift.softLow") < v("lift.softHigh") <= v("lift.travel"), "I3: lift limits")
    need(abs(v("turret.ratio") - v("turret.ringTeeth") / v("turret.pinionTeeth")) < 1e-12, "I4: turret ratio")
    need(abs(v("hood.ratio") - v("hood.sectorPitchRadius") / (v("hood.pinionPitchDiameter") / 2.0)) < 1e-12,
         "I4: hood ratio")
    need(abs(v("intake.rollerRatio") - v("intake.rollerTeeth") / v("intake.jackshaftTeeth")) < 1e-12,
         "I4: intake ratio")
    need(abs(v("shooter.mainPerMotor") - v("shooter.motorPulleyTeeth") / v("shooter.mainPulleyTeeth")) < 1e-12,
         "I4: flywheel main per motor")
    need(abs(v("shooter.rollerPerMain") * v("shooter.rollerDiameter") / v("shooter.mainWheelDiameter")
             - v("shooter.surfaceRatio")) <= 0.005, "I4: roller surface ratio")
    need(abs(v("turret.countsPerDeg") - v("turret.encoderCountsPerRev") * v("turret.ratio") / 360.0) < 1e-9,
         "I5: turret counts per deg")
    need(abs(v("lift.countsPerMm") - v("lift.motorCountsPerRev") / v("lift.mmPerPulleyTurn")) < 1e-9,
         "I5: lift counts per mm")
    need(v("shooter.mainCountsPerRev") == round(v("shooter.motorCountsPerRev") * v("shooter.mainPulleyTeeth")
                                                / v("shooter.motorPulleyTeeth")), "I5: flywheel main counts")
    cube = v("size.ruleStartCube") - v("size.ruleClearance")
    need(all(x <= cube + 1e-9 for x in v("size.startBox")), "I6: start box %r over %r" % (v("size.startBox"), cube))
    need(v("size.playLength") <= v("size.ruleMaxLength") and v("size.playWidth") <= v("size.ruleMaxWidth")
         and v("size.playHeight") <= v("size.ruleMaxHeight"), "I7: in-play size")
    need(v("size.turretSweepRadius") <= v("size.turretSweepLimit"), "I8: turret sweep radius")
    fl, bl, fr, br = v("drive.wheelFL"), v("drive.wheelBL"), v("drive.wheelFR"), v("drive.wheelBR")
    need(fl[0] == fr[0] and bl[0] == br[0] and fl[1] == -fr[1] and bl[1] == -br[1], "I9: wheels mirror in y")
    pc = v("drive.patternCenter")
    need(abs(pc[0] - (fl[0] + bl[0] + fr[0] + br[0]) / 4.0) < 1e-9 and abs(pc[1]) < 1e-9, "I9: pattern center")
    need(v("odometry.xPodOffset") == v("odometry.podForwardCenter")[1]
         and v("odometry.yPodOffset") == v("odometry.podStrafeCenter")[0], "I10: pod offsets")
    used = {}
    for p in ports:
        for n in range(p["port"], p["port_hi"] + 1):
            slot = (p["hub"], p["kind"], n)
            if slot in used:
                e.append("I11: %s %s %d used twice (%s and %s)" % (p["hub"], p["kind"], n, used[slot], p["cable"]))
            used[slot] = p["cable"]
    rel = release_tables(values)
    for ball in ("POLLEN", "NECTAR"):
        rows = rel[ball]
        elev = [r[1] for r in rows]
        need(all(b > a for a, b in zip(elev, elev[1:])), "I12: %s release table not strictly increasing" % ball)
        diam = field["piece.%sDiameter" % ball.lower()]["value"]
        need(all(r[4] <= diam - 1.0 for r in rows), "I12: %s gap must be at least 1 mm under the ball" % ball)
    need(all(abs(r[1] - r[0]) <= 0.5 for r in rel["POLLEN"]), "I12: POLLEN within 0.5 deg of the hood angle")
    need(values["shovel.flowerOnly"]["value"] is True, "SHOVEL: the shovel is FLOWER ONLY (the user, 2026-12-13)")
    if v("mass.total") > v("mass.cap"):
        appr.append("I14: mass %.1f g over the %.0f g cap (APPROVAL)" % (v("mass.total"), v("mass.cap")))
    return e, appr


def release_tables(values):
    g = extract.release_geometry(values)
    axis = values["turret.axis"]["value"]
    lo, hi = int(round(values["hood.stopLow"]["value"])), int(round(values["hood.stopHigh"]["value"]))
    out = {}
    for ball, fkey in (("POLLEN", "shooter.floatPollen"), ("NECTAR", "shooter.floatNectar")):
        rows = []
        for a in range(lo, hi + 1):
            r = posemath.release(float(a), values[fkey]["value"], g)
            rows.append((float(a), r["elev_deg"], r["center_xz"][0] - axis[0], r["center_xz"][1], r["gap"]))
        out[ball] = rows
    return out


# ------------------------------------------------------------------------------------------------ status and hashes


def is_placeholder(rec):
    return rec["status"] in common.OPEN_STATUSES or "verify" in rec.get("flags", [])


def placeholders(values, ports):
    out = []
    for r in manifest.RECORDS:
        if r["critical"] and r["java"] and is_placeholder(values[r["key"]]):
            out.append(r["key"])
    for k in sorted(manifest.DIRECTION_DEFAULTS):
        if is_placeholder(values[k]):
            out.append(k)
    for p in ports:
        if p["status"] in common.OPEN_STATUSES or "verify" in p["flags"]:
            out.append("port.%s" % (p["cable"] or p["name"]))
    return out


def config_hash(values, ports, field, clearance):
    pairs = [(k, rec["value"]) for k, rec in values.items()]
    pairs += [("port.%s.%d" % (p["cable"] or p["name"], i), [p["name"], p["hub"], p["kind"], p["port"], p["port_hi"],
                                                            p["xml"] or ""]) for i, p in enumerate(ports)]
    pairs += [(k, rec["value"]) for k, rec in field.items()]
    pairs += [("clearance", common.canon_value(clearance["rules"]))]
    return common.hash_values(pairs)[:16]


def stamps(values):
    groups = common.load_json(os.path.join(common.HERE, "stamps.json"))["groups"]
    out = {}
    for name, keys in sorted(groups.items()):
        missing = [k for k in keys if k not in values]
        if missing:
            raise EmitError("stamps.json group %s names unknown keys %s" % (name, missing))
        out[name] = common.hash_values([(k, values[k]["value"]) for k in keys])[:8]
    return out


# ------------------------------------------------------------------------------------------------ Java naming


def java_fields(rec_def, rec, axis):
    """[(name, value, cad_text)] for one record in its class, converted to SI and (turret classes) the turret frame."""
    cls, base = rec_def["java"].split(".", 1)
    unit = rec_def["unit"]
    value = rec["value"]
    shape = rec_def["shape"]
    frame = rec_def["frame"]
    if cls in manifest.TURRET_CLASSES and isinstance(value, list) and shape in (manifest.XYZ, manifest.XZ):
        if frame in ("robot@turret0",):
            value = [round(value[0] - axis[0], 9), round(value[1] - axis[1], 9), value[2]]
        elif frame == "xz@turret0":
            value = [round(value[0] - axis[0], 9), value[1]]
        elif rec_def["key"] not in manifest.ROBOT_FRAME_IN_TURRET_CLASS and frame not in ("turret", None):
            raise EmitError("%s: frame %s in turret class %s" % (rec_def["key"], frame, cls))
    out = []
    parts = list(zip(shape, value)) if shape else [("", value)]
    if shape and len(shape) != len(value):
        raise EmitError("%s: shape %s but %d values" % (rec_def["key"], shape, len(value)))
    for label, x in parts:
        name0 = base + ("_" + label if label else "")
        for suffix, conv in UNITS[unit]:
            if suffix and not suffix.startswith("_"):
                name = (name0 + "_" + suffix) if name0 else suffix
            else:
                name = name0 + suffix
            out.append((name, conv(x)))
    return cls, out


# ------------------------------------------------------------------------------------------------ writers


def write_qbconfig(values, ports, plc, chash, stamp_vals, rel, docs, inputs_line):
    axis = values["turret.axis"]["value"]
    by_class = {c: [] for c in manifest.CLASSES}
    names_seen = {}
    for r in manifest.RECORDS:
        if not r["java"]:
            continue
        rec = values[r["key"]]
        cls, fields = java_fields(r, rec, axis)
        if cls not in by_class:
            raise EmitError("%s: unknown class %s" % (r["key"], cls))
        flags = rec.get("flags", [])
        src = rec["source"]
        src_text = {"json": lambda: "%s#%s" % (src.get("file"), src.get("key")),
                    "carried": lambda: "carried: %s" % src.get("file"),
                    "derived": lambda: "derived %s(%s)" % (src.get("fn"), ", ".join(src.get("inputs", []))),
                    "decision": lambda: "decision %s (%s)" % (src.get("id"), src.get("date")),
                    "measured": lambda: "measured %s" % src.get("date"),
                    "cad_call": lambda: "%s#%s" % (src.get("file"), src.get("key"))}[src["kind"]]()
        status = rec["status"] + ("".join(", " + f for f in flags))
        doc = "%s: %s %s. %s. %s." % (r["key"], fmt_cad(rec["value"], r["unit"]), r["unit"], status, src_text)
        if (cls in manifest.TURRET_CLASSES and isinstance(rec["value"], list) and r["shape"] in (manifest.XYZ, manifest.XZ)
                and r["frame"] in ("robot@turret0", "xz@turret0")):
            doc += (" Record numbers: robot frame at turret 0. Fields below: turret frame (record minus "
                    "turret.axis, ).")
        if rec.get("interim"):
            doc += " INTERIM: " + rec["interim"] + "."
        if r["note"]:
            doc += " " + r["note"] + "."
        lines = []
        for name, val in fields:
            if (cls, name) in names_seen:
                raise EmitError("duplicate Java name %s.%s (%s and %s)" % (cls, name, names_seen[(cls, name)],
                                                                          r["key"]))
            names_seen[(cls, name)] = r["key"]
            lines.append("        public static final %s %s = %s;" % (jtype(val), name, jlit(val)))
        by_class[cls].append((doc, lines))
    # Directions
    for k in sorted(manifest.DIRECTION_DEFAULTS):
        rec = values[k]
        name = upper_snake(k.split(".", 1)[1])
        doc = "%s: %s. %s%s. %s." % (k, rec["value"], rec["status"], "".join(", " + f for f in rec["flags"]),
                                     rec["source"]["kind"])
        if k == "directions.turretEncoder":
            doc += (" NOT independent: the turret Through Bore is read through the frontLeft motor port, and the SDK's "
                    "setDirection(REVERSE) on frontLeft also negates getCurrentPosition(). TurretIOHardware (M1) must "
                    "undo frontLeft's direction (FRONT_LEFT) before applying this sign, or read through a separately "
                    "configured motor object.")
        by_class["Directions"].append((doc, ["        public static final String %s = %s;" % (name, jlit(rec["value"]))]))
    by_class["Frame"].append(("The tracking point (Pinpoint and Pedro) is the robot origin.",
                              ["        public static final double TRACKING_X_M = 0.0;",
                               "        public static final double TRACKING_Y_M = 0.0;"]))
    by_class["Frame"].append(("Field frame F: the red-alliance-wall and audience-wall corner at the walls' inside "
                              "faces, +x toward blue, +y away from the audience, meters (FieldConfig, FieldFrames).",
                              ["        public static final String FIELD_FRAME = \"F: red-audience corner at the walls' "
                               "inside faces, +x toward blue, +y away from the audience, m\";"]))
    out = [header("java", inputs_line, chash)]
    approved = docs["decisions.json"]["approval"]
    out.append("// CAD stage %s. CAD approved: %s. %d placeholders (see Meta and docs/config-report.md).\n"
               % ("LAYOUT", "yes" if approved["cad_approved"] else "no", len(plc)))
    out.append("package %s;\n\n" % PKG)
    out.append("/**\n * Queen Bee robot config, generated from the CAD snapshot. SI units with the "
               "unit in every name\n * (plus _DEG twins for angles and _G twins for the acceleration ceilings). Every "
               "field is a compile-time\n * constant; tables are read through accessors that never allocate. "
               "Hardware values stay unverified until the\n * user approves the CAD (Meta.CAD_APPROVED).\n *\n"
               " * <p>Classes:\n")
    for c in manifest.CLASSES:
        out.append(" * <br>{@link %s}: %s\n" % (c, doc_escape(CLASS_DOCS[c].split(". ")[0])))
    out.append(" */\npublic final class QbConfig {\n    private QbConfig() {\n    }\n")
    for c in manifest.CLASSES:
        out.append("\n    /** %s */\n    public static final class %s {\n        private %s() {\n        }\n"
                   % (doc_escape(CLASS_DOCS[c]), c, c))
        if c == "ShotGeometry":
            out.append(shot_geometry_body(rel))
        if c == "Meta":
            out.append(meta_body(values, plc, chash, stamp_vals, docs))
        for doc, lines in by_class[c]:
            out.append("        /** %s */\n" % doc_escape(doc))
            out.append("\n".join(lines) + "\n")
        out.append("    }\n")
    out.append("\n    /** Record status. */\n"
               "    public enum Status { FINAL, LAYOUT, CHANGING, MEASURED, CONFLICT }\n}\n")
    text = "".join(out)
    n = text.count("\n")
    if n > QBCONFIG_MAX_LINES:
        raise EmitError("I16: QbConfig.java is %d lines (limit %d)" % (n, QBCONFIG_MAX_LINES))
    return text


def _jarray(name, vals, per_line=4):
    rows = []
    for i in range(0, len(vals), per_line):
        rows.append("            " + ", ".join(jlit(float(x)) for x in vals[i:i + per_line]) + ",")
    return "        private static final double[] %s = {\n%s\n        };\n" % (name, "\n".join(rows))


def shot_geometry_body(rel):
    lo = int(rel["POLLEN"][0][0])
    n = len(rel["POLLEN"])
    out = ["        /** Rows: hood %d to %d deg in 1 deg steps. */\n" % (lo, lo + n - 1),
           "        public static final int ROWS = %d;\n" % n,
           "        /** Hood angle of the first row, deg. */\n",
           "        public static final double FIRST_HOOD_DEG = %s;\n" % jlit(float(lo)),
           "        /** Hood angle of a row, radians. */\n",
           "        public static double hoodRad(int row) {\n            return Math.toRadians(FIRST_HOOD_DEG + row);\n"
           "        }\n"]
    for ball in ("POLLEN", "NECTAR"):
        b = ball.lower()
        rows = rel[ball]
        out.append("        /** %s launch elevation (alpha_geom), radians. */\n" % ball)
        out.append("        public static double %sElevationRad(int row) {\n            return %s_ELEV_RAD[row];\n"
                   "        }\n" % (b, ball))
        out.append("        /** %s release center x, turret frame at lift 0, m. */\n" % ball)
        out.append("        public static double %sReleaseXM(int row) {\n            return %s_REL_X_M[row];\n"
                   "        }\n" % (b, ball))
        out.append("        /** %s release center z, turret frame at lift 0, m. */\n" % ball)
        out.append("        public static double %sReleaseZM(int row) {\n            return %s_REL_Z_M[row];\n"
                   "        }\n" % (b, ball))
        out.append("        /** %s pinch gap at its float, m. */\n" % ball)
        out.append("        public static double %sGapM(int row) {\n            return %s_GAP_M[row];\n"
                   "        }\n" % (b, ball))
        out.append(_jarray(ball + "_ELEV_RAD", [round(math.radians(r[1]), 15) for r in rows]))
        out.append(_jarray(ball + "_REL_X_M", [round(r[2] / 1000.0, 15) for r in rows]))
        out.append(_jarray(ball + "_REL_Z_M", [round(r[3] / 1000.0, 15) for r in rows]))
        out.append(_jarray(ball + "_GAP_M", [round(r[4] / 1000.0, 15) for r in rows]))
    return "".join(out)


def meta_body(values, plc, chash, stamp_vals, docs):
    ap = docs["decisions.json"]["approval"]
    keys = [r["key"] for r in manifest.RECORDS if r["java"]] + sorted(manifest.DIRECTION_DEFAULTS)
    conflicts = [k for k in keys if values[k]["status"] == "CONFLICT"]
    out = ["        public static final String CONFIG_HASH = %s;\n" % jlit(chash),
           "        public static final String CAD_STAGE = \"LAYOUT\";\n",
           "        /** Only the user flips this (data/decisions.json approval.cad_approved). */\n",
           "        public static final boolean CAD_APPROVED = %s;\n" % jlit(bool(ap["cad_approved"])),
           "        public static final boolean DESIGN_FROZEN = %s;\n" % jlit(bool(ap["design_frozen"])),
           "        /** Read from the stable CAD snapshots only (cad/assemblies not read). */\n",
           "        public static final String EXTRACT_MODE = %s;\n" % jlit(docs["queen-bee.json"]["generator"]["mode"]),
           "        /** Match-critical values still LAYOUT, CHANGING, CONFLICT, or verify (ports included). */\n",
           "        public static final int PLACEHOLDER_COUNT = %d;\n" % len(plc),
           "        public static final int CONFLICT_COUNT = %d;\n" % len(conflicts),
           "        public static final int RECORD_COUNT = %d;\n" % len(keys)]
    for name, h in sorted(stamp_vals.items()):
        out.append("        /** Geometry stamp: tools/qbdata/stamps.json group %s. */\n" % name)
        out.append("        public static final String STAMP_%s = %s;\n" % (name, jlit(h)))
    out.append("        /** The i-th placeholder key. */\n        public static String placeholderKey(int i) {\n"
               "            return PLACEHOLDERS[i];\n        }\n")
    out.append("        /** The i-th record key (RECORD_COUNT of them). */\n        public static String recordKey(int i) {\n"
               "            return KEYS[i];\n        }\n")
    out.append("        /** The status of the i-th record (a Status name). */\n"
               "        public static String recordStatus(int i) {\n            return STATUS[i];\n        }\n")
    out.append("        /** The conflict keys. */\n        public static String conflictKey(int i) {\n"
               "            return CONFLICTS[i];\n        }\n")
    out.append(_jstrings("PLACEHOLDERS", plc))
    out.append(_jstrings("KEYS", keys))
    out.append(_jstrings("STATUS", [values[k]["status"] for k in keys]))
    out.append(_jstrings("CONFLICTS", conflicts))
    return "".join(out)


def _jstrings(name, vals, per_line=3):
    rows = []
    for i in range(0, len(vals), per_line):
        rows.append("            " + ", ".join(jlit(x) for x in vals[i:i + per_line]) + ",")
    body = "\n".join(rows)
    return "        private static final String[] %s = {\n%s\n        };\n" % (name, body) if vals else \
        "        private static final String[] %s = {};\n" % name


KIND_JAVA = ["MOTOR", "ENCODER", "SERVO", "ANALOG", "DIGITAL", "I2C", "USB"]


def write_ports(ports, chash, inputs_line):
    out = [header("java", inputs_line, chash), "package %s;\n\n" % PKG]
    out.append("/**\n * Robot configuration names and hub ports, generated from tools/qbdata/devices.py joined with "
               "the CAD wiring.\n * Names must match the Driver Station configuration "
               "(robot-config/QueenBee.xml,\n * generated from the same rows). The cable id is the heat-shrink label. "
               "Hub ports are carried (the stable\n * wiring snapshot lists the cables, not their hub ends) and "
               "flagged VERIFY. There are no limit or zero switches\n * (hard stops only).\n */\n")
    out.append("public final class Ports {\n    private Ports() {\n    }\n\n")
    out.append("    /** CH = Control Hub, EH = Expansion Hub. */\n    public enum Hub { CH, EH }\n\n")
    out.append("    /** Port kinds. */\n    public enum Kind { %s }\n\n" % ", ".join(KIND_JAVA))
    seen = set()
    for p in ports:
        if p["power_only"] or not p["const"]:
            continue
        if p["role"] and p["const"] != "TURRET_ENCODER_MOTOR":
            continue
        if p["const"] in seen:
            continue
        seen.add(p["const"])
        where = "%s %s %s" % (p["hub"], p["kind"].lower(), _port_text(p))
        flags = p["status"] + ("".join(", " + f.upper() for f in p["flags"]))
        if p["const"] == "TURRET_ENCODER_MOTOR":
            first = [q for q in ports if q["name"] == p["name"] and not q["role"]][0]
            out.append("    /** %s, cable %s: %s. %s. Read through the %s motor entry; never reset it. */\n"
                       % (where, p["cable"], doc_escape(p["job"]), flags, p["name"]))
            out.append("    public static final String TURRET_ENCODER_MOTOR = %s;\n" % first["const"])
            continue
        out.append("    /** %s, cable %s, %s: %s. %s.%s */\n"
                   % (where, p["cable"] or "(internal)", p["xml"] or "added by Scan", doc_escape(p["job"]), flags,
                      " " + doc_escape(p["note"]) + "." if p["note"] else ""))
        out.append("    public static final String %s = %s;\n" % (p["const"], jlit(p["name"])))
    n = len(ports)
    out.append("\n    /** Rows in the port table (every lead, including encoder leads and power-only leads). */\n")
    out.append("    public static final int COUNT = %d;\n\n" % n)
    for fn, jt, arr in (("name", "String", "NAME"), ("cable", "String", "CABLE"), ("xmlType", "String", "XML"),
                        ("module", "String", "MODULE"), ("disconnect", "String", "DISCONNECT"),
                        ("role", "String", "ROLE"), ("status", "String", "STATUS")):
        out.append("    public static %s %s(int i) {\n        return %s[i];\n    }\n\n" % (jt, fn, arr))
    out.append("    public static Hub hub(int i) {\n        return HUB[i];\n    }\n\n")
    out.append("    public static Kind kind(int i) {\n        return KIND[i];\n    }\n\n")
    out.append("    public static int port(int i) {\n        return PORT[i];\n    }\n\n")
    out.append("    /** The last port of a lead that spans two (the S2 emitter's power pins), else port(i). */\n")
    out.append("    public static int portHigh(int i) {\n        return PORT_HI[i];\n    }\n\n")
    out.append("    /** True when the lead has a configuration entry of its own (not an encoder lead or power only). */\n")
    out.append("    public static boolean configured(int i) {\n        return CONFIGURED[i];\n    }\n\n")
    out.append("    public static boolean verify(int i) {\n        return VERIFY[i];\n    }\n\n")

    def strs(name, vals):
        return "    private static final String[] %s = {\n%s\n    };\n" % (
            name, "\n".join("        %s," % jlit(v) for v in vals))
    out.append(strs("NAME", [p["name"] for p in ports]))
    out.append(strs("CABLE", [p["cable"] or "" for p in ports]))
    out.append(strs("XML", [p["xml"] or "" for p in ports]))
    out.append(strs("MODULE", [p["module"] for p in ports]))
    out.append(strs("DISCONNECT", [p["disconnect"] for p in ports]))
    out.append(strs("ROLE", [p["role"] or ("power only" if p["power_only"] else "") for p in ports]))
    out.append(strs("STATUS", [p["status"] for p in ports]))
    out.append("    private static final Hub[] HUB = {\n%s\n    };\n" % "\n".join(
        "        Hub.%s," % p["hub"] for p in ports))
    out.append("    private static final Kind[] KIND = {\n%s\n    };\n" % "\n".join(
        "        Kind.%s," % p["kind"] for p in ports))
    out.append("    private static final int[] PORT = {%s};\n" % ", ".join(str(p["port"]) for p in ports))
    out.append("    private static final int[] PORT_HI = {%s};\n" % ", ".join(str(p["port_hi"]) for p in ports))
    out.append("    private static final boolean[] CONFIGURED = {%s};\n" % ", ".join(
        jlit(bool(not p["role"] and not p["power_only"])) for p in ports))
    out.append("    private static final boolean[] VERIFY = {%s};\n" % ", ".join(
        jlit("verify" in p["flags"]) for p in ports))
    out.append("}\n")
    return "".join(out)


def _port_text(p):
    if p["port_hi"] != p["port"]:
        return "%d-%d" % (p["port"], p["port_hi"])
    return str(p["port"])


# Hex chars per ClearanceMap string part: a multiple of 16 and under javac's 65,535-byte constant cap.
HEX_PART = 49152


def clearance_bits(cl):
    g = cl["grid"]
    lifts = _grid(*g["lift_mm"])
    turrets = _grid(*g["turret_deg"])
    hoods = _grid(*g["hood_deg"])
    shovels = g["shovel"]
    bits = []
    for lift in lifts:
        for _t in turrets:
            for _h in hoods:
                for s in shovels:
                    ok = True
                    for rule in cl["rules"]:
                        cond = rule["if"]
                        if "shovel" in cond and s not in cond["shovel"]:
                            continue
                        then = rule["then"]
                        if "lift_max_mm" in then and lift > then["lift_max_mm"]:
                            ok = False
                        if "shovel" in then and s not in then["shovel"]:
                            ok = False
                    bits.append(1 if ok else 0)
    return lifts, turrets, hoods, shovels, bits


def _grid(lo, hi, step):
    n = int(round((hi - lo) / step)) + 1
    return [lo + i * step for i in range(n)]


def write_clearance(cl, chash, inputs_line):
    lifts, turrets, hoods, shovels, bits = clearance_bits(cl)
    nwords = (len(bits) + 63) // 64
    words = []
    for w in range(nwords):
        x = 0
        for b in range(64):
            i = w * 64 + b
            if i < len(bits) and bits[i]:
                x |= 1 << b
        words.append(x)
    hexs = "".join("%016x" % x for x in words)
    # javac caps one string constant at 65,535 bytes: split the hex into parts of at most HEX_PART chars (a multiple
    # of 16, so no word straddles two parts), each written as 96-char lines.
    parts = [hexs[i:i + HEX_PART] for i in range(0, len(hexs), HEX_PART)]
    g = cl["grid"]
    snap = cl["snap"]
    out = [header("java", inputs_line, chash), "package %s;\n\n" % PKG]
    out.append("/**\n * Allowed mechanism cells: lift x turret x hood x shovel, one bit each. "
               "Status %s:\n * built from the interim rules in data/carried.json clearance_interim until the CAD "
               "exports its clearance grid\n * (cad/out/code_export.json). Interim rules:\n" % cl["status"])
    for r in cl["rules"]:
        out.append(" * <br>%s: %s\n" % (r["id"], doc_escape(r["text"])))
    out.append(" * <p>The shovel poses are the shovel v2 poses (SHOVEL-SPEC-v2, provisional [VERIFY SHOVEL-v2]); the shovel is\n"
               " * FLOWER ONLY (no floor pose).\n"
               " * {@link #allowed} fails closed: a value between grid points needs every neighboring grid point "
               "allowed;\n * a value within the snap distance of a grid point counts as on it. No allocation after "
               "class load.\n */\n")
    out.append("public final class ClearanceMap {\n    private ClearanceMap() {\n    }\n\n")
    out.append("    public static final String STATUS = %s;\n" % jlit(cl["status"]))
    out.append("    public static final String SOURCE = \"interim rules (data/carried.json clearance_interim)\";\n")
    out.append("    public static final int LIFT_STEPS = %d;\n" % len(lifts))
    out.append("    public static final double LIFT_MIN_M = %s;\n" % jlit(g["lift_mm"][0] / 1000.0))
    out.append("    public static final double LIFT_STEP_M = %s;\n" % jlit(g["lift_mm"][2] / 1000.0))
    out.append("    public static final double LIFT_SNAP_M = %s;\n" % jlit(snap["lift_mm"] / 1000.0))
    out.append("    public static final int TURRET_STEPS = %d;\n" % len(turrets))
    out.append("    public static final double TURRET_MIN_DEG = %s;\n" % jlit(float(g["turret_deg"][0])))
    out.append("    public static final double TURRET_STEP_DEG = %s;\n" % jlit(float(g["turret_deg"][2])))
    out.append("    public static final double TURRET_SNAP_DEG = %s;\n" % jlit(float(snap["turret_deg"])))
    out.append("    public static final int HOOD_STEPS = %d;\n" % len(hoods))
    out.append("    public static final double HOOD_MIN_DEG = %s;\n" % jlit(float(g["hood_deg"][0])))
    out.append("    public static final double HOOD_STEP_DEG = %s;\n" % jlit(float(g["hood_deg"][2])))
    out.append("    public static final double HOOD_SNAP_DEG = %s;\n" % jlit(float(snap["hood_deg"])))
    out.append("    public static final int CELLS = %d;\n\n" % len(bits))
    out.append("    /** Shovel poses (the v2 poses, [VERIFY SHOVEL-v2]); FLOWER only, so there is no floor pose. */\n")
    out.append("    public enum Shovel { %s }\n\n" % ", ".join(shovels))
    part_lits = []
    for part in parts:
        chunks = [part[i:i + 96] for i in range(0, len(part), 96)]
        part_lits.append("\n".join(
            "            %s%s" % ('"' + c + '"', " +" if i < len(chunks) - 1 else "") for i, c in enumerate(chunks)))
    out.append("    /** The cell bits as hex, in parts (javac caps one string constant at 65,535 bytes). */\n")
    out.append("    private static final String[] HEX = {\n%s\n    };\n\n" % ",\n".join(part_lits))
    out.append("    private static final long[] BITS = decode(HEX);\n\n")
    out.append('''    private static long[] decode(String[] parts) {
        int n = 0;
        for (String p : parts) {
            n += p.length() / 16;
        }
        long[] out = new long[n];
        int w = 0;
        for (String hex : parts) {
            for (int k = 0; k < hex.length() / 16; k++, w++) {
                long x = 0L;
                for (int c = 0; c < 16; c++) {
                    x = (x << 4) | Character.digit(hex.charAt(k * 16 + c), 16);
                }
                out[w] = x;
            }
        }
        return out;
    }

    private static final int SHOVEL_COUNT = Shovel.values().length;

    /** The bit index of a grid cell. No allocation. */
    public static int cellIndex(int lift, int turret, int hood, int shovel) {
        return ((lift * TURRET_STEPS + turret) * HOOD_STEPS + hood) * SHOVEL_COUNT + shovel;
    }

    /** True when the grid cell is allowed; false for any index off the grid. */
    public static boolean cellAllowed(int lift, int turret, int hood, int shovel) {
        if (lift < 0 || lift >= LIFT_STEPS || turret < 0 || turret >= TURRET_STEPS || hood < 0 || hood >= HOOD_STEPS
                || shovel < 0 || shovel >= SHOVEL_COUNT) {
            return false;
        }
        int i = cellIndex(lift, turret, hood, shovel);
        return ((BITS[i >>> 6] >>> (i & 63)) & 1L) != 0L;
    }

    /**
     * True when the pose is allowed: every grid point around it (within the snap distance, only that point) is
     * allowed. Values off the grid are refused, and so are NaN, infinite, and null inputs (fails closed: a NaN
     * would otherwise round to grid index 0, the lift's lower stop). No allocation.
     */
    public static boolean allowed(double liftM, double turretRad, double hoodRad, Shovel shovel) {
        if (shovel == null || !finite(liftM) || !finite(turretRad) || !finite(hoodRad)) {
            return false;
        }
        double li = (liftM - LIFT_MIN_M) / LIFT_STEP_M;
        double ti = (Math.toDegrees(turretRad) - TURRET_MIN_DEG) / TURRET_STEP_DEG;
        double hi = (Math.toDegrees(hoodRad) - HOOD_MIN_DEG) / HOOD_STEP_DEG;
        int l0 = lo(li, LIFT_SNAP_M / LIFT_STEP_M);
        int l1 = hi(li, LIFT_SNAP_M / LIFT_STEP_M);
        int t0 = lo(ti, TURRET_SNAP_DEG / TURRET_STEP_DEG);
        int t1 = hi(ti, TURRET_SNAP_DEG / TURRET_STEP_DEG);
        int h0 = lo(hi, HOOD_SNAP_DEG / HOOD_STEP_DEG);
        int h1 = hi(hi, HOOD_SNAP_DEG / HOOD_STEP_DEG);
        for (int l = l0; l <= l1; l++) {
            for (int t = t0; t <= t1; t++) {
                for (int h = h0; h <= h1; h++) {
                    if (!cellAllowed(l, t, h, shovel.ordinal())) {
                        return false;
                    }
                }
            }
        }
        return true;
    }

    private static boolean finite(double x) {
        return !Double.isNaN(x) && !Double.isInfinite(x);
    }

    private static int lo(double idx, double snap) {
        long r = Math.round(idx);
        if (Math.abs(idx - r) <= snap) {
            return (int) r;
        }
        return (int) Math.floor(idx);
    }

    private static int hi(double idx, double snap) {
        long r = Math.round(idx);
        if (Math.abs(idx - r) <= snap) {
            return (int) r;
        }
        return (int) Math.ceil(idx);
    }
}
''')
    return "".join(out)


def write_field(field, chash, inputs_line):
    out = [header("java", inputs_line, chash), "package %s;\n\n" % PKG]
    out.append("/**\n * Field dimensions in frame F for the RED alliance: meters and "
               "radians. F's origin is the\n * red-alliance-wall and audience-wall corner at the walls' inside faces, "
               "on the tile top; +x toward the blue wall,\n * +y away from the audience. Game-manual values only "
               "(data/field.json); game/FieldFrames applies the alliance\n * flip. A value marked [MEASURE] is a "
               "planning default until the team measures its own field\n * (docs/FIELD-RUNBOOK.md); "
               "{@link #UNMEASURED_COUNT} and {@link #unmeasuredKey} list them for Robot Check. HIVE tag poses\n * "
               "per tilt state come from FieldLab (data/fieldlab.json, M2).\n */\n")
    out.append("public final class FieldConfig {\n    private FieldConfig() {\n    }\n\n")
    size = field["field.size"]["value"]
    unmeasured = field_unmeasured(field)
    extra = []
    for key in sorted(field):
        rec = field[key]
        shape = FIELD_SHAPES.get(key)
        base = upper_snake(key.replace(".", "_"))
        vals = rec["value"] if isinstance(rec["value"], list) else [rec["value"]]
        labels = shape if shape else [""]
        out.append("    /** %s: %s %s%s. %s.%s */\n" % (key, fmt_cad(rec["value"], rec["unit"]), rec["unit"],
                                                        " [MEASURE]" if key in unmeasured else "",
                                                        doc_escape(rec["source"]),
                                                        " " + doc_escape(rec["note"]) + "." if rec.get("note") else ""))
        for label, x in zip(labels, vals):
            name = base + ("_" + label if label else "")
            if rec["unit"] == "mm":
                out.append("    public static final double %s_M = %s;\n" % (name, jlit(round(x / 1000.0, 12))))
            elif rec["unit"] == "deg":
                out.append("    public static final double %s_RAD = %s;\n" % (name, jlit(math.radians(x))))
                out.append("    public static final double %s_DEG = %s;\n" % (name, jlit(float(x))))
            elif rec["unit"] == "count":
                out.append("    public static final int %s = %d;\n" % (name, int(x)))
            else:
                raise EmitError("field %s: unit %s" % (key, rec["unit"]))
    # The two blue FLOWERs: the half-turn copies of the red ones.
    for red, blue in (("flower.redWallAxis", "FLOWER_BLUE_WALL_AXIS"), ("flower.audienceAxis", "FLOWER_REAR_AXIS")):
        x, y = field[red]["value"]
        bx, by, _ = posemath.alliance_flip(x, y, 0.0, size)
        extra.append("    /** The half-turn copy of %s (the alliance flip). */\n" % red)
        extra.append("    public static final double %s_X_M = %s;\n" % (blue, jlit(round(bx / 1000.0, 12))))
        extra.append("    public static final double %s_Y_M = %s;\n" % (blue, jlit(round(by / 1000.0, 12))))
    out.extend(extra)
    out.append("\n    /** Keys still at a planning default (flag measure in data/field.json; docs/FIELD-RUNBOOK.md). */\n"
               "    public static final int UNMEASURED_COUNT = %d;\n\n" % len(unmeasured))
    out.append("    /** The i-th unmeasured key, for Robot Check. */\n    public static String unmeasuredKey(int i) {\n"
               "        return UNMEASURED[i];\n    }\n\n")
    rows = ["        %s,\n" % ", ".join(jlit(k) for k in unmeasured[i:i + 3]) for i in range(0, len(unmeasured), 3)]
    out.append("    private static final String[] UNMEASURED = {\n%s    };\n" % "".join(rows) if rows else
               "    private static final String[] UNMEASURED = {};\n")
    out.append("}\n")
    return "".join(out)


# FieldLab FL-10's row fit: hiveTags.rowFit key -> the field.json key it measures.
FIELDLAB_ROW_KEYS = (("tagRowUp", "hive.tagRowUp"), ("tagRowDown", "hive.tagRowDown"),
                     ("offsetAlong", "tag.offsetAlong"))


def fieldlab_rows(field, fieldlab):
    """field.json with FL-10's measured HIVE tag rows (hiveTags.rowFit) in place of their [MEASURE] defaults.

    Returns (field, problems). A key measured in both files is a problem. With no rowFit, field comes back unchanged.
    """
    sec = fieldlab.get("values", {}).get("hiveTags") or {}
    fit = sec.get("rowFit")
    if not fit:
        return field, []
    meta = sec.get("meta") or {}
    cite = "FieldLab FL-10 %s" % meta.get("date", "?")
    out = dict(field)
    problems = []
    for fit_key, key in FIELDLAB_ROW_KEYS:
        if fit_key not in fit:
            continue
        rec = field.get(key)
        if rec is None:
            problems.append("FieldLab: data/fieldlab.json hiveTags.rowFit.%s has no data/field.json key %s"
                            % (fit_key, key))
            continue
        if "measure" not in rec.get("flags", []):
            problems.append("FieldLab: %s is measured in both data/field.json (no measure flag) and data/fieldlab.json "
                            "hiveTags.rowFit.%s (%s): keep one" % (key, fit_key, cite))
            continue
        new = {k: v for k, v in rec.items() if k != "note"}
        new["value"] = [float(x) for x in fit[fit_key]]
        new["flags"] = [f for f in rec.get("flags", []) if f != "measure"]
        new["source"] = "%s (data/fieldlab.json hiveTags.rowFit.%s, method %s)" % (cite, fit_key,
                                                                               meta.get("method", "?"))
        out[key] = new
    return out, problems


def field_unmeasured(field):
    """The field.json keys flagged measure, sorted: planning defaults the team has not measured yet."""
    return sorted(k for k, rec in field.items() if "measure" in rec.get("flags", []))


def write_project(field, old_text):
    """kinetic.project.json with emit's keys set and every other key kept, in order. fieldSizeIn comes from field.size."""
    try:
        doc = json.loads(old_text) if old_text else {}
    except ValueError as exc:
        raise EmitError("kinetic.project.json is not JSON (%s)" % exc)
    if not isinstance(doc, dict):
        raise EmitError("kinetic.project.json is not a JSON object")
    doc.update([("version", 1), ("frame", "pedro"),
                ("fieldSizeIn", round(field["field.size"]["value"] / 25.4, 9)),
                ("allianceFlip", "rotate180"), ("defaultAlliance", "red")])
    return json.dumps(doc, indent=2, ensure_ascii=False) + "\n"


def write_golden(golden, chash, inputs_line):
    pts = golden["points"]
    out = [header("java", inputs_line, chash), "package %s;\n\n" % PKG]
    out.append("/**\n * Golden points for check C8 (GoldenPosesTest): CAD points at named poses, computed by "
               "tools/qbdata/posemath.py\n * (source: %s). Each row: a turret-frame input point at lift 0, a "
               "turret angle and lift height, and the\n * robot-frame point the CAD's turret_matrix gives. Meters "
               "and degrees. The Limelight rows use the CAD lens\n * (lateral 95.0 mm), never the code constant. "
               "Release rows also name the ball and the hood angle.\n */\n" % golden["source"])
    out.append("public final class GoldenPoses {\n    private GoldenPoses() {\n    }\n\n")
    out.append("    public static final int COUNT = %d;\n\n" % len(pts))
    out.append("    public static final String[] NAME = {\n%s\n    };\n" % "\n".join(
        "        %s," % jlit(p["name"]) for p in pts))
    out.append("    public static final String[] KIND = {\n%s\n    };\n" % "\n".join(
        "        %s," % jlit(p["kind"]) for p in pts))
    out.append("    public static final String[] BALL = {\n%s\n    };\n" % "\n".join(
        "        %s," % jlit(p["pose"].get("ball", "")) for p in pts))
    out.append("    public static final double[] HOOD_DEG = {%s};\n" % ", ".join(
        jlit(float(p["pose"].get("hood", 0.0))) for p in pts))
    out.append("    public static final double[] TURRET_DEG = {%s};\n" % ", ".join(
        jlit(float(p["pose"]["turret"])) for p in pts))
    out.append("    public static final double[] LIFT_M = {%s};\n" % ", ".join(
        jlit(p["pose"]["lift"] / 1000.0) for p in pts))
    out.append("    public static final double[][] INPUT_TURRET_M = {\n%s\n    };\n" % "\n".join(
        "        {%s}," % ", ".join(jlit(round(c / 1000.0, 12)) for c in p["input_turret_mm"]) for p in pts))
    out.append("    public static final double[][] ROBOT_M = {\n%s\n    };\n" % "\n".join(
        "        {%s}," % ", ".join(jlit(round(c / 1000.0, 12)) for c in p["robot_mm"]) for p in pts))
    out.append("}\n")
    return "".join(out)


XML_KIND_ORDER = ["MOTOR", "SERVO", "DIGITAL", "ANALOG", "I2C"]


def write_xml(ports, chash):
    def lines_for(hub):
        rows = [p for p in ports if p["hub"] == hub and p["xml"] and not p["role"] and not p["power_only"]]
        rows.sort(key=lambda p: (XML_KIND_ORDER.index(p["kind"]), p["port"]))
        out = []
        for p in rows:
            if p["kind"] == "I2C":
                out.append('            <%s name="%s" port="0" bus="%d" />' % (p["xml"], p["name"], p["port"]))
            else:
                out.append('            <%s name="%s" port="%d" />' % (p["xml"], p["name"], p["port"]))
        return out
    usb = [p for p in ports if p["kind"] == "USB"]
    usb_text = ", ".join("%s on %s USB %d" % (p["name"], p["hub"], p["port"]) for p in usb)
    out = ["<?xml version='1.0' encoding='UTF-8' standalone='yes' ?>",
           "<!-- GENERATED by tools/qbdata/emit.py from data/queen-bee.json (tools/qbdata/devices.py joined with the "
           "CAD",
           "     wiring). Do not edit: change the data, then run python tools/qbdata/emit.py. CONFIG_HASH %s." % chash,
           "     Copy to the Control Hub's /sdcard/FIRST/ and activate it on the Driver Station; Robot Check compares "
           "this",
           "     hash with the code. The USB cameras (%s) carry per-unit serial" % usb_text,
           "     numbers: add them with Scan on the Driver Station. Expansion Hub address 2 [VERIFY]. Hub ports are "
           "carried",
           "     [VERIFY against the CAD wiring]. -->",
           '<Robot type="FirstInspires-FTC">',
           '    <LynxUsbDevice name="Control Hub Portal" serialNumber="(embedded)" parentModuleAddress="173">',
           '        <LynxModule name="Expansion Hub 2" port="2">']
    out += lines_for("EH")
    out += ["        </LynxModule>", '        <LynxModule name="Control Hub" port="173">']
    out += lines_for("CH")
    out += ["        </LynxModule>", "    </LynxUsbDevice>", "</Robot>"]
    return "\n".join(out) + "\n"


def md_header(chash, inputs_line):
    return ("<!-- GENERATED by tools/qbdata/emit.py from the data/*.json files. Do not edit: change the data, then "
            "run python tools/qbdata/emit.py. -->\n<!-- %s CONFIG_HASH %s. -->\n\n" % (inputs_line, chash))


def write_hardware(ports, chash, inputs_line):
    out = [md_header(chash, inputs_line), "# Queen Bee hardware: ports and connector labels\n\n"]
    out.append("Every lead carries its configuration name at both ends (standing rule 21) and its cable id (W-xxx) on "
               "the heat-shrink. A device's second lead adds its role in parentheses: `(enc)` for a motor's encoder "
               "cable, `(enc: turret)` for the turret Through Bore that the SDK reads through the `frontLeft` motor's "
               "encoder port, and `(power only)` for the S2 emitter's power lead. A hub connector shared by two "
               "devices through a Y lead carries both names joined with \" + \". There are no limit or zero switches "
               "(rule 20: hard stops only). CH is the Control Hub; EH is the Expansion Hub.\n\n")
    out.append("Hub ports are carried from the port plan and marked VERIFY: the stable CAD "
               "wiring snapshot lists the cables and their runs, not their hub ends. The FLOWER shovel's v2 actuator "
               "and port wait for SHOVEL-SPEC-v2; the shovel is used at a FLOWER only, never as a floor scoop.\n\n")
    shared = {}
    for p in ports:
        if p["kind"] == "ANALOG":
            shared.setdefault((p["hub"], p["port"] // 2), []).append(p["name"])
    for hub, title in (("CH", "Control Hub"), ("EH", "Expansion Hub")):
        out.append("## %s\n\n" % title)
        out.append("| Hub port | Cable | Config name | Connector label | Hub-side label | Part | Job | Module | "
                   "Module disconnect | Status | Note |\n|---|---|---|---|---|---|---|---|---|---|---|\n")
        rows = [p for p in ports if p["hub"] == hub]
        for p in rows:
            label = p["name"] if p["name"] else "(none)"
            if p["role"]:
                label = "%s (%s)" % (p["name"], p["role"])
            elif p["power_only"]:
                label = "s2Beam (power only)"
            hub_label = label
            if p["kind"] == "ANALOG":
                names = shared[(p["hub"], p["port"] // 2)]
                if len(names) > 1:
                    hub_label = " + ".join(names)
            if p["internal"]:
                label = hub_label = "none (built in)"
            disc = "`%s`" % p["disconnect"] if p["disconnect"] else "none (plugs into the hub)"
            status = p["status"] + ("".join(", " + f.upper() for f in p["flags"]))
            out.append("| %s %s | %s | %s | `%s` | `%s` | %s | %s | %s | %s | %s | %s |\n" % (
                p["kind"].lower(), _port_text(p) + (" (power pins)" if p["power_only"] else ""),
                p["cable"] or "(internal)", p["name"] or "(none)", label, hub_label, p["part"], p["job"], p["module"],
                disc, status, p["note"]))
        out.append("\n")
    out.append("## Module disconnects\n\nEach module's leads leave through a labeled, locking disconnect at the module "
               "boundary (rule 15): one shared `QB-<MODULE>` disconnect, or in the two drive modules one latched "
               "JST VH per motor power lead labeled with the motor's configuration name. Only the chassis modules "
               "(ELECTRONICS and SENSING) plug straight into the hubs.\n\n| Disconnect | Module | Leads |\n|---|---|---|\n")
    discs = {}
    for p in ports:
        if p["disconnect"]:
            discs.setdefault((p["disconnect"], p["module"]), []).append(
                "%s (%s)" % (p["name"], p["role"]) if p["role"] else (p["name"] or "s2Beam (power only)"))
    for (d, m), leads in sorted(discs.items(), key=lambda kv: (kv[0][1], kv[0][0])):
        out.append("| `%s` | %s | %s |\n" % (d, m, ", ".join("`%s`" % x for x in leads)))
    return "".join(out)


def write_report(values, ports, plc, chash, stamp_vals, warnings, appr, docs, field, inputs_line):
    out = [md_header(chash, inputs_line), "# Queen Bee config report\n\n"]
    ap = docs["decisions.json"]["approval"]
    qb = docs["queen-bee.json"]
    conflicts = sorted(k for k, r in values.items() if r["status"] == "CONFLICT")
    out.append("CAD stage LAYOUT; CAD approved: %s; design frozen: %s. Extract mode: `%s` (the stable CAD "
               "snapshots only; `cad/assemblies` is being edited by other runs and is not read). %d records, %d "
               "ports, %d placeholders, %d conflicts.\n\n" % (
                   "yes" if ap["cad_approved"] else "no", "yes" if ap["design_frozen"] else "no",
                   qb["generator"]["mode"], len(values), len(ports), len(plc), len(conflicts)))
    out.append("Marks: FINAL (part or rule), LAYOUT (CAD layout stage), CHANGING (known to move), MEASURED (team "
               "measurement), CONFLICT (sources disagree; the interim value is used). `verify` = not checked yet; "
               "`est` = an estimate. Every hardware value stays unverified until the user approves the CAD.\n\n")
    out.append("## Open conflicts\n\n| Key | Candidates | Interim | Why |\n|---|---|---|---|\n")
    for c in qb["conflicts"]:
        k = c["key"]
        out.append("| `%s` | %s | %s | %s |\n" % (k, "; ".join("%r (%s)" % (v, s) for v, s in c["candidates"]),
                                                 values[k]["value"], values[k].get("interim", "")))
    out.append("| `limelight.lens` lateral | 95.0 mm (CAD lens, vendor STEP) vs 100 mm (decision 8b) | 100 mm in the "
               "code (`Limelight.LENS_Y_M`), fixed by the user | Check C13: a note, never an error; the "
               "mount calibration warns if it disagrees |\n")
    out.append("| `shooter.rollerPerMain`, `surfaceRatio` | 1.35 / 0.900 (CAD 16T) vs 1.20 / 0.800 (decision S3, "
               "18T) | CAD 16T values until the CAD fits the 18T | CHANGING, not CONFLICT: the decision waits for "
               "the CAD pass |\n")
    out.append("| `shovel.*` | not in the v2 CAD | v1 placeholders | [WAIT SHOVEL-SPEC-v2]; FLOWER only, never a floor "
               "scoop |\n")
    out.append("| S2 emitter port | CH D4-5 vs an EH digital port (R16 a) | CH D4-5 | CHANGING (the CAD wiring "
               "update) |\n\n")
    out.append("## Placeholders (%d)\n\nMatch-critical values that are still LAYOUT, CHANGING, CONFLICT, or "
               "verify (`QbConfig.Meta.PLACEHOLDER_COUNT`). Every one must close before the CAD approval gate (C20).\n\n"
               % len(plc))
    out.append(", ".join("`%s`" % k for k in plc) + "\n\n")
    out.append("## Warnings\n\n")
    for w in sorted(set(qb["report"]["warnings"]) | set(warnings) | set(appr)):
        out.append("- %s\n" % w)
    lens = values["limelight.lens"]["value"]
    out.append("- C13 note: the CAD lens lateral offset is %r mm; the code constant is the user's fixed %r mm "
               "(decision 8b). Body center minus lens: %r mm (vendor lens offset %r mm).\n" % (
                   lens[1], values["limelight.bodyOffsetDecision"]["value"],
                   round(values["limelight.bodyCenter"]["value"][1] - lens[1], 6),
                   values["limelight.lensLocal"]["value"][1]))
    rz = values["shot.releaseConceptZ"]["value"]
    rel = release_tables(values)["POLLEN"]
    out.append("- Release height cross-check (4.4, WARN at 25 mm): model z at hood 45 %.2f mm and 80 %.2f mm; the "
               "concept says %r to %r mm.\n" % (rel[0][3], rel[-1][3], rz[0], rz[1]))
    out.append("\n## Geometry stamps\n\n| Group | Stamp |\n|---|---|\n")
    for name, h in sorted(stamp_vals.items()):
        out.append("| %s | `%s` |\n" % (name, h))
    out.append("\n## Values\n\n| Key | Value (CAD units) | Unit | Status | Source | Java |\n|---|---|---|---|---|---|\n")
    axis = values["turret.axis"]["value"]
    for r in manifest.RECORDS:
        rec = values[r["key"]]
        status = rec["status"] + "".join(", " + f for f in rec.get("flags", []))
        src = rec["source"]
        s = src["kind"] + (": " + src.get("file", "") if src.get("file") else "")
        if src["kind"] == "derived":
            s = "derived: %s" % src["fn"]
        if src["kind"] == "decision":
            s = "decision %s" % src["id"]
        java = ""
        if r["java"]:
            cls, fields = java_fields(r, rec, axis)
            java = ", ".join("`%s.%s`" % (cls, n) for n, _ in fields)
        out.append("| `%s` | %s | %s | %s | %s | %s |\n" % (r["key"], fmt_cad(rec["value"], r["unit"]), r["unit"],
                                                          status, s, java))
    for k in sorted(manifest.DIRECTION_DEFAULTS):
        rec = values[k]
        out.append("| `%s` | %s | enum | %s | %s | `Directions.%s` |\n" % (
            k, rec["value"], rec["status"] + "".join(", " + f for f in rec["flags"]), rec["source"]["kind"],
            upper_snake(k.split(".", 1)[1])))
    out.append("\n`directions.turretEncoder` is not independent: the turret encoder is read through the frontLeft "
               "motor port, and the SDK's\n`setDirection` on frontLeft also flips `getCurrentPosition()`. "
               "TurretIOHardware (M1) undoes frontLeft's direction first.\n")
    out.append("\n## Field (data/field.json)\n\nGame-manual values only. MEASURE = a default derived from the "
               "manual (or a labeled placeholder where the manual gives none) until the team measures its own field "
               "(docs/FIELD-RUNBOOK.md; the note states the derivation).\n\n"
               "| Key | Value | Unit | Measure | Source |\n|---|---|---|---|---|\n")
    for k in sorted(field):
        rec = field[k]
        out.append("| `%s` | %s | %s | %s | %s |\n" % (k, fmt_cad(rec["value"], rec["unit"]), rec["unit"],
                                                      "MEASURE" if "measure" in rec.get("flags", []) else "",
                                                      rec["source"]))
    out.append("\n## Inputs\n\n| File | SHA-256 (first 16) | Bytes |\n|---|---|---|\n")
    for f, info in sorted(qb["inputs"]["files"].items()):
        out.append("| `%s` | `%s` | %d |\n" % (f, info["sha256"][:16], info["bytes"]))
    return "".join(out)


# ------------------------------------------------------------------------------------------------ main


def build(repo=common.REPO, approved=False):
    """Everything emit would write: {relative path: text}. Raises EmitError."""
    data_dir = os.path.join(repo, "data")
    docs = load_all(data_dir)
    problems = check_c2(docs, data_dir)
    values, p2, warnings = merge(docs)
    problems += p2
    ports = docs["queen-bee.json"]["ports"]
    field, p3 = fieldlab_rows(docs["field.json"]["values"], docs["fieldlab.json"])
    problems += p3
    clearance = docs["carried.json"]["clearance_interim"]
    inv, appr = invariants(values, ports, field)
    problems += inv
    problems += devices.check_rows(ports)[0]
    problems += ["C5 (rules 15 and 21): " + m for m in devices.wiring_rule_problems(ports)]
    for p in ports:
        for prefix in common.load_json(os.path.join(common.HERE, "stale.json"))["stale_value_prefixes"]:
            if p["name"].startswith(prefix):
                problems.append("I15: port name %s uses the retired name %s" % (p["name"], prefix))
    plc = placeholders(values, ports)
    if approved or docs["decisions.json"]["approval"]["cad_approved"]:
        if plc:
            problems.append("C20: CAD approved but %d match-critical values are still open: %s"
                            % (len(plc), ", ".join(plc)))
        if docs["queen-bee.json"]["golden"]["source"] != "cad":
            problems.append("C20: golden points came from posemath, not the CAD (--cad)")
        problems += ["C20: " + a for a in appr]
    if problems:
        raise EmitError("\n".join(problems))
    chash = config_hash(values, ports, field, clearance)
    stamp_vals = stamps(values)
    rel = release_tables(values)
    hashes = input_hashes(data_dir)
    inputs_line = "Inputs: " + ", ".join("%s %s" % (k, v) for k, v in hashes.items()) + "."
    return {
        OUT_FILES["QbConfig"]: write_qbconfig(values, ports, plc, chash, stamp_vals, rel, docs, inputs_line),
        OUT_FILES["Ports"]: write_ports(ports, chash, inputs_line),
        OUT_FILES["ClearanceMap"]: write_clearance(clearance, chash, inputs_line),
        OUT_FILES["FieldConfig"]: write_field(field, chash, inputs_line),
        OUT_FILES["GoldenPoses"]: write_golden(docs["queen-bee.json"]["golden"], chash, inputs_line),
        OUT_FILES["xml"]: write_xml(ports, chash),
        OUT_FILES["hardware"]: write_hardware(ports, chash, inputs_line),
        OUT_FILES["report"]: write_report(values, ports, plc, chash, stamp_vals, warnings, appr, docs, field,
                                          inputs_line),
        OUT_FILES["project"]: write_project(field, _existing(repo, OUT_FILES["project"])),
    }, warnings


def _existing(repo, rel):
    """The committed text of a generated file that keeps keys it does not own, or None."""
    path = os.path.join(repo, *rel.split("/"))
    return common.read_text(path) if os.path.isfile(path) else None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="compare with the committed files; write nothing")
    ap.add_argument("--approved", action="store_true", help="run the approval gate (C20)")
    ap.add_argument("--repo", default=common.REPO, help=argparse.SUPPRESS)
    args = ap.parse_args(argv)
    try:
        files, warnings = build(args.repo, approved=args.approved)
    except EmitError as exc:
        print(str(exc))
        return 1
    if args.check:
        bad = 0
        for rel, text in sorted(files.items()):
            path = os.path.join(args.repo, *rel.split("/"))
            if not os.path.isfile(path):
                print("C1: %s is missing: run python tools/qbdata/emit.py" % rel)
                bad += 1
                continue
            old = common.read_text(path)
            if old != text:
                bad += 1
                a, b = old.split("\n"), text.split("\n")
                for i in range(max(len(a), len(b))):
                    x = a[i] if i < len(a) else "<end of file>"
                    y = b[i] if i < len(b) else "<end of file>"
                    if x != y:
                        print("C1: %s does not match data/: run python tools/qbdata/emit.py" % rel)
                        print("  line %d: committed: %s" % (i + 1, x[:160]))
                        print("  line %d: expected:  %s" % (i + 1, y[:160]))
                        break
        if bad:
            return 1
        print("emit --check: %d generated files match data/" % len(files))
        return 0
    for rel, text in sorted(files.items()):
        common.write_text(os.path.join(args.repo, *rel.split("/")), text)
    for w in warnings:
        print("WARN " + w)
    print("emit: wrote %d files" % len(files))
    return 0


if __name__ == "__main__":
    sys.exit(main())
