"""Read the CAD snapshot and write data/queen-bee.json (CONFIG-GEN.md 7). LOCAL ONLY: needs the CAD tree.

    python tools/qbdata/extract.py              # static snapshot mode: writes data/queen-bee.json
    python tools/qbdata/extract.py --verify     # compares with the committed data/queen-bee.json; writes nothing
    python tools/qbdata/extract.py --root DIR   # the work folder that holds cad/ (default: found above the repo)

Exit codes: 0 ok; 1 a check failed (or --verify found a difference); 2 a source is missing, blocklisted, or not on
the allowlist; 3 a stale key was asked for; 4 a witness is missing; 5 a name is UNREACHABLE.

M0 snapshot mode (2026-12-14): the CAD modules under cad/assemblies are being edited by other runs, so this reads only
the stable snapshots below and the design's own record of the CAD (code/docs/design/CONFIG-GEN.md, witness texts
only). It never imports or runs CAD code. `--cad` (the CAD's own Python, CONFIG-GEN.md 14) is not built in M0.
"""

import argparse
import fnmatch
import os
import posixpath
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import common  # noqa: E402
import derive  # noqa: E402
import devices  # noqa: E402
import manifest  # noqa: E402
import posemath  # noqa: E402

EXTRACT_VERSION = "1.0-m0-snapshot"

# Allowlist for M0 snapshot mode. A path outside it is refused (exit 2).
ALLOWLIST = [
    "cad/test/layout/*.json",
    "cad/test/layout/*/*.json",
    "cad/layout_plan.json",
    "cad/LAYOUT-PLAN.md",
    "cad/out/code_export.json",
    "review/design-review-2026-12/*.md",
    "review/design-review-2026-12/*.json",
    "review/design-review-2026-12/onshape/*.json",
    "code/docs/design/CONFIG-GEN.md",
]
# Blocklist (CONFIG-GEN.md 5.2): field CAD and models, and meshes. Refused even if a manifest asks (exit 2).
BLOCKLIST = [
    "cad/vendor/andymark/*",
    "proposal/h/field/field_official.json",
    "proposal/h/field/tools/*",
    "render/field_model.json",
    "render/*",
    "concepts/flower-H.json",
    "*.step", "*.stp", "*.stl", "*.glb", "*.gltf", "*.npy", "*.npz", "*.3mf", "*.obj",
]
# Not a stable snapshot in M0 (other runs edit it): refused with its own message.
UNSTABLE = ["cad/assemblies/*"]

CODE_EXPORT = "cad/out/code_export.json"


class ExtractError(Exception):
    def __init__(self, code, message):
        Exception.__init__(self, message)
        self.code = code


def check_path(path):
    raw = path.replace("\\", "/")
    if raw.startswith("/") or re.match(r"^[A-Za-z]:", raw) or ".." in raw.split("/"):
        raise ExtractError(2, "C3: %s is refused: absolute paths and '..' segments are never allowed (M0 review m8)" % path)
    path = posixpath.normpath(raw)
    low = path.lower()
    base = posixpath.basename(low)
    for pat in BLOCKLIST:
        exact_file = not any(c in pat for c in "*?[")
        if fnmatch.fnmatch(low, pat.lower()) or (exact_file and base == posixpath.basename(pat.lower())):
            raise ExtractError(2, "C3: %s is blocklisted (field CAD, models, or meshes never enter the repo)" % path)
    for pat in UNSTABLE:
        if fnmatch.fnmatch(path, pat):
            raise ExtractError(2, "%s is not a stable snapshot in M0 (other runs edit cad/assemblies): use a "
                                  "snapshot or a carried value" % path)
    if not any(fnmatch.fnmatch(path, pat) for pat in ALLOWLIST):
        raise ExtractError(2, "%s is not on the extract allowlist" % path)


class Sources:
    """Opens allowlisted sources once, hashes them, and caches parsed JSON and text."""

    def __init__(self, work):
        self.work = work
        self.files = {}
        self._json = {}
        self._text = {}

    def _open(self, path):
        check_path(path)
        full = common.resolve(path, self.work)
        if not os.path.isfile(full):
            raise ExtractError(2, "source missing: %s" % path)
        data = common.read_bytes(full).replace(b"\r", b"")
        self.files[path] = {"sha256": common.sha256_bytes(data), "bytes": len(data)}
        return data

    def json(self, path):
        if path not in self._json:
            import json as _json
            self._json[path] = _json.loads(self._open(path).decode("utf-8"))
        return self._json[path]

    def text(self, path):
        if path not in self._text:
            self._text[path] = self._open(path).decode("utf-8")
        return self._text[path]

    def exists(self, path):
        check_path(path)
        return os.path.isfile(common.resolve(path, self.work))


def load_stale():
    return common.load_json(os.path.join(common.HERE, "stale.json"))


def is_stale(stale, file, key=None):
    for s in stale["stale"]:
        if s["file"] == file and (s["key"] == "*" or key is None or s["key"] == key):
            return s
    return None


def check_manifest_stale(stale, carried):
    """C3: no manifest entry or carried key on the stale list."""
    for r in manifest.RECORDS:
        if r["kind"] == "json" and is_stale(stale, r["src"][0]):
            s = is_stale(stale, r["src"][0])
            raise ExtractError(3, "C3: %s reads %s, which is stale (%s): use %s" % (r["key"], r["src"][0], s["why"],
                                                                                  s["use"]))
        for prefix in stale["stale_value_prefixes"]:
            if r["key"].split(".")[-1].startswith(prefix) or r["key"].startswith(prefix):
                raise ExtractError(3, "C3: manifest key %s uses the retired name %s" % (r["key"], prefix))
    for key, rec in carried["values"].items():
        s = is_stale(stale, rec.get("file", ""))
        if s:
            raise ExtractError(3, "C3: carried %s cites %s, which is stale (%s): use %s" % (key, rec["file"], s["why"],
                                                                                          s["use"]))


def check_witnesses(src, carried):
    """C4: every carried value's witness still matches its source file."""
    problems = []
    entries = list(carried["values"].items())
    if "clearance_interim" in carried:
        entries.append(("clearance_interim", carried["clearance_interim"]))
    for key, rec in entries:
        if "witness" not in rec:
            if "verify" not in rec.get("flags", []):
                problems.append("C4: carried %s has no witness and is not flagged verify" % key)
            continue
        text = src.text(rec["file"])
        if not re.search(rec["witness"], text):
            problems.append("C4: witness %r not found in %s: the source changed near %s; re-read it"
                            % (rec["witness"], rec["file"], key))
    return problems


def read_record(r, src, carried, values, warnings):
    """One non-derived record -> dict(value, status, flags, source)."""
    kind = r["kind"]
    if kind == "json":
        path, jpath = r["src"]
        try:
            value = common.json_path(src.json(path), jpath)
        except KeyError as exc:
            raise ExtractError(1, "%s: %s in %s" % (r["key"], exc, path))
        if r.get("reduce") == "max":
            value = max(value)
        elif r.get("reduce") == "min":
            value = min(value)
        return dict(value=value, status=r["status"], flags=list(r["flags"]) + ["verify"],
                    source={"kind": "json", "file": path, "key": _path_text(jpath)})
    if kind == "carried":
        rec = carried["values"].get(r["key"])
        if rec is None:
            raise ExtractError(1, "%s: no entry in data/carried.json" % r["key"])
        out = dict(value=rec["value"], status=rec["status"], flags=list(rec.get("flags", [])),
                   source={"kind": "carried", "file": rec.get("file", ""), "witness": rec.get("witness", "")})
        if "candidates" in rec:
            out["candidates"] = rec["candidates"]
        return out
    if kind == "cad_call":
        call, field, fallback = r["src"]
        if src.exists(CODE_EXPORT):
            doc = src.json(CODE_EXPORT)
            try:
                value = common.json_path(doc, call.split(".")[1:] + [field])
                return dict(value=value, status="LAYOUT", flags=["verify"],
                            source={"kind": "cad_call", "file": CODE_EXPORT, "key": "%s.%s" % (call, field)})
            except KeyError:
                pass
        fb = values.get(fallback)
        if fb is None:
            raise ExtractError(1, "%s: cad_call %s has no fallback value %s" % (r["key"], call, fallback))
        warnings.append("%s: %s not available (no %s): using the carried fallback %s" % (r["key"], call, CODE_EXPORT,
                                                                                       fallback))
        return dict(value=fb["value"], status=fb["status"], flags=sorted(set(fb["flags"]) | {"verify"}),
                    source={"kind": "carried", "file": fb["source"]["file"], "witness": fb["source"]["witness"],
                            "fallback_for": "cad_call %s" % call})
    if kind == "ast":
        raise ExtractError(5, "%s: ast records are off in M0 snapshot mode (cad/assemblies is not stable)" % r["key"])
    raise ExtractError(1, "%s: unknown kind %s" % (r["key"], kind))


def _path_text(jpath):
    out = []
    for p in jpath:
        if isinstance(p, dict):
            out.append("[%s~%r%s]" % (p["field"], p["has"], " all" if p.get("all") else ""))
        else:
            out.append("." + str(p) if isinstance(p, str) else "[%d]" % p)
    return "".join(out).lstrip(".")


def compute_derived(values, decision_values=None, strict=True):
    """Fill every derived record whose inputs exist, in manifest order. decision_values supplies decision-only keys
    (emit passes them; extract does not, so records that need a decision are left to emit)."""
    for key, rec in (decision_values or {}).items():
        values[key] = rec
    for r in manifest.RECORDS:
        if r["kind"] != "derived":
            continue
        fn, inputs = r["src"]
        if any(k not in values for k in inputs):
            if strict:
                raise ExtractError(1, "%s: derived input missing (%s)" % (r["key"], ", ".join(k for k in inputs
                                                                                           if k not in values)))
            continue
        args = [values[k]["value"] for k in inputs]
        value = derive.FUNCS[fn](*args)
        if isinstance(value, float):
            value = round(value, 12)
        elif isinstance(value, list):
            value = [round(v, 12) if isinstance(v, float) else v for v in value]
        status = common.worst_status(values[k]["status"] for k in inputs)
        flags = sorted(set(f for k in inputs for f in values[k]["flags"]))
        values[r["key"]] = dict(value=value, status=status, flags=flags,
                                source={"kind": "derived", "fn": fn, "inputs": list(inputs)})
    return values


def release_geometry(values):
    """The inputs posemath.release needs, from config values (CAD units)."""
    v = lambda k: values[k]["value"]  # noqa: E731
    return dict(shaft=tuple(v("shooter.mainShaft")), rollerRest=tuple(v("shooter.rollerRest")),
                hoodJ=tuple(v("shooter.hoodJ")), phiStow=v("shooter.hoodPhiStow"),
                floatDegAtMax=v("shooter.floatDegAtMax"), floatMax=v("shooter.floatMax"),
                stopHigh=v("hood.stopHigh"), rMain=v("shooter.mainWheelDiameter") / 2.0,
                rRoller=v("shooter.rollerDiameter") / 2.0, axis=tuple(v("turret.axis")))


GOLDEN_TURRET_POSES = [(0.0, 0.0), (90.0, 150.0), (-200.0, 0.0), (180.0, 0.0), (-90.0, 75.0), (45.0, 30.0),
                       (200.0, 150.0)]
GOLDEN_HOODS = [45, 62, 80]


def golden_points(values):
    """CAD (posemath) points at named poses for the golden-pose test (check C8)."""
    axis = tuple(values["turret.axis"]["value"])
    pts = []
    lens = values["limelight.lens"]["value"]
    lens_t = posemath.cad_to_turret(lens, axis)
    for th, h in GOLDEN_TURRET_POSES:
        pts.append(dict(name="limelight.lens", kind="point", pose={"turret": th, "lift": h},
                        input_turret_mm=[round(c, 9) for c in lens_t],
                        robot_mm=[round(c, 9) for c in posemath.turret_to_robot(lens_t, th, h, axis)]))
    g = release_geometry(values)
    for ball, fkey in (("POLLEN", "shooter.floatPollen"), ("NECTAR", "shooter.floatNectar")):
        f = values[fkey]["value"]
        for hood in GOLDEN_HOODS:
            r = posemath.release(float(hood), f, g)
            rel_t = (r["center_xz"][0] - axis[0], 0.0, r["center_xz"][1])
            for th, h in ((0.0, 0.0), (90.0, 150.0), (-200.0, 40.0)):
                pts.append(dict(name="shot.release." + ball.lower(), kind="release",
                                pose={"turret": th, "lift": h, "hood": hood, "ball": ball},
                                input_turret_mm=[round(c, 9) for c in rel_t],
                                robot_mm=[round(c, 9) for c in posemath.turret_to_robot(rel_t, th, h, axis)]))
    return {"source": "posemath", "points": pts}


def wiring_cables(src):
    doc = src.json(manifest.WIRING_PARTS)
    runs = {}
    for part in doc.values():
        attrs = part.get("attrs") or {}
        if not attrs.get("wiring"):
            continue
        run = part.get("name", "").split(" segment")[0]
        for cid in attrs.get("cables") or []:
            runs.setdefault(cid, set()).add(run)
    return {cid: sorted(r) for cid, r in runs.items()}


PORT_FIELDS = ["cable", "name", "const", "xml", "java", "module", "disconnect", "part", "job", "note", "role",
               "internal", "power_only", "renamed_from", "spm", "hub_port", "hub", "kind", "port", "port_hi",
               "status", "flags", "cad_runs", "retired"]


def build(work):
    """Build the queen-bee.json document. Returns (doc, warnings). Raises ExtractError."""
    src = Sources(work)
    stale = load_stale()
    carried_path = os.path.join(common.DATA, "carried.json")
    carried = common.load_json(carried_path)
    check_manifest_stale(stale, carried)
    problems = check_witnesses(src, carried)
    if problems:
        raise ExtractError(4, "\n".join(problems))
    warnings = []
    values = {}
    for r in manifest.RECORDS:
        if r["kind"] in ("derived", "decision"):
            continue
        rec = read_record(r, src, carried, values, warnings)
        rec.update(unit=r["unit"], frame=r["frame"])
        if r["note"]:
            rec["note"] = r["note"]
        values[r["key"]] = rec
    compute_derived(values, strict=False)
    for r in manifest.RECORDS:
        if r["key"] in values:
            values[r["key"]].setdefault("unit", r["unit"])
            values[r["key"]].setdefault("frame", r["frame"])
            if r["note"]:
                values[r["key"]].setdefault("note", r["note"])
    cables = wiring_cables(src)
    rows, errors, wwarn = devices.join(cables)
    errors += devices.check_rows(rows)[0]
    errors += devices.wiring_rule_problems(rows)
    errors += devices.limelight_rides_turret(rows, cables)
    if errors:
        raise ExtractError(1, "\n".join(errors))
    warnings += wwarn
    conflicts = []
    for key, rec in sorted(values.items()):
        if rec.get("candidates"):
            conflicts.append({"key": key, "candidates": rec["candidates"]})
    warnings.append("snapshot mode: CAD variant switches (QB_LL, QB_R21, QB_M09, QB_U3) live in cad/assemblies and "
                    "were not read; check C7 for variants runs when cad/assemblies is a stable input")
    doc = {
        "schema": 1,
        "generator": {
            "extract": EXTRACT_VERSION, "mode": "static-snapshot",
            "manifest_sha256": common.sha256_text_file(os.path.join(common.HERE, "manifest.py")),
            "devices_sha256": common.sha256_text_file(os.path.join(common.HERE, "devices.py")),
            "posemath_sha256": common.sha256_text_file(os.path.join(common.HERE, "posemath.py")),
            "derive_sha256": common.sha256_text_file(os.path.join(common.HERE, "derive.py")),
        },
        "inputs": {"carried_sha256": common.sha256_text_file(carried_path), "files": dict(sorted(src.files.items()))},
        "variants": None,
        "cad_stage": "LAYOUT",
        "values": dict(sorted(values.items())),
        "ports": [{k: row.get(k) for k in PORT_FIELDS} for row in rows],
        "golden": golden_points(values),
        "conflicts": conflicts,
        "report": {"warnings": sorted(warnings), "unreachable_asked": []},
    }
    return doc, warnings


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--verify", action="store_true", help="compare with the committed queen-bee.json; write nothing")
    ap.add_argument("--root", help="the work folder that holds cad/ (default: found above the repo)")
    ap.add_argument("--cad", action="store_true", help="not built in M0")
    args = ap.parse_args(argv)
    if args.cad:
        print("extract.py --cad is not built in M0 (it needs the CAD's CadQuery environment; stage ends and approval)")
        return 2
    work = os.path.abspath(args.root) if args.root else common.find_work_folder()
    if work is None:
        print("No work folder with cad/ found above the repo: extract.py is local only (use --root)")
        return 2
    try:
        doc, warnings = build(work)
    except ExtractError as exc:
        print(str(exc))
        return exc.code
    text = common.dumps(doc)
    out = os.path.join(common.DATA, "queen-bee.json")
    if args.verify:
        if not os.path.isfile(out):
            print("data/queen-bee.json does not exist: run extract.py")
            return 1
        old = common.load_json(out)
        diffs = diff_docs(old, doc)
        if diffs:
            print("data/queen-bee.json differs from the CAD snapshot:")
            for d in diffs:
                print("  " + d)
            return 1
        print("data/queen-bee.json matches the CAD snapshot (%d values, %d ports)" % (len(doc["values"]),
                                                                                    len(doc["ports"])))
        return 0
    old = common.load_json(out) if os.path.isfile(out) else None
    common.write_text(out, text)
    for w in warnings:
        print("WARN " + w)
    if old is not None:
        diffs = diff_docs(old, doc)
        print("%d changes against the previous queen-bee.json" % len(diffs))
        for d in diffs[:60]:
            print("  " + d)
    print("wrote data/queen-bee.json: %d values, %d ports, %d golden points" % (len(doc["values"]), len(doc["ports"]),
                                                                              len(doc["golden"]["points"])))
    return 0


def diff_docs(old, new):
    out = []
    ov, nv = old.get("values", {}), new.get("values", {})
    for k in sorted(set(ov) | set(nv)):
        a, b = ov.get(k), nv.get(k)
        if a is None:
            out.append("%s added: %r (%s)" % (k, b["value"], b["status"]))
        elif b is None:
            out.append("%s removed" % k)
        elif a.get("value") != b.get("value") or a.get("status") != b.get("status"):
            out.append("%s: %r %s -> %r %s" % (k, a.get("value"), a.get("status"), b.get("value"), b.get("status")))
    for section in ("ports", "golden", "inputs", "generator", "conflicts"):
        if old.get(section) != new.get(section):
            out.append("%s changed" % section)
    return out


if __name__ == "__main__":
    sys.exit(main())
