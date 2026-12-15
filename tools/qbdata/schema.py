"""Shape checks for the data files (CONFIG-GEN.md 6). Standard library only.

validate_all(docs) returns a list of plain messages (empty when every file is well formed). emit.py refuses to run
on a malformed file, so a typo in a hand file fails with a message that names the file and the key.
"""

import numbers
import re

STATUSES = {"FINAL", "LAYOUT", "CHANGING", "MEASURED", "CONFLICT"}
FLAGS = {"verify", "est"}
# field.json only: "measure" marks a manual-derived default still to be measured (docs/FIELD-MEASURE.md).
FIELD_FLAGS = FLAGS | {"measure"}
FIELD_MAX_NUMBERS = 150
FIELD_MAX_ARRAY = 8


def _num(x):
    return isinstance(x, numbers.Number) and not isinstance(x, bool)


def _value_ok(v):
    if v is None or isinstance(v, (bool, str)) or _num(v):
        return True
    if isinstance(v, list):
        return all(_value_ok(x) for x in v)
    return False


def _schema1(name, doc, errors):
    if not isinstance(doc, dict) or doc.get("schema") != 1:
        errors.append("%s: missing \"schema\": 1" % name)
        return False
    return True


def validate_record(name, key, rec, errors, need_witness=False, flags=FLAGS):
    where = "%s %s" % (name, key)
    if not isinstance(rec, dict):
        errors.append("%s: not an object" % where)
        return
    if "value" not in rec or not _value_ok(rec["value"]):
        errors.append("%s: missing or bad value" % where)
    if not isinstance(rec.get("unit"), str):
        errors.append("%s: missing unit" % where)
    if "status" in rec and rec["status"] not in STATUSES:
        errors.append("%s: unknown status %r" % (where, rec["status"]))
    for f in rec.get("flags", []):
        if f not in flags:
            errors.append("%s: unknown flag %r" % (where, f))
    if need_witness:
        if "witness" in rec and not rec.get("file"):
            errors.append("%s: a witness needs a file" % where)
        if "witness" not in rec and "verify" not in rec.get("flags", []):
            errors.append("%s: no witness and not flagged verify (CONFIG-GEN.md 6.2)" % where)
        if rec.get("status") == "CONFLICT" and not rec.get("candidates"):
            errors.append("%s: CONFLICT needs candidates" % where)


def validate_queen_bee(doc, errors):
    n = "queen-bee.json"
    if not _schema1(n, doc, errors):
        return
    for k in ("generator", "inputs", "values", "ports", "golden", "conflicts", "report"):
        if k not in doc:
            errors.append("%s: missing %s" % (n, k))
    for key, rec in doc.get("values", {}).items():
        validate_record(n, key, rec, errors)
        if "source" not in rec or "kind" not in rec.get("source", {}):
            errors.append("%s %s: missing source.kind" % (n, key))
    for i, p in enumerate(doc.get("ports", [])):
        for k in ("name", "hub", "kind", "port", "port_hi", "module", "disconnect", "status", "flags"):
            if k not in p:
                errors.append("%s ports[%d]: missing %s" % (n, i, k))
    if "carried_sha256" not in doc.get("inputs", {}):
        errors.append("%s: inputs.carried_sha256 missing" % n)


def validate_carried(doc, errors):
    n = "carried.json"
    if not _schema1(n, doc, errors):
        return
    for key, rec in doc.get("values", {}).items():
        validate_record(n, key, rec, errors, need_witness=True)
    cl = doc.get("clearance_interim")
    if not isinstance(cl, dict) or not cl.get("rules") or "grid" not in cl:
        errors.append("%s: clearance_interim needs grid and rules" % n)


def validate_decisions(doc, errors):
    n = "decisions.json"
    if not _schema1(n, doc, errors):
        return
    ap = doc.get("approval", {})
    for k in ("cad_approved", "approved_on", "stage", "design_frozen"):
        if k not in ap:
            errors.append("%s: approval.%s missing" % (n, k))
    if ap.get("design_frozen") and not ap.get("cad_approved"):
        errors.append("%s: design_frozen needs cad_approved (CONFIG-GEN.md 14)" % n)
    if not isinstance(doc.get("variants"), dict):
        errors.append("%s: variants missing" % n)
    for did, d in doc.get("decisions", {}).items():
        if not d.get("date") or not d.get("what") or not isinstance(d.get("values"), dict):
            errors.append("%s decision %s: needs date, what, values" % (n, did))
            continue
        for k, pair in d["values"].items():
            if not (isinstance(pair, list) and len(pair) == 2 and isinstance(pair[1], str)):
                errors.append("%s decision %s %s: value must be [value, unit]" % (n, did, k))
    for k, rec in doc.get("interim", {}).items():
        if "value" not in rec or "why" not in rec:
            errors.append("%s interim %s: needs value and why" % (n, k))


def validate_measured(doc, errors):
    n = "measured.json"
    if not _schema1(n, doc, errors):
        return
    for key, rec in doc.get("values", {}).items():
        validate_record(n, key, rec, errors)
        for k in ("date", "by", "method"):
            if not rec.get(k):
                errors.append("%s %s: needs %s (CONFIG-GEN.md 6.4)" % (n, key, k))


def validate_field(doc, errors):
    n = "field.json"
    if not _schema1(n, doc, errors):
        return
    total = 0
    for key, rec in doc.get("values", {}).items():
        validate_record(n, key, rec, errors, flags=FIELD_FLAGS)
        if not rec.get("source"):
            errors.append("%s %s: needs a source line" % (n, key))
        if "measure" in rec.get("flags", []) and not rec.get("note", "").startswith("[MEASURE"):
            errors.append("%s %s: a measure flag needs a note that starts \"[MEASURE\" and states the default's "
                          "derivation" % (n, key))
        v = rec.get("value")
        if isinstance(v, list):
            if len(v) > FIELD_MAX_ARRAY:
                errors.append("%s %s: array of %d numbers (limit %d, check C17)" % (n, key, len(v), FIELD_MAX_ARRAY))
            if any(isinstance(x, list) for x in v):
                errors.append("%s %s: nested arrays are not allowed (no polygons or meshes, check C17)" % (n, key))
            total += len(v)
        else:
            total += 1
    if total > FIELD_MAX_NUMBERS:
        errors.append("%s: %d numbers (limit %d, check C17)" % (n, total, FIELD_MAX_NUMBERS))


# fieldlab.json (M2-PLAN.md 3.3, G1): {"schema": 1, "note": ..., "values": {section: {...}}}. The sections FieldLab
# writes in M2, with their top-level keys; later cards' names are reserved and must stay empty until their card exists.
FIELDLAB_SECTIONS = {
    "txCostsMs": {"bulkCH", "bulkEH", "i2cPinpoint", "i2cImu", "i2cColorV3", "i2cRev2mStatus", "i2cRev2mRange",
                  "writeMotorCH", "writeMotorEH", "writeServo", "writeCrServo", "modeChange", "batteryRead",
                  "currentRead", "rev2mGetDistance", "rev2mNote", "ehTimeout", "i2cFail", "overCurrentBitInBulk"},
    "loopPeriodMs": {"empty", "quiet", "busy", "floorMs", "spikes", "gc", "worker", "threads", "firstTwoS"},
    "cpuFactor": {"hubNsPerCall", "spreadPct", "k7", "surfaceRebuildEstimateS"},
    "limelight": {"latencyMs", "captureFormGapMs", "fps", "turn"},
    "hiveTags": {"red", "blue", "rowFit", "idOrder", "tapeCheckMm", "mount"},
    "sdStall": {"good", "slow"},
    "pinpointFacts": {"firmware", "crcOn", "resetMs", "recalibrateMs", "headingAfterRecalibrate",
                      "writeDuringCalibrating", "afterPowerCycle", "turnDuringZeroDegPerDeg", "unplugWithCrc",
                      "imuDriftDeg"},
}
FIELDLAB_RESERVED = ("fieldCheck", "pinpoint", "drive", "impact", "wallSensors", "hiveTip", "balls", "videoSync",
                     "kineticCost")
FIELDLAB_META = ("date", "by", "field", "method", "sdk", "hub", "fieldlab", "samples", "raw")
FIELDLAB_ROWFIT = ("tagRowUp", "tagRowDown", "offsetAlong")
_ISO_DATE = re.compile(r"^\d{4}-\d{2}-\d{2}$")
_INITIALS = re.compile(r"^[A-Z]{2,3}$")
_METHOD = re.compile(r"^FL-\d{2}/\d+$")
_SHA256 = re.compile(r"^[0-9a-f]{64}$")
_DIST_ORDER = ("p50", "p95", "p99", "max")


def _is_distribution(node):
    return isinstance(node, dict) and "n" in node and "p50" in node


def _validate_distribution(where, d, errors):
    for k in ("n",) + _DIST_ORDER + ("mean", "binWidth", "bins"):
        if k not in d:
            errors.append("%s: distribution missing %s" % (where, k))
            return
    if not isinstance(d["n"], int) or isinstance(d["n"], bool) or d["n"] < 0:
        errors.append("%s: n must be a whole number, 0 or more" % where)
    for k in _DIST_ORDER + ("mean",):
        if not _num(d[k]) or d[k] < 0:
            errors.append("%s: %s must be a number, 0 or more" % (where, k))
            return
    for a, b in zip(_DIST_ORDER, _DIST_ORDER[1:]):
        if d[a] > d[b]:
            errors.append("%s: %s %r is above %s %r (a distribution is ordered)" % (where, a, d[a], b, d[b]))
    if not _num(d["binWidth"]) or d["binWidth"] <= 0:
        errors.append("%s: binWidth must be above 0" % where)
    bins = d["bins"]
    if not isinstance(bins, list) or not all(isinstance(x, int) and not isinstance(x, bool) and x >= 0 for x in bins):
        errors.append("%s: bins must be whole counts, 0 or more" % where)
    elif isinstance(d["n"], int) and sum(bins) != d["n"]:
        errors.append("%s: bins hold %d samples, n is %d" % (where, sum(bins), d["n"]))


def _walk_fieldlab(where, node, errors):
    """Every string free of '@' (initials only, never an address), every distribution well formed."""
    if isinstance(node, dict):
        if _is_distribution(node):
            _validate_distribution(where, node, errors)
        for k, v in node.items():
            if "@" in str(k):
                errors.append("%s: a key holds '@' (no addresses in fieldlab.json)" % where)
            _walk_fieldlab("%s.%s" % (where, k), v, errors)
    elif isinstance(node, list):
        for i, v in enumerate(node):
            _walk_fieldlab("%s[%d]" % (where, i), v, errors)
    elif isinstance(node, str):
        if "@" in node:
            errors.append("%s: holds '@' (initials only, no addresses in fieldlab.json)" % where)
    elif node is not None and not isinstance(node, bool) and not _num(node):
        errors.append("%s: not a JSON value" % where)
    elif _num(node) and (node != node or node in (float("inf"), float("-inf"))):
        errors.append("%s: not a finite number" % where)


def _validate_fieldlab_meta(where, meta, errors):
    if not isinstance(meta, dict):
        errors.append("%s: missing meta" % where)
        return
    for k in FIELDLAB_META:
        if k not in meta:
            errors.append("%s.meta: missing %s" % (where, k))
    if "date" in meta and not (isinstance(meta["date"], str) and _ISO_DATE.match(meta["date"])):
        errors.append("%s.meta.date: not an ISO date (yyyy-mm-dd)" % where)
    if "by" in meta and not (isinstance(meta["by"], str) and _INITIALS.match(meta["by"])):
        errors.append("%s.meta.by: 2 or 3 capital initials only, never a name or an address" % where)
    if "method" in meta and not (isinstance(meta["method"], str) and _METHOD.match(meta["method"])):
        errors.append("%s.meta.method: must be FL-xx/N" % where)
    for k in ("field", "sdk", "hub", "fieldlab"):
        if k in meta and not isinstance(meta[k], str):
            errors.append("%s.meta.%s: must be text" % (where, k))
    if "samples" in meta and not (isinstance(meta["samples"], int) and not isinstance(meta["samples"], bool)
                                  and meta["samples"] >= 0):
        errors.append("%s.meta.samples: must be a whole number, 0 or more" % where)
    raw = meta.get("raw")
    if "raw" in meta:
        if not isinstance(raw, list):
            errors.append("%s.meta.raw: must be a list of {file, sha256}" % where)
        else:
            for i, r in enumerate(raw):
                if not (isinstance(r, dict) and isinstance(r.get("file"), str) and r["file"]
                        and "/" not in r["file"] and "\\" not in r["file"]
                        and isinstance(r.get("sha256"), str) and _SHA256.match(r["sha256"])):
                    errors.append("%s.meta.raw[%d]: needs a bare file name and a 64-digit lowercase sha256"
                                  % (where, i))


def _validate_row_fit(where, fit, errors):
    """rowFit holds one or more of its three pairs (a row FL-10 never saw is left out; emit.py keeps that default)."""
    if not isinstance(fit, dict) or not fit:
        errors.append("%s: rowFit must be an object with tagRowUp, tagRowDown, or offsetAlong" % where)
        return
    for k, v in fit.items():
        if k not in FIELDLAB_ROWFIT:
            errors.append("%s.rowFit: unknown key %s" % (where, k))
            continue
        if not (isinstance(v, list) and len(v) == 2 and all(_num(x) for x in v)):
            errors.append("%s.rowFit.%s: must be a pair of numbers (mm)" % (where, k))
            continue
        if any(x < 0 for x in v):
            errors.append("%s.rowFit.%s: values are distances, 0 or more" % (where, k))
        if k == "offsetAlong" and v[0] >= v[1]:
            errors.append("%s.rowFit.offsetAlong: inner %r must be below outer %r" % (where, v[0], v[1]))


def validate_fieldlab(doc, errors):
    n = "fieldlab.json"
    if not _schema1(n, doc, errors):
        return
    for k in doc:
        if k not in ("schema", "note", "values"):
            errors.append("%s: unknown top-level key %s (sections go under values, M2-PLAN.md G1)" % (n, k))
    values = doc.get("values")
    if not isinstance(values, dict):
        errors.append("%s: values must be an object" % n)
        return
    _walk_fieldlab(n, doc, errors)
    for name, sec in values.items():
        where = "%s %s" % (n, name)
        if name in FIELDLAB_RESERVED:
            if sec not in ({}, None):
                errors.append("%s: reserved for a later card, must stay empty in M2" % where)
            continue
        if name not in FIELDLAB_SECTIONS:
            errors.append("%s: unknown section" % where)
            continue
        if not isinstance(sec, dict):
            errors.append("%s: not an object" % where)
            continue
        _validate_fieldlab_meta(where, sec.get("meta"), errors)
        for k in sec:
            if k != "meta" and k not in FIELDLAB_SECTIONS[name]:
                errors.append("%s: unknown key %s" % (where, k))
        if name == "hiveTags" and "rowFit" in sec:
            _validate_row_fit(where, sec["rowFit"], errors)


def validate_all(docs):
    errors = []
    validate_queen_bee(docs["queen-bee.json"], errors)
    validate_carried(docs["carried.json"], errors)
    validate_decisions(docs["decisions.json"], errors)
    validate_measured(docs["measured.json"], errors)
    validate_field(docs["field.json"], errors)
    validate_fieldlab(docs["fieldlab.json"], errors)
    return errors
