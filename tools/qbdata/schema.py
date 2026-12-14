"""Shape checks for the data files (CONFIG-GEN.md 6). Standard library only.

validate_all(docs) returns a list of plain messages (empty when every file is well formed). emit.py refuses to run
on a malformed file, so a typo in a hand file fails with a message that names the file and the key.
"""

import numbers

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


def validate_fieldlab(doc, errors):
    _schema1("fieldlab.json", doc, errors)


def validate_all(docs):
    errors = []
    validate_queen_bee(docs["queen-bee.json"], errors)
    validate_carried(docs["carried.json"], errors)
    validate_decisions(docs["decisions.json"], errors)
    validate_measured(docs["measured.json"], errors)
    validate_field(docs["field.json"], errors)
    validate_fieldlab(docs["fieldlab.json"], errors)
    return errors
