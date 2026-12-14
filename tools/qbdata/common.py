"""Shared helpers for extract.py and emit.py. Standard library only."""

import hashlib
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))  # the git repo root (code/, or a worktree of it)
DATA = os.path.join(REPO, "data")

STATUS_ORDER = ["FINAL", "MEASURED", "LAYOUT", "CHANGING", "CONFLICT"]
STATUSES = set(STATUS_ORDER)
OPEN_STATUSES = {"LAYOUT", "CHANGING", "CONFLICT"}


def find_work_folder(start=REPO):
    """The Queen Bee work folder: the nearest folder at or above `start`'s parent that holds cad/ (it also holds
    review/, proposal/, and code/). Returns None when there is none (CI)."""
    cur = os.path.dirname(os.path.abspath(start))
    while True:
        if os.path.isdir(os.path.join(cur, "cad")):
            return cur
        parent = os.path.dirname(cur)
        if parent == cur:
            return None
        cur = parent


def resolve(path, work):
    """Source paths start at the work folder; a path starting with "code/" is inside this repo (or worktree)."""
    if path.startswith("code/"):
        return os.path.join(REPO, *path[len("code/"):].split("/"))
    if work is None:
        raise FileNotFoundError("no work folder (the CAD tree) for %s: run extract.py locally with --root" % path)
    return os.path.join(work, *path.split("/"))


def read_bytes(path):
    with open(path, "rb") as handle:
        return handle.read()


def sha256_bytes(data):
    return hashlib.sha256(data).hexdigest()


def sha256_text_file(path):
    """SHA-256 of a text file with every CR removed (so a CRLF checkout hashes like LF)."""
    return sha256_bytes(read_bytes(path).replace(b"\r", b""))


def load_json(path):
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def dumps(obj):
    """Canonical JSON for the committed data files: sorted keys, one-space indent, LF, trailing newline."""
    return json.dumps(obj, indent=1, sort_keys=True, ensure_ascii=True) + "\n"


def write_text(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write(text)


def read_text(path):
    with open(path, "r", encoding="utf-8", newline="") as handle:
        return handle.read().replace("\r\n", "\n")


def worst_status(statuses):
    best = "FINAL"
    for s in statuses:
        if s is None:
            continue
        if STATUS_ORDER.index(s) > STATUS_ORDER.index(best):
            best = s
    return best


def canon_value(v):
    """A canonical text form of a value for hashes: numbers as repr(float), lists recursively."""
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, float)):
        return repr(float(v))
    if isinstance(v, (list, tuple)):
        return "[" + ",".join(canon_value(x) for x in v) + "]"
    if v is None:
        return "null"
    return json.dumps(v)


def hash_values(pairs):
    """SHA-256 hex of key=value lines (keys sorted)."""
    lines = ["%s=%s" % (k, canon_value(v)) for k, v in sorted(pairs)]
    return sha256_bytes(("\n".join(lines) + "\n").encode("utf-8"))


def json_path(doc, path):
    """Follow a manifest json path: keys, indexes, and selectors {"field": f, "has": text[, "all": True]}."""
    cur = [doc]
    many = False
    for part in path:
        nxt = []
        for item in cur:
            if isinstance(part, dict):
                if not isinstance(item, list):
                    raise KeyError("selector %r on a non-list" % (part,))
                hits = [x for x in item if isinstance(x, dict) and part["has"] in str(x.get(part["field"], ""))]
                if not hits:
                    raise KeyError("no list item with %s containing %r" % (part["field"], part["has"]))
                if part.get("all"):
                    many = True
                    nxt.extend(hits)
                else:
                    nxt.append(hits[0])
            else:
                try:
                    nxt.append(item[part])
                except (KeyError, IndexError, TypeError):
                    raise KeyError("no element %r" % (part,))
        cur = nxt
    return cur if many else cur[0]


def is_close(a, b, tol=1e-9):
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(is_close(x, y, tol) for x, y in zip(a, b))
    if isinstance(a, bool) or isinstance(b, bool) or isinstance(a, str) or isinstance(b, str):
        return a == b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return math.isclose(float(a), float(b), rel_tol=0.0, abs_tol=tol)
    return a == b
