"""Commit-metadata guard (TEST-PLAN.md 10.2). Standard library only.

    python tools/guards/check_authors.py --report         # prints the author and committer addresses; exit 0
    python tools/guards/check_authors.py                  # exit 1 if any address is not a GitHub noreply address
    python tools/guards/check_authors.py --range A..B     # only the commits in a range (the pre-push hook)

Report only (the user's decision, 2026-12-14: the public repo keeps its author addresses): CI runs it with --report.
This file holds no address.
"""

import argparse
import os
import re
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
NOREPLY = re.compile(r"^[A-Za-z0-9._%+-]+@users\.noreply\.github\.com$")


def commit_addresses(repo, rev_range=None):
    """{address: number of commits that carry it as author or committer}."""
    cmd = ["git", "log", "--format=%ae %ce"]
    if rev_range:
        cmd.append(rev_range)
    out = subprocess.run(cmd, cwd=repo, capture_output=True, check=True).stdout.decode("utf-8", errors="replace")
    return count_addresses(out.splitlines())


def count_addresses(lines):
    counts = {}
    for line in lines:
        for addr in set(line.split()):
            counts[addr] = counts.get(addr, 0) + 1
    return counts


def bad_addresses(counts):
    return sorted(a for a in counts if not NOREPLY.match(a))


def masked(addr):
    """A non-noreply address printed as its domain only, so CI logs never hold it (M0 review m7)."""
    at = addr.rfind("@")
    return "***" + (addr[at:] if at >= 0 else "")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--report", action="store_true", help="print only; exit 0 (how CI runs it)")
    ap.add_argument("--range", help="a git revision range (default: the whole history)")
    args = ap.parse_args(argv)
    counts = commit_addresses(REPO, args.range)
    bad = bad_addresses(counts)
    for a in sorted(counts):
        print("%s %s (%d commits)" % ("ok  " if a not in bad else "NOT NOREPLY", a if a not in bad else masked(a),
                                      counts[a]))
    if not bad:
        print("check_authors: every address is a GitHub noreply address")
        return 0
    print("check_authors: %d address(es) are not GitHub noreply addresses" % len(bad))
    if args.report:
        print("check_authors: report only")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
