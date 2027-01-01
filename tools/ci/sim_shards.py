"""Splits the simulation test classes (every file under sim/ with a @Test) into the shards of sims.yml.

    python tools/ci/sim_shards.py --matrix   # the shard names as JSON; ["filter"] when $TESTS is set
    python tools/ci/sim_shards.py SHARD      # that shard's class names, one per line

Each class goes to the first shard whose pattern matches it; "rest" takes every class no pattern matches.
"""

import json
import os
import re
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TEST_ROOT = os.path.join(REPO, "QueenBee", "TeamCode", "src", "test", "java")
PACKAGE = "org.firstinspires.ftc.teamcode.sim."
# Matched against the class name below the sim package.
SHARDS = {
    "loc": r"(LocSimTest|LocFaultMatrixTest|AutoSpinSimTest)$",
    "fusion": r"(FusionScenarioTest|FusionTruthScoreTest|ModeCompareTest)$",
    "cost": r"teleop\.TuningCostTest$",   # a long report: its own job
    "teleop": r"teleop\.",
    "shot": r"shot\.",
    "auto": r"(auto|autonomy)\.",
}
REST = "rest"


def classes(root=TEST_ROOT):
    found = []
    for folder, _, names in os.walk(os.path.join(root, *PACKAGE.strip(".").split("."))):
        for name in names:
            if not name.endswith(".java"):
                continue
            path = os.path.join(folder, name)
            with open(path, encoding="utf-8") as f:
                if re.search(r"^\s*@Test\b", f.read(), re.MULTILINE):
                    found.append(os.path.relpath(path, root)[:-len(".java")].replace(os.sep, "."))
    return sorted(found)


def shard_of(cls):
    name = cls[len(PACKAGE):]
    return next((shard for shard, pattern in SHARDS.items() if re.match(pattern, name)), REST)


def main(argv):
    if argv[1] == "--matrix":
        print(json.dumps(["filter"] if os.environ.get("TESTS") else list(SHARDS) + [REST]))
        return 0
    if argv[1] not in list(SHARDS) + [REST]:
        print("unknown shard " + argv[1], file=sys.stderr)
        return 1
    picked = [c for c in classes() if shard_of(c) == argv[1]]
    if not picked:
        print("no test classes in shard " + argv[1], file=sys.stderr)
        return 1
    print("\n".join(picked))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
