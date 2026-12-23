"""Print data/field.json dimensions for comparison with field measurements. LOCAL ONLY, PRINT ONLY.

    python tools/qbdata/check_field.py

Frame F (mm), field-center frame (mm), and Pedro inches, with MEASURE on unmeasured defaults. Writes nothing.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import common  # noqa: E402
import posemath  # noqa: E402

XY_KEYS = ("flower.redWallAxis", "flower.audienceAxis")


def rows(field):
    half = field["values"]["field.size"]["value"] / 2.0
    out = []
    for key, rec in sorted(field["values"].items()):
        v = rec["value"]
        flag = " MEASURE" if "measure" in rec.get("flags", []) else ""
        if rec["unit"] != "mm":
            out.append((key, repr(v), "", rec["unit"] + flag, rec["unit"]))
            continue
        vals = v if isinstance(v, list) else [v]
        f_txt = ", ".join("%.3f" % x for x in vals)
        in_txt = ", ".join("%.3f" % (x / posemath.MM_PER_IN) for x in vals)
        cad_txt = ""
        if key in XY_KEYS or key.startswith("zone."):
            cad_txt = ", ".join("%.3f" % (x - half) for x in vals)
        out.append((key, f_txt, cad_txt, in_txt + flag, "mm"))
    return out


def main():
    field = common.load_json(os.path.join(common.DATA, "field.json"))
    print("%-24s %-40s %-40s %s" % ("key", "F (mm)", "center origin (mm)", "Pedro (in)"))
    for key, f_txt, cad_txt, in_txt, unit in rows(field):
        print("%-24s %-40s %-40s %s" % (key, f_txt, cad_txt, in_txt))
    return 0


if __name__ == "__main__":
    sys.exit(main())
