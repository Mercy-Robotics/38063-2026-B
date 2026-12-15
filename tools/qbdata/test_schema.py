import copy
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import common  # noqa: E402
import schema  # noqa: E402


def load(name):
    return common.load_json(os.path.join(common.DATA, name))


class SchemaTest(unittest.TestCase):
    def test_the_committed_files_are_well_formed(self):
        docs = {n: load(n) for n in ("queen-bee.json", "carried.json", "decisions.json", "measured.json",
                                     "field.json", "fieldlab.json")}
        self.assertEqual(schema.validate_all(docs), [])

    def test_field_json_shape_limits(self):
        f = load("field.json")
        bad = copy.deepcopy(f)
        bad["values"]["zone.poly"] = {"value": [[0.0, 1.0], [2.0, 3.0]], "unit": "mm", "source": "x"}
        errors = []
        schema.validate_field(bad, errors)
        self.assertTrue(any("nested" in e for e in errors))
        bad = copy.deepcopy(f)
        bad["values"]["zone.long"] = {"value": [0.0] * 9, "unit": "mm", "source": "x"}
        errors = []
        schema.validate_field(bad, errors)
        self.assertTrue(any("limit 8" in e for e in errors))
        bad = copy.deepcopy(f)
        for i in range(120):
            bad["values"]["n.%d" % i] = {"value": 1.0, "unit": "mm", "source": "x"}
        errors = []
        schema.validate_field(bad, errors)
        self.assertTrue(any("limit 150" in e for e in errors))

    def test_field_measure_flag(self):
        f = load("field.json")
        measured = [k for k, rec in f["values"].items() if "measure" in rec.get("flags", [])]
        self.assertTrue(measured)
        for k in measured:
            self.assertTrue(f["values"][k]["note"].startswith("[MEASURE"), k)
        bad = copy.deepcopy(f)
        bad["values"]["n.x"] = {"value": 1.0, "unit": "mm", "source": "x", "flags": ["measure"]}
        errors = []
        schema.validate_field(bad, errors)
        self.assertTrue(any("measure flag needs a note" in e for e in errors))
        bad["values"]["n.x"]["note"] = "Synthetic [MEASURE] in the middle"
        errors = []
        schema.validate_field(bad, errors)
        self.assertTrue(any("measure flag needs a note" in e for e in errors))
        bad["values"]["n.x"]["note"] = "[MEASURE] Synthetic: half of 2.0"
        errors = []
        schema.validate_field(bad, errors)
        self.assertEqual(errors, [])
        errors = []
        schema.validate_queen_bee({"schema": 1, "values": {"a.b": {
            "value": 1.0, "unit": "mm", "flags": ["measure"], "date": "d", "by": "b", "method": "m"}}}, errors)
        self.assertTrue(any("unknown flag" in e for e in errors))

    def test_measured_records_need_date_by_and_method(self):
        errors = []
        schema.validate_measured({"schema": 1, "values": {"lift.travel": {"value": 150.0, "unit": "mm"}}}, errors)
        self.assertEqual(len(errors), 3)

    def test_design_frozen_needs_approval(self):
        d = load("decisions.json")
        d["approval"]["design_frozen"] = True
        errors = []
        schema.validate_decisions(d, errors)
        self.assertTrue(any("design_frozen" in e for e in errors))


FULL_FIXTURE = os.path.join(common.REPO, "shared", "fieldmath", "src", "test", "resources", "fieldlab",
                            "full-fixture.json")


def dist(p50, n=4, width=0.1):
    """A small synthetic distribution: n samples at p50 and one at twice p50."""
    v = [p50] * (n - 1) + [2 * p50]
    bins = [0] * 200
    for x in v:
        bins[min(int(x / width), 199)] += 1
    return {"n": n, "p50": p50, "p95": 2 * p50, "p99": 2 * p50, "max": 2 * p50, "mean": sum(v) / n,
            "binWidth": width, "bins": bins}


def meta(card):
    return {"date": "2027-01-03", "by": "ZZ", "field": "test", "method": "%s/1" % card, "sdk": "12.0",
            "hub": "1.8.2", "fieldlab": "0000000", "samples": 4,
            "raw": [{"file": "%s_20270103_1.csv" % card, "sha256": "0" * 64}]}


def synthetic_full():
    """Every M2 section, synthetic round numbers (never field dimensions)."""
    return {"schema": 1, "note": "synthetic", "values": {
        "txCostsMs": {"meta": meta("FL-01"), "bulkCH": dist(2.0), "bulkEH": dist(3.0),
                      "rev2mGetDistance": {"back2back": dist(4.0), "gap20": dist(1.0)},
                      "ehTimeout": {"bulk": dist(5.0), "sideThreadStallsCH": False},
                      "i2cFail": {"pinpoint": {"ms": dist(1.0, width=10.0), "reported": "exception"}},
                      "rev2mNote": "synthetic",
                      "overCurrentBitInBulk": True},
        "loopPeriodMs": {"meta": meta("FL-02"), "quiet": {"laptop": dist(10.0, width=1.0)}, "floorMs": 2.0,
                         "spikes": {"thresholdMs": 18.0, "ratePerLoop": 0.002, "sizeMs": dist(20.0, width=1.0)}},
        "cpuFactor": {"meta": meta("FL-03"), "hubNsPerCall": {"K1": 100000}, "spreadPct": {"K1": 2.0}},
        "limelight": {"meta": meta("FL-09"), "latencyMs": {"total": dist(30.0, width=1.0)}},
        "hiveTags": {"meta": meta("FL-10"), "rowFit": {"tagRowUp": [400, 1200], "tagRowDown": [400, 900],
                                                       "offsetAlong": [60, 180]}},
        "sdStall": {"meta": meta("FL-15"), "good": {"longestMs": 100.0}},
        "pinpointFacts": {"meta": meta("FL-16"), "firmware": "3", "crcOn": True},
        "drive": {},
    }}


class FieldLabSchemaTest(unittest.TestCase):
    def check(self, doc):
        errors = []
        schema.validate_fieldlab(doc, errors)
        return errors

    def test_the_empty_file_passes(self):
        self.assertEqual(self.check(load("fieldlab.json")), [])
        self.assertEqual(self.check({"schema": 1, "values": {}}), [])

    def test_a_full_synthetic_file_passes(self):
        self.assertEqual(self.check(synthetic_full()), [])

    @unittest.skipUnless(os.path.isfile(FULL_FIXTURE), "shared full-fixture.json not present (SHARED phase A)")
    def test_the_shared_full_fixture_passes(self):
        self.assertEqual(self.check(common.load_json(FULL_FIXTURE)), [])

    def test_bad_initials_fail(self):
        for by in ("Z", "ZZZZ", "zz", "Z1", "A Name"):
            doc = synthetic_full()
            doc["values"]["sdStall"]["meta"]["by"] = by
            self.assertTrue(any("initials" in e for e in self.check(doc)), by)

    def test_an_at_sign_fails_anywhere(self):
        doc = synthetic_full()
        doc["values"]["sdStall"]["meta"]["field"] = "someone" + "@" + "example.org"
        self.assertTrue(any("'@'" in e for e in self.check(doc)))
        doc = synthetic_full()
        doc["note"] = "x@y"
        self.assertTrue(any("'@'" in e for e in self.check(doc)))

    def test_unknown_section_and_unknown_key_fail(self):
        doc = synthetic_full()
        doc["values"]["txCosts"] = {"meta": meta("FL-01")}
        self.assertTrue(any("unknown section" in e for e in self.check(doc)))
        doc = synthetic_full()
        doc["values"]["sdStall"]["bogus"] = 1.0
        self.assertTrue(any("unknown key bogus" in e for e in self.check(doc)))
        doc = synthetic_full()
        doc["sdStall"] = {}
        self.assertTrue(any("top-level" in e for e in self.check(doc)))

    def test_a_reserved_section_must_stay_empty(self):
        doc = synthetic_full()
        doc["values"]["balls"] = {"meta": meta("FL-12")}
        self.assertTrue(any("reserved" in e for e in self.check(doc)))

    def test_p95_below_p50_fails(self):
        doc = synthetic_full()
        doc["values"]["txCostsMs"]["bulkCH"]["p95"] = 1.0
        self.assertTrue(any("p50" in e and "p95" in e for e in self.check(doc)))

    def test_negative_or_fractional_bins_fail(self):
        doc = synthetic_full()
        doc["values"]["txCostsMs"]["bulkCH"]["bins"][0] = 0.5
        self.assertTrue(any("whole counts" in e for e in self.check(doc)))
        doc = synthetic_full()
        doc["values"]["txCostsMs"]["bulkCH"]["mean"] = -1.0
        self.assertTrue(any("mean" in e for e in self.check(doc)))
        doc = synthetic_full()
        doc["values"]["txCostsMs"]["bulkCH"]["n"] = 5
        self.assertTrue(any("bins hold" in e for e in self.check(doc)))

    def test_a_non_finite_number_fails(self):
        doc = synthetic_full()
        doc["values"]["loopPeriodMs"]["floorMs"] = float("nan")
        self.assertTrue(any("finite" in e for e in self.check(doc)))

    def test_missing_meta_fails(self):
        doc = synthetic_full()
        del doc["values"]["cpuFactor"]["meta"]
        self.assertTrue(any("missing meta" in e for e in self.check(doc)))
        doc = synthetic_full()
        del doc["values"]["cpuFactor"]["meta"]["raw"]
        self.assertTrue(any("missing raw" in e for e in self.check(doc)))
        doc = synthetic_full()
        doc["values"]["cpuFactor"]["meta"]["raw"][0]["file"] = "runs/FL-03.csv"
        self.assertTrue(any("bare file name" in e for e in self.check(doc)))
        doc = synthetic_full()
        doc["values"]["cpuFactor"]["meta"]["method"] = "FL-3"
        self.assertTrue(any("FL-xx/N" in e for e in self.check(doc)))
        doc = synthetic_full()
        doc["values"]["cpuFactor"]["meta"]["date"] = "01/03/2027"
        self.assertTrue(any("ISO date" in e for e in self.check(doc)))

    def test_row_fit_shapes(self):
        for k, v in (("tagRowUp", [400]), ("tagRowDown", [400, "z"]), ("offsetAlong", [180, 60]),
                     ("tagRowUp", [-1, 900]), ("tagRow", [400, 900])):
            doc = synthetic_full()
            doc["values"]["hiveTags"]["rowFit"][k] = v
            self.assertTrue(any("rowFit" in e for e in self.check(doc)), (k, v))
        doc = synthetic_full()
        doc["values"]["hiveTags"]["rowFit"] = {}
        self.assertTrue(any("rowFit" in e for e in self.check(doc)))
        doc = synthetic_full()
        del doc["values"]["hiveTags"]["rowFit"]["tagRowDown"]  # a row FL-10 never saw is left out
        self.assertEqual(self.check(doc), [])

    def test_validate_all_runs_the_fieldlab_check(self):
        docs = {n: load(n) for n in ("queen-bee.json", "carried.json", "decisions.json", "measured.json",
                                     "field.json", "fieldlab.json")}
        docs["fieldlab.json"] = synthetic_full()
        docs["fieldlab.json"]["values"]["sdStall"]["meta"]["by"] = "zz"
        self.assertTrue(any("initials" in e for e in schema.validate_all(docs)))


if __name__ == "__main__":
    unittest.main()
