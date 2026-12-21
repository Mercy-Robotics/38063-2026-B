"""devices.py: the join with the CAD wiring (C5) and the ModuleWiring rules 15 and 21, with failing cases."""

import copy
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import devices  # noqa: E402


def full_cad():
    """A CAD cable table holding every device cable and every known non-hub lead. The Limelight shares the lift-deck
    run with the shooter leads."""
    cad = {}
    for d in devices.DEVICES:
        if d["cable"] and not d["retired"]:
            cad[d["cable"]] = ["R-" + d["module"]]
    for cid in devices.NOT_HUB_LEADS:
        cad[cid] = ["R-POWER"]
    cad["W-LL-USB"] = ["R-LIFTDECK"]
    cad["W-FLY-ENC"] = ["R-LIFTDECK"]
    return cad


class JoinTest(unittest.TestCase):
    def test_the_plan_joins_cleanly(self):
        rows, errors, warnings = devices.join(full_cad())
        self.assertEqual(errors, [])
        self.assertEqual(devices.check_rows(rows)[0], [])
        self.assertEqual(devices.wiring_rule_problems(rows), [])
        self.assertEqual(devices.limelight_rides_turret(rows, full_cad()), [])

    def test_a_cable_missing_from_the_cad_is_an_error(self):
        cad = full_cad()
        del cad["W-S1"]
        errors = devices.join(cad)[1]
        self.assertTrue(any("W-S1" in e for e in errors))

    def test_an_unknown_cad_cable_is_an_error(self):
        cad = full_cad()
        cad["W-NEW-THING"] = ["R-X"]
        errors = devices.join(cad)[1]
        self.assertTrue(any("W-NEW-THING" in e for e in errors))

    def test_a_port_used_twice_is_an_error(self):
        rows = devices.join(full_cad())[0]
        bad = copy.deepcopy(rows)
        hood = [r for r in bad if r["name"] == "hood"][0]
        escapement = [r for r in bad if r["name"] == "escapement"][0]
        escapement["port"] = escapement["port_hi"] = hood["port"]
        self.assertTrue(any("used twice" in e for e in devices.check_rows(bad)[0]))

    def test_a_switch_is_refused(self):
        rows = copy.deepcopy(devices.join(full_cad())[0])
        rows[0]["name"] = "liftLimit"
        self.assertTrue(any("switch" in e for e in devices.check_rows(rows)[0]))

    def test_the_limelight_must_share_a_run_with_the_shooter(self):
        cad = full_cad()
        cad["W-LL-USB"] = ["R-CHASSIS-ONLY"]
        rows = devices.join(cad)[0]
        self.assertTrue(devices.limelight_rides_turret(rows, cad))

    def test_the_shovel_rows_wait_for_the_v2_spec(self):
        rows = devices.join(full_cad())[0]
        for r in rows:
            if r["module"] == "SHOVEL":
                self.assertEqual(r["status"], "CHANGING")
                self.assertIn(devices.WAIT_SHOVEL, r["note"] + r["part"])
                self.assertNotIn("floor", (r["job"] + r["note"]).lower())


class WiringRulesTest(unittest.TestCase):
    def rows(self):
        return copy.deepcopy(devices.join(full_cad())[0])

    def test_a_module_without_a_labeled_disconnect_fails(self):
        rows = self.rows()
        [r for r in rows if r["name"] == "lift" and not r["role"]][0]["disconnect"] = ""
        probs = devices.wiring_rule_problems(rows)
        self.assertTrue(any("no labeled disconnect" in p for p in probs))

    def test_a_wrongly_named_disconnect_fails(self):
        rows = self.rows()
        [r for r in rows if r["name"] == "hood"][0]["disconnect"] = "QB-TURRET"
        self.assertTrue(any("rule 21" in p for p in devices.wiring_rule_problems(rows)))

    def test_a_chassis_lead_must_plug_straight_in(self):
        rows = self.rows()
        [r for r in rows if r["name"] == "wallFront"][0]["disconnect"] = "QB-SENSING"
        self.assertTrue(any("chassis lead" in p for p in devices.wiring_rule_problems(rows)))

    def test_a_module_mixing_layouts_fails(self):
        rows = self.rows()
        [r for r in rows if r["name"] == "intake" and not r["role"]][0]["disconnect"] = "intake"
        self.assertTrue(any("mixes" in p for p in devices.wiring_rule_problems(rows)))

    def test_drive_motors_leave_through_disconnects_named_for_them(self):
        for r in self.rows():
            if r["module"].startswith("DRIVE") and r["kind"] == "MOTOR":
                self.assertEqual(r["disconnect"], r["name"])


if __name__ == "__main__":
    unittest.main()
