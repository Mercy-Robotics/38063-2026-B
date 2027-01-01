package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.junit.Test;

/** The HIVE tilt-state fit with the believed pose off the truth, and the model that confirms from it. */
public class HiveFitTest {
    private static final double DEG = Math.PI / 180.0;

    private static final boolean[][] STATES = {{true, false}, {false, true}, {true, true}, {false, false}};

    private static LocFixtures.Rig offBy(double ex, double ey, boolean redUp, boolean blueUp) {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        rig.hiveAudUpRed = redUp;
        rig.hiveAudUpBlue = blueUp;
        rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]);
        rig.seed.set(PoseSeed.Kind.START, rig.x + ex, rig.y + ey, rig.h, 0.003, 0.025, 1.5 * DEG, 0.0, rig.ctx.nowNs);
        rig.loc.seed(rig.seed);
        return rig.warm(5);
    }

    private static int expected(boolean audUp) {
        return audUp ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP;
    }

    @Test
    public void thirtyCentimetersNeverConfusesTheStates() {
        // from the viewing pose the red HIVE shows both CELLs and the blue HIVE one CELL (a single row, seen obliquely)
        for (boolean[] st : STATES) {
            LocFixtures.Rig rig = new LocFixtures.Rig();
            rig.hiveAudUpRed = st[0];
            rig.hiveAudUpBlue = st[1];
            rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]);
            rig.frame();
            HiveTagFit fit = new HiveTagFit(new TagUpdate.Params(), CameraChain.fromConfig());
            for (int k = 0; k < 8; k++) {
                double a = k * Math.PI / 4;
                for (double e = 0.0; e <= 0.3001; e += 0.05) {
                    double x = rig.x + e * Math.cos(a);
                    double y = rig.y + e * Math.sin(a);
                    String at = "states " + st[0] + "/" + st[1] + " dir " + k + " error " + e;
                    fit.begin(rig.ll, rig.ll.tagCount, x, y, rig.h, 0, 0, 0L);
                    assertEquals(at, expected(st[0]), fit.fitState(TagMap.HIVE_RED, false, -1)); // both CELLs: always right
                    // a CONFIRMED state tried first gives the same answer, and the wrong one is not kept
                    assertEquals(at, expected(st[0]), fit.fitState(TagMap.HIVE_RED, false, expected(st[0])));
                    assertEquals(at, expected(st[0]), fit.fitState(TagMap.HIVE_RED, false, expected(!st[0])));
                    // one CELL: undecided unless the position is known; when it is, never the other state, and right
                    // within 50 mm (it may answer "neither" beyond, which drops the tags)
                    int open = fit.fitState(TagMap.HIVE_BLUE, false, -1);
                    assertTrue(at + " " + open, open == -1 || open == expected(st[1])); // seen with both CELLs: right
                    int blue = fit.fitState(TagMap.HIVE_BLUE, true, -1);
                    if (e <= 0.1001) {
                        assertTrue(at, blue != expected(!st[1]));
                    }
                    if (e <= 0.0501) {
                        assertEquals(at, expected(st[1]), blue);
                    }
                }
            }
        }
    }

    @Test
    public void theModelConfirmsBothHivesFromFramesWithAPoseError() {
        for (boolean[] st : STATES) {
            LocFixtures.Rig rig = offBy(0.035, -0.035, st[0], st[1]);
            for (int i = 0; i < 30; i++) {
                rig.frame();
                rig.step(0.02);
            }
            String at = "states " + st[0] + "/" + st[1];
            assertTrue(at, rig.hives.confident(TagMap.HIVE_RED));
            assertTrue(at, rig.hives.confident(TagMap.HIVE_BLUE));
            assertEquals(at, st[0], rig.hives.audUp(TagMap.HIVE_RED));
            assertEquals(at, st[1], rig.hives.audUp(TagMap.HIVE_BLUE));
        }
    }

    @Test
    public void aTipAfterConfirmationIsAMovingCell() {
        LocFixtures.Rig rig = offBy(0, 0, true, false).hivesConfirmed();
        rig.frame();
        rig.step(0.02);
        assertEquals(RejectReason.NONE, rig.loc.tagOut().reason);
        rig.hiveAudUpRed = false;
        rig.hiveAudUpBlue = true;
        rig.frame();
        rig.step(0.02);
        assertEquals(RejectReason.TAG_ON_MOVING_CELL, rig.loc.tagOut().reason);
        assertTrue(rig.hives.midTip(TagMap.HIVE_RED, rig.ctx.nowNs));
        assertFalse(rig.loc.tagOut().sent);
    }

    /** One frame with the red HIVE's tags this share of the way to the other state. */
    private static void tilted(LocFixtures.Rig rig, double share) {
        rig.hiveAudUpRed = false;
        rig.frame();
        double[] x = rig.ll.txNcDeg.clone();
        double[] y = rig.ll.tyNcDeg.clone();
        int[] ids = rig.ll.tagId.clone();
        int n = rig.ll.tagCount;
        rig.hiveAudUpRed = true;
        rig.frame();
        for (int i = 0; i < rig.ll.tagCount; i++) {
            for (int k = 0; k < n; k++) {
                if (ids[k] == rig.ll.tagId[i]) {
                    rig.ll.txNcDeg[i] += share * (x[k] - rig.ll.txNcDeg[i]);
                    rig.ll.tyNcDeg[i] += share * (y[k] - rig.ll.tyNcDeg[i]);
                    rig.ll.txDeg[i] = rig.ll.txNcDeg[i];
                    rig.ll.tyDeg[i] = rig.ll.tyNcDeg[i];
                }
            }
        }
    }

    @Test
    public void aSwingIsRefusedLongBeforeTheStateFitFails() {
        LocFixtures.Rig rig = offBy(0, 0, true, false).hivesConfirmed();
        rig.camera.onlyMask = 0xFF; // the red HIVE: the blue one's tags stay good
        for (int i = 0; i < 100; i++) {
            tilted(rig, 0.03); // a HIVE that rests 2 deg off is still used
            rig.step(0.02);
        }
        assertEquals(RejectReason.NONE, rig.loc.tagOut().reason);
        for (int i = 0; i < 15; i++) {
            tilted(rig, 0.10); // 6 deg into the 60 deg swing
            rig.step(0.02);
        }
        assertEquals(RejectReason.TAG_ON_MOVING_CELL, rig.loc.tagOut().reason);
        assertTrue(rig.hives.midTip(TagMap.HIVE_RED, rig.ctx.nowNs));
    }

    @Test
    public void noTagOfAHiveOurShotMayTipIsUsed() {
        LocFixtures.Rig rig = offBy(0, 0, true, false).hivesConfirmed();
        rig.camera.onlyMask = 0xFF;
        rig.hives.expectTip(TagMap.HIVE_RED, rig.ctx.nowNs - 500_000_000L); // the ball landed before the capture
        rig.frame();
        rig.step(0.02);
        assertEquals(RejectReason.TAG_ON_MOVING_CELL, rig.loc.tagOut().reason);
    }
}
