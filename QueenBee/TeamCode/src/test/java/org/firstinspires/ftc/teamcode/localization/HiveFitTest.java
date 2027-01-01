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

    /**
     * Frames of the red HIVE with both CELLs in view and 0.1 deg of noise, fed to the fit in its CONFIRMED state.
     * {@code drivenM} is driven over the run; after 3 s the tilt moves by {@code swingDegPerFrame}. Returns the first
     * frame whose tags are dropped, or -1.
     */
    private static int firstDrop(TagUpdate.Params params, double drivenM, double swingDegPerFrame) {
        LocFixtures.Rig rig = offBy(0.0, 0.0, true, false);
        rig.camera.noiseRad = 0.1 * DEG;
        HiveTagFit fit = new HiveTagFit(params, CameraChain.fromConfig());
        for (int k = 0; k < 250; k++) {
            rig.at(LocFixtures.VIEW[0] - drivenM * k / 250.0, LocFixtures.VIEW[1], LocFixtures.VIEW[2]);
            rig.frame();
            double swing = 0.5 * swingDegPerFrame * Math.max(0, k - 150);
            for (int i = 0; i < rig.ll.tagCount; i++) {
                if (TagMap.hiveOf(rig.ll.tagId[i]) == TagMap.HIVE_RED) {
                    rig.ll.tyNcDeg[i] += TagMap.cellOf(rig.ll.tagId[i]) == TagMap.CELL_AUDIENCE ? swing : -swing;
                }
            }
            fit.begin(rig.ll, rig.ll.tagCount, rig.x, rig.y, rig.h, 0, 0, k * 20_000_000L);
            assertEquals("both CELLs in view, frame " + k, 3, fit.cells(TagMap.HIVE_RED));
            if (fit.fitState(TagMap.HIVE_RED, false, HiveModel.FIT_AUD_UP) != HiveModel.FIT_AUD_UP) {
                return k;
            }
        }
        return -1;
    }

    @Test
    public void theSwingWatchDropsNoGoodTagsStillOrDriving() {
        assertEquals("still", -1, firstDrop(new TagUpdate.Params(), 0.0, 0.0));
        assertEquals("driving 0.4 m", -1, firstDrop(new TagUpdate.Params(), 0.4, 0.0));
    }

    @Test
    public void theSwingWatchDropsASlowSwingTheStateFitStillAccepts() {
        double swing = 0.02;
        int drop = firstDrop(new TagUpdate.Params(), 0.0, swing);
        assertTrue("dropped after the swing starts: " + drop, drop > 150 && drop < 200);
        TagUpdate.Params off = new TagUpdate.Params();
        off.swingShare = Double.POSITIVE_INFINITY;
        int byFit = firstDrop(off, 0.0, swing);
        assertTrue("the state fit alone is later: " + byFit, byFit == -1 || byFit > drop);
    }

    @Test
    public void thirtyCentimetersNeverConfusesTheStates() {
        // both CELLs of the red HIVE and one of the blue: on the official field the viewing pose has part of both blue
        // rows in view, so the renderer shows only the rear CELL (in view in every state)
        int red = 0, rear = 0;
        for (int id = TagMap.ID_MIN; id <= TagMap.ID_MAX; id++) {
            if (TagMap.hiveOf(id) == TagMap.HIVE_RED) {
                red |= TagMap.bit(id);
            } else if (TagMap.cellOf(id) != TagMap.CELL_AUDIENCE) {
                rear |= TagMap.bit(id);
            }
        }
        for (boolean[] st : STATES) {
            LocFixtures.Rig rig = new LocFixtures.Rig();
            rig.camera.onlyMask = red | rear;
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
                    assertEquals(at, -1, fit.fitState(TagMap.HIVE_BLUE, false, -1));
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
}
