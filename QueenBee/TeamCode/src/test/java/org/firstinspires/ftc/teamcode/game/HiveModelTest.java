package org.firstinspires.ftc.teamcode.game;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.shot.ShotTarget;
import org.junit.Test;

public class HiveModelTest {
    private static final int RED = TagMap.HIVE_RED;
    private static final int BLUE = TagMap.HIVE_BLUE;
    private static final long MS = 1_000_000L;
    private static final double TOL = 1e-9;

    @Test
    public void startsUnknown() {
        HiveModel m = new HiveModel();
        for (int h : new int[]{RED, BLUE}) {
            assertEquals(HiveModel.UNKNOWN, m.confidence(h), 0.0);
            assertFalse(m.confident(h));
            assertFalse(m.midTip(h, 0L));
        }
        // Bad HIVE indices are ignored.
        m.reportFit(5, HiveModel.FIT_AUD_UP, 0L);
        m.reportFit(-1, HiveModel.FIT_AUD_UP, 0L);
        m.assume(2, true);
        assertEquals(HiveModel.UNKNOWN, m.confidence(5), 0.0);
    }

    @Test
    public void aCountedTipTurnsAKnownStateAndStaysAssumed() {
        HiveModel m = new HiveModel();
        m.countedTip(RED, 0L, 1.0);
        assertEquals("nothing known, nothing to turn", HiveModel.UNKNOWN, m.confidence(RED), 0.0);
        m.assume(RED, true);
        m.countedTip(RED, 1000 * MS, 1.6);
        assertFalse(m.audUp(RED));
        assertEquals(HiveModel.ASSUMED, m.confidence(RED), 0.0);
        assertEquals(1, m.tips(RED));
        assertTrue("it still settles", m.midTip(RED, 2000 * MS));
        assertFalse(m.midTip(RED, 2700 * MS));
    }

    @Test
    public void assumeIsAssumedAndFramesConfirm() {
        HiveModel m = new HiveModel();
        m.assume(RED, true);
        assertEquals(HiveModel.ASSUMED, m.confidence(RED), 0.0);
        assertTrue(m.audUp(RED));
        assertFalse(m.confident(RED));
        // Three agreeing frames over at least 0.15 s confirm.
        m.reportFit(RED, HiveModel.FIT_AUD_UP, 0L);
        m.reportFit(RED, HiveModel.FIT_AUD_UP, 50 * MS);
        m.reportFit(RED, HiveModel.FIT_AUD_UP, 100 * MS);
        assertFalse("three frames inside 0.15 s do not confirm", m.confident(RED));
        m.reportFit(RED, HiveModel.FIT_AUD_UP, 150 * MS);
        assertTrue(m.confident(RED));
        assertTrue(m.audUp(RED));
        // assume() never overrides a confirmed state.
        m.assume(RED, false);
        assertTrue(m.audUp(RED));
        assertTrue(m.confident(RED));
        // The other HIVE is untouched.
        assertEquals(HiveModel.UNKNOWN, m.confidence(BLUE), 0.0);
    }

    @Test
    public void fastFramesNeedTheTimeSpan() {
        HiveModel m = new HiveModel();
        for (int i = 0; i < 10; i++) {
            m.reportFit(BLUE, HiveModel.FIT_REAR_UP, i * 10 * MS);
        }
        assertFalse(m.confident(BLUE)); // 10 frames over 90 ms
        m.reportFit(BLUE, HiveModel.FIT_REAR_UP, 160 * MS);
        assertTrue(m.confident(BLUE));
        assertFalse(m.audUp(BLUE));
    }

    @Test
    public void disagreementOpensTheWindowAndANewStateNeedsConfirming() {
        HiveModel m = confirmed(RED, true);
        long t = 1000 * MS;
        m.reportFit(RED, HiveModel.FIT_REAR_UP, t);
        assertTrue(m.midTip(RED, t));
        assertTrue(m.audUp(RED)); // one frame does not flip the state
        assertTrue(m.confident(RED));
        m.reportFit(RED, HiveModel.FIT_REAR_UP, t + 100 * MS);
        m.reportFit(RED, HiveModel.FIT_REAR_UP, t + 200 * MS);
        assertFalse(m.audUp(RED));
        assertTrue(m.confident(RED));
        // The window closes 2.1 s after the last opening event (each disagreeing frame re-opens it).
        long last = t + 200 * MS;
        assertTrue(m.midTip(RED, last + 2099 * MS));
        assertFalse(m.midTip(RED, last + 2100 * MS));
    }

    @Test
    public void neitherFitOpensTheWindowOnlyWhenConfirmed() {
        HiveModel m = new HiveModel();
        m.reportFit(RED, HiveModel.FIT_NEITHER, 0L);
        assertFalse(m.midTip(RED, 0L));
        m = confirmed(RED, false);
        m.reportFit(RED, HiveModel.FIT_NEITHER, 5000 * MS);
        assertTrue(m.midTip(RED, 5000 * MS));
        assertFalse(m.audUp(RED));
        assertTrue(m.confident(RED));
        // An interrupted run restarts the count.
        m.reportFit(RED, HiveModel.FIT_AUD_UP, 5100 * MS);
        m.reportFit(RED, HiveModel.FIT_NEITHER, 5200 * MS);
        m.reportFit(RED, HiveModel.FIT_AUD_UP, 5300 * MS);
        m.reportFit(RED, HiveModel.FIT_AUD_UP, 5400 * MS);
        assertFalse(m.audUp(RED));
        m.reportFit(RED, HiveModel.FIT_AUD_UP, 5500 * MS);
        assertTrue(m.audUp(RED));
    }

    @Test
    public void aTipIsCountedOnceWhenFramesConfirmTheOtherState() {
        HiveModel m = confirmed(BLUE, true);
        assertEquals("the first confirmation is no TIP", 0L, m.tips(BLUE));
        long t = 30_000 * MS;
        m.reportFit(BLUE, HiveModel.FIT_NEITHER, t);
        m.reportFit(BLUE, HiveModel.FIT_REAR_UP, t + 100 * MS);
        assertEquals("one frame is no TIP", 0L, m.tips(BLUE));
        tip(m, BLUE, false, t + 200 * MS);
        assertEquals(1L, m.tips(BLUE));
        assertTrue(m.confident(BLUE));
        assertFalse(m.audUp(BLUE));
        tip(m, BLUE, false, t + 5000 * MS); // more frames of the same state
        assertEquals(1L, m.tips(BLUE));
        tip(m, BLUE, true, t + 9000 * MS);
        assertEquals(2L, m.tips(BLUE));
        assertEquals(0L, m.tips(RED));
        // An assumed start the frames overrule is not a TIP.
        m.assume(RED, true);
        tip(m, RED, false, t);
        assertTrue(m.confident(RED));
        assertEquals(0L, m.tips(RED));
    }

    @Test
    public void limitsComeFromTheCaller() {
        HiveModel m = new HiveModel();
        m.setLimits(1, 0.0, 0.5);
        m.reportFit(RED, HiveModel.FIT_AUD_UP, 0L);
        assertTrue(m.confident(RED));
        m.reportFit(RED, HiveModel.FIT_REAR_UP, 0L);
        assertTrue(m.midTip(RED, 499 * MS));
        assertFalse(m.midTip(RED, 500 * MS));
        // Bad limits clamp.
        m.setLimits(0, -1.0, -1.0);
        m.reportFit(BLUE, HiveModel.FIT_REAR_UP, 0L);
        assertTrue(m.confident(BLUE));
        m.reset();
        assertEquals(HiveModel.UNKNOWN, m.confidence(RED), 0.0);
        assertEquals(0L, m.tips(RED));
        assertFalse(m.midTip(RED, 0L));
    }

    @Test
    public void targetIsOurUpCellPerTiltState() {
        for (boolean aud : new boolean[]{true, false}) {
            HiveModel m = confirmed(RED, aud);
            ShotTarget t = new ShotTarget();
            assertTrue(m.target(Alliance.RED, 500 * MS, t));
            assertEquals(ShotTarget.KIND_HIVE_CELL, t.kind);
            int cell = aud ? TagMap.CELL_AUDIENCE : TagMap.CELL_REAR;
            assertEquals(HiveModel.cellTargetId(RED, cell), t.id);
            // the normal points away from the pivot plane, 30 deg above horizontal (opening tilt 60 deg)
            double sign = aud ? -1.0 : 1.0;
            double elev = 0.5 * Math.PI - FieldConfig.HIVE_CELL_OPENING_TILT_RAD;
            assertEquals(30.0, Math.toDegrees(elev), 1e-9);
            assertEquals(0.0, t.normal.x, TOL);
            assertEquals(sign * Math.cos(elev), t.normal.y, TOL);
            assertEquals(Math.sin(elev), t.normal.z, TOL);
            assertEquals(1.0, t.normal.norm(), TOL);
            // the CELL lies on its side of the pivot plane
            assertTrue(sign * (t.aim.y - 0.5 * FieldConfig.FIELD_SIZE_M) > 0.0);
            assertEquals(FieldConfig.HIVE_RED_CENTER_X_M, t.aim.x, TOL);
        }
    }

    @Test
    public void flipsAfterATip() {
        HiveModel m = confirmed(BLUE, true);
        ShotTarget before = new ShotTarget();
        assertTrue(m.target(Alliance.BLUE, 500 * MS, before));
        tip(m, BLUE, false, 1000 * MS);
        ShotTarget mid = new ShotTarget();
        // mid-tip: the geometry is filled but the target is not valid (HIVE_TIPPING)
        assertFalse(m.target(Alliance.BLUE, 1500 * MS, mid));
        assertEquals(HiveModel.cellTargetId(BLUE, TagMap.CELL_REAR), mid.id);
        ShotTarget after = new ShotTarget();
        assertTrue(m.target(Alliance.BLUE, 4000 * MS, after));
        assertEquals(HiveModel.cellTargetId(BLUE, TagMap.CELL_REAR), after.id);
        assertEquals(-before.normal.y, after.normal.y, TOL);
        assertEquals(FieldConfig.FIELD_SIZE_M - before.aim.y, after.aim.y, TOL);
    }

    @Test
    public void unknownStateHasNoTarget() {
        HiveModel m = new HiveModel();
        ShotTarget t = new ShotTarget();
        assertFalse(m.target(Alliance.RED, 0L, t));
        assertEquals(ShotTarget.KIND_NONE, t.kind);
        assertFalse(m.target(null, 0L, t));
        Vec3 v = new Vec3();
        assertFalse(m.tagToAim(Alliance.RED, v));
    }

    @Test
    public void aimFromFieldConfigPlusTheLongBias() {
        HiveModel m = confirmed(RED, true);
        ShotParams p = ShotParams.defaults();
        m.setShotParams(p);
        ShotTarget t = new ShotTarget();
        m.target(Alliance.RED, 500 * MS, t);
        double sy = 0.5 * FieldConfig.FIELD_SIZE_M - FieldConfig.HIVE_AIM_OUT_M;
        assertEquals(sy - p.aimBiasLongM * t.normal.y, t.aim.y, TOL);
        assertEquals(FieldConfig.HIVE_AIM_Z_M - p.aimBiasLongM * t.normal.z, t.aim.z, TOL);
        // a changed bias moves the aim along -n only
        p.aimBiasLongM = 0.05;
        ShotTarget u = new ShotTarget();
        m.target(Alliance.RED, 500 * MS, u);
        double dy = u.aim.y - t.aim.y;
        double dz = u.aim.z - t.aim.z;
        assertEquals(0.0, dy * t.normal.z - dz * t.normal.y, TOL);
    }

    @Test
    public void pentagonAndLipFromTheCellKeys() {
        HiveModel m = confirmed(RED, false);
        ShotTarget t = new ShotTarget();
        m.target(Alliance.RED, 500 * MS, t);
        assertEquals(5, t.polyCount);
        double hw = 0.5 * FieldConfig.HIVE_CELL_OPENING_WIDTH_M;
        assertEquals(-hw, t.polyW[0], TOL);
        assertEquals(hw, t.polyW[1], TOL);
        assertEquals(FieldConfig.HIVE_CELL_OPENING_SIDE_M, t.polyH[2], TOL);
        assertEquals(FieldConfig.HIVE_CELL_OPENING_PEAK_M, t.polyH[3], TOL);
        assertEquals(0.0, t.polyW[3], TOL);
        assertEquals(FieldConfig.HIVE_CELL_LIP_Z_M, t.origin.z, TOL);
        // the axes span the opening plane: both square to the normal
        assertEquals(0.0, t.widthAxis.dot(t.normal), TOL);
        assertEquals(0.0, t.heightAxis.dot(t.normal), TOL);
        assertTrue(t.heightAxis.z > 0.0);
        // the unbiased aim point lies in the opening plane
        double ux = t.aim.x;
        double uy = t.aim.y + ShotParams.defaults().aimBiasLongM * t.normal.y;
        double uz = t.aim.z + ShotParams.defaults().aimBiasLongM * t.normal.z;
        double off = (ux - t.origin.x) * t.normal.x + (uy - t.origin.y) * t.normal.y + (uz - t.origin.z) * t.normal.z;
        assertEquals(0.0, off, 1e-9);
    }

    @Test
    public void legsAreTheOnlyObstacles() {
        HiveModel m = confirmed(RED, true);
        ShotTarget t = new ShotTarget();
        m.target(Alliance.RED, 500 * MS, t);
        assertEquals(4, t.obstacleCount);
        double cx = FieldConfig.HIVE_RED_CENTER_X_M;
        double cy = 0.5 * FieldConfig.FIELD_SIZE_M;
        for (int i = 0; i < 4; i++) {
            assertEquals(0.5 * FieldConfig.HIVE_FRAME_WIDTH_M, Math.abs(t.obsAx[i] - cx), TOL);
            assertEquals(0.5 * FieldConfig.HIVE_FRAME_DEPTH_M, Math.abs(t.obsAy[i] - cy), TOL);
            assertEquals(t.obsAx[i], t.obsBx[i], 0.0);
            assertEquals(0.0, t.obsAz[i], 0.0);
            assertEquals(HiveModel.LEG_TOP_Z_M, t.obsBz[i], 0.0);
            assertTrue(t.obsRadius[i] >= 0.5 * FieldConfig.HIVE_LEG_SIZE_M);
        }
    }

    @Test
    public void neverTheOpponentCell() {
        HiveModel m = new HiveModel();
        m.assume(RED, true);
        m.assume(BLUE, false);
        ShotTarget t = new ShotTarget();
        for (int i = 0; i < 2; i++) {
            m.target(Alliance.RED, 0L, t);
            assertEquals(RED, t.id / 2);
            assertEquals(FieldConfig.HIVE_RED_CENTER_X_M, t.aim.x, TOL);
            m.target(Alliance.BLUE, 0L, t);
            assertEquals(BLUE, t.id / 2);
            assertEquals(FieldConfig.HIVE_BLUE_CENTER_X_M, t.aim.x, TOL);
            m.assume(RED, false);
            m.assume(BLUE, true);
        }
    }

    @Test
    public void tagToAimIsTheLiveAimMinusTheTagPlate() {
        HiveModel m = confirmed(RED, true);
        ShotTarget t = new ShotTarget();
        m.target(Alliance.RED, 500 * MS, t);
        Vec3 o = new Vec3();
        assertTrue(m.tagToAim(Alliance.RED, o));
        // tag plate center in the field (audience side: out is -y)
        double tagY = 0.5 * FieldConfig.FIELD_SIZE_M - FieldConfig.HIVE_TAG_ROW_UP_OUT_M;
        assertEquals(tagY - o.x, t.aim.y, TOL);
        assertEquals(FieldConfig.HIVE_TAG_ROW_UP_Z_M + o.z, t.aim.z, TOL);
        Vec3 f = new Vec3();
        assertTrue(m.tagToAimField(Alliance.RED, f));
        assertEquals(t.aim.y - tagY, f.y, TOL);
        assertEquals(t.aim.z - FieldConfig.HIVE_TAG_ROW_UP_Z_M, f.z, TOL);
    }

    /** Three frames 100 ms apart that show {@code audUp}. */
    private static void tip(HiveModel m, int hive, boolean audUp, long t) {
        for (int i = 0; i < 3; i++) {
            m.reportFit(hive, audUp ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP, t + i * 100 * MS);
        }
    }

    @Test
    public void tagsThatVanishAfterAFillingShotAreATip() {
        HiveModel m = confirmed(RED, true);
        m.expectTip(RED, 1000 * MS);
        assertFalse(m.mayTip(RED, 999 * MS));
        assertTrue(m.mayTip(RED, 1000 * MS));
        assertTrue(m.mayTip(RED, 4400 * MS));
        assertFalse(m.mayTip(BLUE, 2000 * MS));
        gone(m, RED, true, 2000, 2180);
        assertTrue("not yet long enough", m.audUp(RED));
        m.reportGone(RED, true, 2200 * MS);
        assertFalse(m.audUp(RED));
        assertTrue(m.confident(RED));
        assertEquals(1, m.tips(RED));
        assertFalse("the TIP came", m.mayTip(RED, 2300 * MS));
        assertTrue("it has yet to settle", m.midTip(RED, 3000 * MS));
        assertFalse(m.midTip(RED, 3400 * MS));
    }

    @Test
    public void aBlockedViewAloneIsNoTip() {
        HiveModel m = confirmed(RED, true);
        gone(m, RED, true, 1000, 9000);
        assertTrue(m.audUp(RED));
        assertEquals(0, m.tips(RED));
        // a shot that made no TIP: its tags still stood well after
        m.expectTip(RED, 10_000 * MS);
        m.reportFit(RED, HiveModel.FIT_AUD_UP, 14_000 * MS);
        gone(m, RED, true, 15_000, 20_000);
        assertTrue(m.audUp(RED));
    }

    @Test
    public void aTagInBetweenStartsTheWaitAgain() {
        HiveModel m = confirmed(RED, true);
        m.expectTip(RED, 1000 * MS);
        gone(m, RED, true, 1500, 1680);
        m.reportFit(RED, HiveModel.FIT_AUD_UP, 1690 * MS);
        gone(m, RED, true, 1700, 1880);
        assertTrue(m.audUp(RED));
    }

    @Test
    public void withNoStateKnownMissingTagsGiveAnAssumedOne() {
        HiveModel m = new HiveModel();
        ShotTarget t = new ShotTarget();
        assertFalse(m.target(Alliance.RED, 0L, t));
        assertTrue("where to look", t.aim.x > 0.0);
        gone(m, RED, true, 1000, 1480);
        assertEquals(HiveModel.UNKNOWN, m.confidence(RED), 0.0);
        m.reportGone(RED, true, 1500 * MS);
        assertEquals(HiveModel.ASSUMED, m.confidence(RED), 0.0);
        assertFalse(m.audUp(RED));
    }

    private static void gone(HiveModel m, int hive, boolean shownUp, int fromMs, int toMs) {
        for (int t = fromMs; t <= toMs; t += 20) {
            m.reportGone(hive, shownUp, t * MS);
        }
    }

    private static HiveModel confirmed(int hive, boolean audUp) {
        HiveModel m = new HiveModel();
        int fit = audUp ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP;
        for (int i = 0; i < 3; i++) {
            m.reportFit(hive, fit, i * 100 * MS);
        }
        assertTrue(m.confident(hive));
        return m;
    }
}
