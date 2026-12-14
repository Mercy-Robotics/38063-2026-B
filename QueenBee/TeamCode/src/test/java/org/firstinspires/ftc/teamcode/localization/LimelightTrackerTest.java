package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning.Vision;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.TagObservation;
import org.firstinspires.ftc.teamcode.math.Pose2;
import org.firstinspires.ftc.teamcode.shot.AimSolver;
import org.firstinspires.ftc.teamcode.shot.FireControl;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * The Limelight on the turret end to end (decisions 12, 13, and 15): frames are simulated from a TRUE robot pose and turret
 * angle at capture time; the tracker sees the odometry history. RED, audience CELL up.
 */
public class LimelightTrackerTest {
    private static final Alliance A = Alliance.RED;
    private static final boolean UP = true;
    /** Robot heading 90 at (40, 20): the turret points the shot (and the camera) at the up CELL. */
    private static final Pose2 TRUE_POSE = Pose2.ofDegrees(40.0, 20.0, 90.0);
    private static final double TURRET = 156.7;

    /** Observations of the given tags as the camera at (robot, turret, lift) would report them. */
    private static List<TagObservation> see(Pose2 robot, double turretDeg, double liftMm, boolean audienceSideUp, int... ids) {
        return seeWithPitch(Vision.CAMERA_PITCH_DEG, robot, turretDeg, liftMm, audienceSideUp, ids);
    }

    /** As {@link #see}, but the real camera pitch differs from the one the code assumes. */
    private static List<TagObservation> seeWithPitch(double truePitchDeg, Pose2 robot, double turretDeg, double liftMm,
                                                     boolean audienceSideUp, int... ids) {
        LimelightGeometry.CameraPose cam = LimelightGeometry.cameraPose(robot, turretDeg, liftMm);
        List<TagObservation> out = new ArrayList<>();
        for (int id : ids) {
            Alliance owner = id <= 37 ? Alliance.RED : Alliance.BLUE;
            double[] p = TagMap.position(id, owner, audienceSideUp);
            double b = LimelightGeometry.predictedBearingDeg(cam, p[0], p[1]);
            double e = LimelightGeometry.predictedElevationDeg(cam, p[0], p[1], p[2]);
            double[] t = LimelightGeometry.txTyFor(b, e, truePitchDeg);
            out.add(new TagObservation(id, t[0], t[1]));
        }
        return out;
    }

    private static final int[] ALL_OWN = {30, 31, 32, 33, 34, 35, 36, 37};

    /** Fills 0.5 s of history ending at {@code now} with a fixed odometry pose and turret angle. */
    private static PoseHistory still(Pose2 odometry, double turretDeg, double now) {
        PoseHistory h = new PoseHistory();
        for (double t = now - 0.5; t <= now + 1e-9; t += 0.02) {
            h.add(t, odometry, turretDeg, 0.0);
        }
        return h;
    }

    @Test
    public void aPerfectPoseGivesZeroTrimAndAFix() {
        double now = 10.0;
        PoseHistory h = still(TRUE_POSE, TURRET, now);
        LimelightTracker tr = new LimelightTracker();
        assertFalse(tr.fixWithin(now, Vision.FIX_WINDOW_SEC));
        tr.update(new LimelightTracker.Frame(1, 0.05, see(TRUE_POSE, TURRET, 0.0, UP, ALL_OWN)), now, A, UP, h, -99);
        assertEquals("", tr.reject());
        assertEquals(4, tr.tagsUsed());
        assertEquals(0.0, tr.aimTrimDeg(), 1e-6);
        assertTrue(tr.fixWithin(now, Vision.FIX_WINDOW_SEC));
        assertEquals(0.05, tr.fixAgeSec(now), 1e-9);
        // The fire permit's vision input follows the window.
        assertTrue(FireControl.visionFix(true, tr.fixAgeSec(now), Vision.FIX_WINDOW_SEC));
        assertFalse(FireControl.visionFix(true, tr.fixAgeSec(now + Vision.FIX_WINDOW_SEC + 0.1), Vision.FIX_WINDOW_SEC));
        LimelightTracker.PoseFix fix = tr.takePoseFix();
        assertNotNull(fix);
        assertEquals(TRUE_POSE.x, fix.fitted.x, 1e-6);
        assertEquals(TRUE_POSE.y, fix.fitted.y, 1e-6);
        assertNull(tr.takePoseFix());  // once
    }

    @Test
    public void aHeadingErrorBecomesTheAimTrim() {
        // Odometry heading 2 deg low: the robot-frame aim from odometry is 2 deg too far counter-clockwise; the trim takes it off.
        Pose2 odo = Pose2.ofDegrees(TRUE_POSE.x, TRUE_POSE.y, 88.0);
        double now = 10.0;
        PoseHistory h = still(odo, TURRET, now);
        LimelightTracker tr = new LimelightTracker();
        for (int i = 0; i < 20; i++) {
            tr.update(new LimelightTracker.Frame(i, 0.05, see(TRUE_POSE, TURRET, 0.0, UP, 34, 35, 36, 37)), now, A, UP, h, -99);
        }
        // About -2 deg: the turret axis and the lens sit off the robot center, so a heading error also moves them a little.
        assertEquals(-2.0, tr.aimTrimDeg(), 0.3);
        assertEquals(tr.lastErrorDeg(), tr.aimTrimDeg(), 1e-3);
        // What the shooter needs: the aim bearing from the true pose minus the one from odometry.
        double need = AimSolver.solve(TRUE_POSE, FieldPoints.upCellAim(A, UP)).bearingDeg
                - AimSolver.solve(odo, FieldPoints.upCellAim(A, UP)).bearingDeg;
        assertEquals(need, tr.aimTrimDeg(), 0.3);
    }

    @Test
    public void aTurretZeroErrorAlsoBecomesTheTrim() {
        // The hand zero is 1.5 deg off: the turret is really at TURRET + 1.5 while the encoder says TURRET.
        double now = 10.0;
        PoseHistory h = still(TRUE_POSE, TURRET, now);
        LimelightTracker tr = new LimelightTracker();
        for (int i = 0; i < 20; i++) {
            tr.update(new LimelightTracker.Frame(i, 0.05, see(TRUE_POSE, TURRET + 1.5, 0.0, UP, 34, 35, 36, 37)), now, A, UP, h,
                    -99);
        }
        assertEquals(-1.5, tr.aimTrimDeg(), 0.2);  // the lens also moves a little on its 100 mm arm
    }

    @Test
    public void latencyIsCompensatedWithTheTurretAngleAtCapture() {
        // The turret turns at 50 deg/s; the frame is 0.1 s old. At capture the turret was 5 deg back from now.
        double now = 10.0;
        PoseHistory h = new PoseHistory();
        for (double t = now - 0.5; t <= now + 1e-9; t += 0.01) {
            h.add(t, TRUE_POSE, TURRET + 50.0 * (t - now), 0.0);
        }
        double age = 0.1;
        double turretAtCapture = TURRET - 50.0 * age;
        LimelightTracker tr = new LimelightTracker();
        tr.update(new LimelightTracker.Frame(1, age, see(TRUE_POSE, turretAtCapture, 0.0, UP, 34, 35, 36, 37)), now, A, UP, h,
                -99);
        assertEquals("", tr.reject());
        assertEquals(0.0, tr.lastErrorDeg(), 0.05);
    }

    @Test
    public void framesAreGated() {
        double now = 10.0;
        PoseHistory h = still(TRUE_POSE, TURRET, now);
        LimelightTracker tr = new LimelightTracker();
        // Opponent tags only.
        tr.update(new LimelightTracker.Frame(1, 0.05, see(TRUE_POSE, TURRET, 0.0, UP, 38, 39, 40)), now, A, UP, h, -99);
        assertEquals("no own tags", tr.reject());
        // Too old.
        tr.update(new LimelightTracker.Frame(2, Vision.MAX_FRAME_AGE_SEC + 0.05, see(TRUE_POSE, TURRET, 0.0, UP, ALL_OWN)), now,
                A, UP, h, -99);
        assertEquals("frame too old", tr.reject());
        // Lift moving.
        tr.update(new LimelightTracker.Frame(3, 0.05, see(TRUE_POSE, TURRET, 0.0, UP, ALL_OWN)), now, A, UP, h, now - 0.1);
        assertEquals("lift moving", tr.reject());
        // The same frame again is skipped.
        tr.update(new LimelightTracker.Frame(3, 0.05, see(TRUE_POSE, TURRET, 0.0, UP, ALL_OWN)), now, A, UP, h, -99);
        assertEquals("lift moving", tr.reject());
        assertFalse(tr.fixWithin(now, Vision.FIX_WINDOW_SEC));
        // Camera turning fast (chassis spinning at 120 deg/s).
        PoseHistory spin = new PoseHistory();
        for (double t = now - 0.5; t <= now + 1e-9; t += 0.01) {
            spin.add(t, Pose2.ofDegrees(40, 20, 90 + 120 * (t - now)), TURRET, 0.0);
        }
        tr.update(new LimelightTracker.Frame(4, 0.05, see(TRUE_POSE, TURRET, 0.0, UP, ALL_OWN)), now, A, UP, spin, -99);
        assertEquals("camera turning", tr.reject());
    }

    @Test
    public void tagsAtTheWrongHeightFlagTheHiveState() {
        // The HIVE has tipped (rear CELL up) but the code still assumes the audience CELL is up.
        double now = 10.0;
        PoseHistory h = still(TRUE_POSE, TURRET, now);
        LimelightTracker tr = new LimelightTracker();
        tr.update(new LimelightTracker.Frame(1, 0.05, see(TRUE_POSE, TURRET, 0.0, !UP, ALL_OWN)), now, A, UP, h, -99);
        assertTrue(tr.hiveMismatch());
        assertFalse(tr.fixWithin(now, Vision.FIX_WINDOW_SEC));
        // With the right state it fixes.
        tr.update(new LimelightTracker.Frame(2, 0.05, see(TRUE_POSE, TURRET, 0.0, !UP, ALL_OWN)), now, A, !UP, h, -99);
        assertFalse(tr.hiveMismatch());
        assertTrue(tr.fixWithin(now, Vision.FIX_WINDOW_SEC));
    }

    @Test
    public void aTippedHiveIsReportedAfterSomeFramesInARow() {
        // R1 volley 1 tips the up CELL; the code still assumes the old state. Until the robot swaps its state, every frame is a
        // mismatch and the fire permit would close for good; after HIVE_FLIP_FRAMES frames the tracker reports the tip once.
        double now = 10.0;
        PoseHistory h = still(TRUE_POSE, TURRET, now);
        LimelightTracker tr = new LimelightTracker();
        for (int i = 1; i < Vision.HIVE_FLIP_FRAMES; i++) {
            tr.update(new LimelightTracker.Frame(i, 0.05, see(TRUE_POSE, TURRET, 0.0, !UP, ALL_OWN)), now, A, UP, h, -99);
            assertTrue(tr.hiveMismatch());
            assertFalse(tr.takeHiveFlip());
        }
        tr.update(new LimelightTracker.Frame(99, 0.05, see(TRUE_POSE, TURRET, 0.0, !UP, ALL_OWN)), now, A, UP, h, -99);
        assertTrue(tr.takeHiveFlip());
        assertFalse(tr.takeHiveFlip());  // once
        // A frame that matches the assumed state in between restarts the count (hysteresis).
        LimelightTracker t2 = new LimelightTracker();
        int key = 0;
        for (int i = 0; i < 10; i++) {
            boolean match = i % 2 == 0;
            t2.update(new LimelightTracker.Frame(++key, 0.05, see(TRUE_POSE, TURRET, 0.0, match ? UP : !UP, ALL_OWN)), now, A, UP,
                    h, -99);
        }
        assertFalse(t2.takeHiveFlip());
    }

    @Test
    public void aBadZeroGivesNoFixAndFlagsIt() {
        // The turret was never put on its stop: it really sits 10 deg away from where the hand zero says. The trim would clamp at
        // MAX_AIM_TRIM_DEG and leave 5 deg uncorrected; instead the frame gives no fix and latches "zero suspect".
        double now = 10.0;
        PoseHistory h = still(TRUE_POSE, TURRET, now);
        LimelightTracker tr = new LimelightTracker();
        tr.update(new LimelightTracker.Frame(1, 0.05, see(TRUE_POSE, TURRET + 10.0, 0.0, UP, 34, 35, 36, 37)), now, A, UP, h, -99);
        assertTrue(tr.zeroSuspect());
        assertEquals(-10.0, tr.zeroSuspectDeg(), 1.0);
        assertFalse(tr.fixWithin(now, Vision.FIX_WINDOW_SEC));
        assertFalse(FireControl.visionFix(true, tr.fixAgeSec(now), Vision.FIX_WINDOW_SEC));
        assertEquals(0.0, tr.aimTrimDeg(), 1e-12);
        assertTrue(tr.reject().contains("zero suspect"));
        // Latched across frames without UP CELL tags; cleared by a frame back inside the limit (after a re-home).
        tr.update(new LimelightTracker.Frame(2, 0.05, see(TRUE_POSE, TURRET, 0.0, UP, 30, 31)), now, A, UP, h, -99);
        assertTrue(tr.zeroSuspect());
        tr.update(new LimelightTracker.Frame(3, 0.05, see(TRUE_POSE, TURRET, 0.0, UP, 34, 35, 36, 37)), now, A, UP, h, -99);
        assertFalse(tr.zeroSuspect());
        assertTrue(tr.zeroCheckPassed());
        assertTrue(tr.fixWithin(now, Vision.FIX_WINDOW_SEC));
    }

    @Test
    public void aPitchErrorDoesNotPullThePoseFix() {
        // The real pitch is 2 deg more than CAMERA_PITCH_DEG [VERIFY]. A range from elevation would be off by several inches along
        // the shot line; the bearing crossing barely moves, and the HIVE state is still read right.
        double now = 10.0;
        PoseHistory h = still(TRUE_POSE, TURRET, now);
        LimelightTracker tr = new LimelightTracker();
        tr.update(new LimelightTracker.Frame(1, 0.05, seeWithPitch(Vision.CAMERA_PITCH_DEG + 2.0, TRUE_POSE, TURRET, 0.0, UP,
                ALL_OWN)), now, A, UP, h, -99);
        assertFalse(tr.hiveMismatch());
        LimelightTracker.PoseFix fix = tr.takePoseFix();
        assertNotNull(fix);
        assertTrue(fix.fitted.distanceTo(TRUE_POSE) < 1.5);
    }

    @Test
    public void anOdometryRangeErrorNearTheHiveDoesNotLockTheFixOut() {
        // 6 in of odometry error toward the HIVE (about 4 deg of elevation error at this range: the old absolute gate failed every
        // tag here). The state vote still holds, and the crossing finds the true position.
        double now = 10.0;
        double[] tag = TagMap.position(35, A, UP);
        double dir = Math.atan2(tag[1] - TRUE_POSE.y, tag[0] - TRUE_POSE.x);
        Pose2 odo = new Pose2(TRUE_POSE.x + 6.0 * Math.cos(dir), TRUE_POSE.y + 6.0 * Math.sin(dir), TRUE_POSE.heading);
        PoseHistory h = still(odo, TURRET, now);
        LimelightTracker tr = new LimelightTracker();
        tr.update(new LimelightTracker.Frame(1, 0.05, see(TRUE_POSE, TURRET, 0.0, UP, ALL_OWN)), now, A, UP, h, -99);
        assertFalse(tr.hiveMismatch());
        LimelightTracker.PoseFix fix = tr.takePoseFix();
        assertNotNull(fix);
        assertEquals(TRUE_POSE.x, fix.fitted.x, 1e-6);
        assertEquals(TRUE_POSE.y, fix.fitted.y, 1e-6);
    }

    @Test
    public void handBuiltFixtureOnTheOpticalAxis() {
        // Independent of txTyFor and cameraPose: tag 35 (red audience CELL, up) is put on the camera's optical axis by hand, so
        // the Limelight must report tx 0, ty 0. Camera yaw 90 (looking +y) = heading 90 + 180 (yaw at turret 0) + turret -180.
        double[] tag = {FieldPoints.RED_HIVE_AXIS_X_IN - TagMap.OFFSET_INNER_IN, FieldPoints.CENTER_IN - TagMap.UP_ROW_OUT_IN,
                TagMap.UP_ROW_Z_IN};
        double camZ = Vision.CAMERA_Z_LOWERED_MM / 25.4;
        double d = (tag[2] - camZ) / Math.tan(Math.toRadians(Vision.CAMERA_PITCH_DEG));
        double camX = tag[0];
        double camY = tag[1] - d;
        // Lens in the robot frame at turret -180: turret axis (-100 mm, 0) plus (0, 100 mm) turned 180 = (-100, -100) mm. At
        // heading 90 that is (+100, -100) mm in the field.
        Pose2 robot = Pose2.ofDegrees(camX - 100.0 / 25.4, camY + 100.0 / 25.4, 90.0);
        double turret = -180.0;
        double now = 10.0;
        PoseHistory h = still(robot, turret, now);
        List<TagObservation> onAxis = new ArrayList<>();
        onAxis.add(new TagObservation(35, 0.0, 0.0));
        LimelightTracker tr = new LimelightTracker();
        tr.update(new LimelightTracker.Frame(1, 0.05, onAxis), now, A, UP, h, -99);
        assertEquals("", tr.reject());
        assertEquals(0.0, tr.lastErrorDeg(), 1e-6);
        // tx 10 deg right at pitch 36: by hand, bearing = -atan(tan 10 / cos 36) = -12.2955 deg (cw).
        List<TagObservation> right = new ArrayList<>();
        right.add(new TagObservation(35, 10.0, 0.0));
        tr.update(new LimelightTracker.Frame(2, 0.05, right), now, A, UP, h, -99);
        assertEquals(-12.2955, tr.zeroSuspectDeg(), 1e-3);
        // Hand values for the pitch correction: (tx 10, ty 0) is 35.3701 deg up; (tx 0, ty -5) is 31 deg up.
        assertEquals(35.3701, LimelightGeometry.elevationDeg(10.0, 0.0, 36.0), 1e-3);
        assertEquals(31.0, LimelightGeometry.elevationDeg(0.0, -5.0, 36.0), 1e-9);
    }

    @Test
    public void aPositionErrorShowsInThePoseFix() {
        // Odometry 3 in short in x and 2 in long in y.
        Pose2 odo = Pose2.ofDegrees(TRUE_POSE.x - 3.0, TRUE_POSE.y + 2.0, 90.0);
        double now = 10.0;
        PoseHistory h = still(odo, TURRET, now);
        LimelightTracker tr = new LimelightTracker();
        tr.update(new LimelightTracker.Frame(1, 0.05, see(TRUE_POSE, TURRET, 0.0, UP, ALL_OWN)), now, A, UP, h, -99);
        LimelightTracker.PoseFix fix = tr.takePoseFix();
        assertNotNull(fix);
        assertEquals(TRUE_POSE.x, fix.fitted.x, 1e-6);
        assertEquals(TRUE_POSE.y, fix.fitted.y, 1e-6);
        assertEquals(odo.x, fix.odometryAtCapture.x, 1e-9);
        assertEquals(0.0, fix.rmsIn, 1e-6);
    }

    @Test
    public void theRaisedLiftIsInTheCameraHeight() {
        double now = 10.0;
        PoseHistory h = new PoseHistory();
        for (double t = now - 0.5; t <= now + 1e-9; t += 0.02) {
            h.add(t, TRUE_POSE, TURRET, 146.0);
        }
        LimelightTracker tr = new LimelightTracker();
        tr.update(new LimelightTracker.Frame(1, 0.05, see(TRUE_POSE, TURRET, 146.0, UP, ALL_OWN)), now, A, UP, h, -99);
        assertEquals("", tr.reject());
        assertNotNull(tr.takePoseFix());
    }
}
