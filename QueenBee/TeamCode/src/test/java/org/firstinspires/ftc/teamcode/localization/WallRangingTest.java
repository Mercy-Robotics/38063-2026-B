package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning.Wall;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.localization.WallRanging.Face;
import org.firstinspires.ftc.teamcode.localization.WallRanging.FieldWall;
import org.firstinspires.ftc.teamcode.math.Pose2;
import org.junit.Test;

/** Decision 14: the four wall distance sensors relocalize one axis each when square to a wall. */
public class WallRangingTest {
    private static final double[] NONE = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    private static double[] only(Face f, double mm) {
        double[] r = NONE.clone();
        r[f.ordinal()] = mm;
        return r;
    }

    @Test
    public void eachFaceFindsItsWall() {
        assertEquals(FieldWall.BLUE, WallRanging.wallFacing(Face.FRONT, 0.0));
        assertEquals(FieldWall.REAR, WallRanging.wallFacing(Face.LEFT, 0.0));
        assertEquals(FieldWall.RED, WallRanging.wallFacing(Face.REAR, 0.0));
        assertEquals(FieldWall.AUDIENCE, WallRanging.wallFacing(Face.RIGHT, 0.0));
        assertEquals(FieldWall.RED, WallRanging.wallFacing(Face.FRONT, Math.PI));
        assertEquals(FieldWall.AUDIENCE, WallRanging.wallFacing(Face.LEFT, Math.PI));
        assertEquals(FieldWall.BLUE, WallRanging.wallFacing(Face.FRONT, Math.toRadians(5.0)));
        assertNull(WallRanging.wallFacing(Face.FRONT, Math.toRadians(20.0)));
        assertEquals(FieldWall.REAR, WallRanging.wallFacing(Face.FRONT, Math.toRadians(-270.0)));
    }

    @Test
    public void aRightSideReadingFixesY() {
        Pose2 truth = Pose2.ofDegrees(30.0, 40.0, 0.0);
        double reading = WallRanging.expectedMm(Face.RIGHT, truth, FieldWall.AUDIENCE);
        assertEquals((40.0 + Wall.RIGHT_Y_MM / 25.4) * 25.4, reading, 1e-6);  // RIGHT_Y_MM is negative (right side)
        Pose2 odometry = Pose2.ofDegrees(30.0, 39.0, 0.0);  // 1 in short
        WallRanging w = new WallRanging();
        WallRanging.Fix fix = w.check(Face.RIGHT, reading, odometry, 0.0, 0.0);
        assertNotNull(fix);
        assertEquals(FieldWall.AUDIENCE, fix.wall);
        assertEquals(40.0, fix.axisIn, 1e-9);
        assertEquals(25.4, fix.innovationMm, 1e-6);
    }

    @Test
    public void aFrontReadingOnTheFarWallFixesX() {
        Pose2 truth = Pose2.ofDegrees(120.0, 70.0, 0.0);
        double reading = WallRanging.expectedMm(Face.FRONT, truth, FieldWall.BLUE);
        WallRanging.Fix fix = new WallRanging().check(Face.FRONT, reading, Pose2.ofDegrees(121.0, 70.0, 0.0), 0.0, 0.0);
        assertNotNull(fix);
        assertEquals(120.0, fix.axisIn, 1e-9);
    }

    @Test
    public void aSlightlyTurnedRobotStillFixesTheRightAxis() {
        Pose2 truth = Pose2.ofDegrees(30.0, 40.0, 5.0);
        double reading = WallRanging.expectedMm(Face.RIGHT, truth, FieldWall.AUDIENCE);
        WallRanging.Fix fix = new WallRanging().check(Face.RIGHT, reading, Pose2.ofDegrees(30.0, 41.0, 5.0), 0.0, 0.0);
        assertNotNull(fix);
        assertEquals(40.0, fix.axisIn, 1e-9);
        double rear = WallRanging.expectedMm(Face.REAR, truth, FieldWall.RED);
        WallRanging.Fix fx = new WallRanging().check(Face.REAR, rear, Pose2.ofDegrees(31.0, 40.0, 5.0), 0.0, 0.0);
        assertNotNull(fx);
        assertEquals(30.0, fx.axisIn, 1e-9);
    }

    @Test
    public void badReadingsAreRejected() {
        Pose2 pose = Pose2.ofDegrees(30.0, 30.0, 0.0);
        double good = WallRanging.expectedMm(Face.RIGHT, pose, FieldWall.AUDIENCE);
        WallRanging w = new WallRanging();
        assertNull(w.check(Face.RIGHT, Double.NaN, pose, 0.0, 0.0));
        assertNull(w.check(Face.RIGHT, good, Pose2.ofDegrees(30.0, 30.0, 25.0), 0.0, 0.0));
        assertEquals("not square to a wall", w.lastReason());
        assertNull(w.check(Face.RIGHT, good, pose, 0.5, 0.0));
        assertEquals("moving", w.lastReason());
        assertNull(w.check(Face.RIGHT, good, pose, 0.0, Math.toRadians(90.0)));
        assertNull(w.check(Face.RIGHT, 20.0, pose, 0.0, 0.0));
        assertEquals("out of range", w.lastReason());
        assertNull(w.check(Face.RIGHT, Wall.MAX_MM + 50.0, Pose2.ofDegrees(30.0, 60.0, 0.0), 0.0, 0.0));
        // A beam through a clear panel or onto a robot reads far from the wall the pose predicts.
        assertNull(w.check(Face.RIGHT, good - 300.0, pose, 0.0, 0.0));
        assertEquals("too far from the pose", w.lastReason());
        assertNotNull(w.check(Face.RIGHT, good + 40.0, pose, 0.0, 0.0));
    }

    @Test
    public void flowersOnTheWallAreSkipped() {
        // The audience-wall FLOWER: a right-side beam that lands on it is rejected.
        double fx = FieldPoints.FLOWER_CENTERS_IN[3][0];
        Pose2 pose = Pose2.ofDegrees(fx - Wall.RIGHT_X_MM / 25.4, 25.0, 0.0);
        double reading = WallRanging.expectedMm(Face.RIGHT, pose, FieldWall.AUDIENCE);
        WallRanging w = new WallRanging();
        assertNull(w.check(Face.RIGHT, reading, pose, 0.0, 0.0));
        assertEquals("FLOWER or clear panel", w.lastReason());
        assertFalse(WallRanging.armed(Face.RIGHT, pose, 0.0, 0.0));
        // 15 in along the wall it is fine.
        Pose2 clear = Pose2.ofDegrees(fx - 15.0, 25.0, 0.0);
        assertNotNull(w.check(Face.RIGHT, WallRanging.expectedMm(Face.RIGHT, clear, FieldWall.AUDIENCE), clear, 0.0, 0.0));
    }

    @Test
    public void listedClearPanelStretchesAreSkipped() {
        double[][] was = Wall.TRANSPARENT_ZONES_IN;
        try {
            Wall.TRANSPARENT_ZONES_IN = new double[][]{{2, 20.0, 40.0}};  // audience wall, x 20 to 40
            Pose2 pose = Pose2.ofDegrees(30.0 - Wall.RIGHT_X_MM / 25.4, 25.0, 0.0);
            double reading = WallRanging.expectedMm(Face.RIGHT, pose, FieldWall.AUDIENCE);
            assertNull(new WallRanging().check(Face.RIGHT, reading, pose, 0.0, 0.0));
        } finally {
            Wall.TRANSPARENT_ZONES_IN = was;
        }
    }

    @Test
    public void theFrontSensorIsArmedOnlyWhenItCanFix() {
        Pose2 near = Pose2.ofDegrees(120.0, 70.0, 0.0);
        assertTrue(WallRanging.armed(Face.FRONT, near, 0.05, 0.0));
        assertFalse(WallRanging.armed(Face.FRONT, near, 0.5, 0.0));
        assertFalse(WallRanging.armed(Face.FRONT, Pose2.ofDegrees(60.0, 70.0, 0.0), 0.0, 0.0));  // too far
        assertFalse(WallRanging.armed(Face.FRONT, Pose2.ofDegrees(120.0, 70.0, 30.0), 0.0, 0.0));
    }

    @Test
    public void updateUsesAMedianAgreementAStepCapAndARateLimit() {
        Pose2 truth = Pose2.ofDegrees(30.0, 40.0, 0.0);
        Pose2 odometry = Pose2.ofDegrees(30.0, 39.0, 0.0);  // 1 in (25.4 mm) short: inside the gate
        double reading = WallRanging.expectedMm(Face.RIGHT, truth, FieldWall.AUDIENCE);
        WallRanging w = new WallRanging();
        double t = 0.0;
        Pose2 out = null;
        // MEDIAN_N readings fill the median (one spike is voted out); the next median must agree before a fix.
        for (int i = 0; i < Wall.MEDIAN_N; i++) {
            assertNull(w.update(only(Face.RIGHT, i == 1 ? reading + 500.0 : reading), odometry, 0.0, 0.0, t));
            t += 0.02;
        }
        out = w.update(only(Face.RIGHT, reading), odometry, 0.0, 0.0, t);
        assertNotNull(out);
        // FIX_GAIN x 25.4 mm is 12.7 mm, capped at MAX_STEP_MM.
        assertEquals(39.0 + Math.min(Wall.FIX_GAIN * 25.4, Wall.MAX_STEP_MM) / 25.4, out.y, 1e-9);
        assertEquals(30.0, out.x, 1e-12);
        assertEquals(40.0, w.lastFix(Face.RIGHT).axisIn, 1e-9);
        // Within FIX_PERIOD_SEC: no second fix.
        t += 0.02;
        assertNull(w.update(only(Face.RIGHT, reading), odometry, 0.0, 0.0, t));
    }

    @Test
    public void aBallInsideTheGateCannotWalkAStillRobotOntoIt() {
        // The robot sits still with a correct pose; a ball rests 40 mm in front of the audience wall in the right beam (inside
        // GATE_MM). Feeding each correction back as QueenBee does, the pose may move at most MAX_PER_STILL_MM in total, not 40 mm.
        Pose2 truth = Pose2.ofDegrees(30.0, 40.0, 0.0);
        double ball = WallRanging.expectedMm(Face.RIGHT, truth, FieldWall.AUDIENCE) - 40.0;
        WallRanging w = new WallRanging();
        Pose2 pose = truth;
        for (double t = 0.0; t < 5.0; t += 0.02) {
            Pose2 out = w.update(only(Face.RIGHT, ball), pose, 0.0, 0.0, t);
            if (out != null) {
                pose = out;
            }
        }
        double movedMm = (truth.y - pose.y) * 25.4;
        assertTrue(movedMm > 0.0);
        assertTrue(movedMm <= Wall.MAX_PER_STILL_MM + 1e-6);
        assertTrue(movedMm < 40.0 - 5.0);
        assertEquals("correction budget used until the robot moves", w.lastReason());
    }

    @Test
    public void anUnsteadyReadingDoesNotFix() {
        Pose2 pose = Pose2.ofDegrees(30.0, 40.0, 0.0);
        double r = WallRanging.expectedMm(Face.RIGHT, pose, FieldWall.AUDIENCE);
        WallRanging w = new WallRanging();
        // The median keeps changing by more than AGREE_MM (something moving in the beam), though each reading is inside the gate.
        for (int i = 0; i < 20; i++) {
            assertNull(w.update(only(Face.RIGHT, r + (i % 2 == 0 ? 0.0 : 3.0 * Wall.AGREE_MM)), pose,
                    0.0, 0.0, i * 0.02));
        }
    }

    @Test
    public void twoFacesFixBothAxesInTheCorner() {
        Pose2 truth = Pose2.ofDegrees(20.0, 15.0, 0.0);
        double[] r = NONE.clone();
        r[Face.RIGHT.ordinal()] = WallRanging.expectedMm(Face.RIGHT, truth, FieldWall.AUDIENCE);
        r[Face.REAR.ordinal()] = WallRanging.expectedMm(Face.REAR, truth, FieldWall.RED);
        Pose2 odometry = Pose2.ofDegrees(21.0, 16.0, 0.0);
        double gain = Wall.FIX_GAIN;
        double step = Wall.MAX_STEP_MM;
        try {
            Wall.FIX_GAIN = 1.0;
            Wall.MAX_STEP_MM = 30.0;
            WallRanging w = new WallRanging();
            Pose2 out = null;
            for (int i = 0; i <= Wall.MEDIAN_N; i++) {
                out = w.update(r, odometry, 0.0, 0.0, i * 0.02);
            }
            assertNotNull(out);
            assertEquals(20.0, out.x, 1e-9);
            assertEquals(15.0, out.y, 1e-9);
        } finally {
            Wall.FIX_GAIN = gain;
            Wall.MAX_STEP_MM = step;
        }
    }
}
