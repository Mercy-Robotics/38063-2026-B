package org.firstinspires.ftc.teamcode.queenbee.logic.drive;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.queenbee.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.queenbee.logic.geometry.Pose2;
import org.junit.Test;

/**
 * Pose corrections never write the Pinpoint (review blocker): they only change the field-from-odometry transform, so motion the
 * Pinpoint integrates is never lost and its heading is untouched unless a heading correction is applied.
 */
public class OdometryCorrectionTest {
    /** The raw Pinpoint pose during a spin at {@code degPerSec} while driving along +x at {@code inPerSec}. */
    private static Pose2 raw(double t, double degPerSec, double inPerSec) {
        return new Pose2(10.0 + inPerSec * t, 20.0, Math.toRadians(30.0 + degPerSec * t));
    }

    @Test
    public void aPositionCorrectionDuringASpinLeavesTheHeadingAlone() {
        OdometryCorrection c = new OdometryCorrection();
        double dt = 0.008;
        for (int i = 0; i < 200; i++) {
            double t = i * dt;
            Pose2 odo = raw(t, 180.0, 63.0);  // 180 deg/s spin at 1.6 m/s
            if (i % 25 == 0) {
                c.correct(odo, 0.5, -0.3, 0.0);  // a tag or wall fix 5 times a second
            }
            // The field heading is exactly the Pinpoint heading: nothing integrated is lost.
            assertEquals(0.0, Angles.error(odo.heading, c.toField(odo).heading), 1e-12);
        }
        // Translation is only shifted: the field motion between two loops equals the Pinpoint's.
        Pose2 a = raw(1.0, 180.0, 63.0);
        Pose2 b = raw(1.0 + dt, 180.0, 63.0);
        assertEquals(b.x - a.x, c.toField(b).x - c.toField(a).x, 1e-9);
        assertEquals(b.y - a.y, c.toField(b).y - c.toField(a).y, 1e-9);
        // 8 fixes of (0.5, -0.3) in total.
        Pose2 end = raw(199 * dt, 180.0, 63.0);
        assertEquals(end.x + 4.0, c.toField(end).x, 1e-9);
        assertEquals(end.y - 2.4, c.toField(end).y, 1e-9);
    }

    @Test
    public void aHeadingCorrectionTurnsLaterMotionAboutTheRobot() {
        OdometryCorrection c = new OdometryCorrection();
        Pose2 odo = new Pose2(50.0, 40.0, 0.0);
        c.correct(odo, 1.0, 2.0, Math.toRadians(2.0));
        Pose2 f = c.toField(odo);
        assertEquals(51.0, f.x, 1e-9);
        assertEquals(42.0, f.y, 1e-9);
        assertEquals(2.0, f.headingDegrees(), 1e-9);
        // The robot then drives 10 in straight ahead by the Pinpoint: in the field it goes along the corrected heading.
        Pose2 later = c.toField(new Pose2(60.0, 40.0, 0.0));
        assertEquals(51.0 + 10.0 * Math.cos(Math.toRadians(2.0)), later.x, 1e-9);
        assertEquals(42.0 + 10.0 * Math.sin(Math.toRadians(2.0)), later.y, 1e-9);
        double[] v = c.velocityToField(10.0, 0.0);
        assertEquals(10.0 * Math.sin(Math.toRadians(2.0)), v[1], 1e-9);
    }

    @Test
    public void anchorAndClear() {
        OdometryCorrection c = new OdometryCorrection();
        Pose2 odo = new Pose2(3.0, 4.0, 1.0);
        c.anchor(odo, Pose2.ofDegrees(100.0, 20.0, 180.0));
        Pose2 f = c.toField(odo);
        assertEquals(100.0, f.x, 1e-9);
        assertEquals(20.0, f.y, 1e-9);
        assertEquals(180.0, Math.abs(f.headingDegrees()), 1e-9);
        c.clear();
        assertEquals(3.0, c.toField(odo).x, 1e-12);
        assertEquals(0.0, c.headingRad(), 1e-12);
    }
}
