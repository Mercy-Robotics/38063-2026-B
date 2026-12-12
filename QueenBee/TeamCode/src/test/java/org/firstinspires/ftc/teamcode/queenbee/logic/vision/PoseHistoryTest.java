package org.firstinspires.ftc.teamcode.queenbee.logic.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Vision;
import org.firstinspires.ftc.teamcode.queenbee.logic.geometry.Pose2;
import org.junit.Test;

/** The capture-time lookup for Limelight latency (decision 15). */
public class PoseHistoryTest {
    @Test
    public void interpolatesPoseTurretAndLift() {
        PoseHistory h = new PoseHistory();
        h.add(1.00, Pose2.ofDegrees(10, 20, 0), 0.0, 0.0);
        h.add(1.02, Pose2.ofDegrees(12, 20, 10), 4.0, 10.0);
        PoseHistory.Sample s = h.at(1.01);
        assertEquals(11.0, s.pose.x, 1e-9);
        assertEquals(5.0, s.pose.headingDegrees(), 1e-9);
        assertEquals(2.0, s.turretDeg, 1e-9);
        assertEquals(5.0, s.liftMm, 1e-9);
    }

    @Test
    public void headingInterpolatesAcrossTheWrap() {
        PoseHistory h = new PoseHistory();
        h.add(0.0, Pose2.ofDegrees(0, 0, 179), 0, 0);
        h.add(0.1, Pose2.ofDegrees(0, 0, -179), 0, 0);
        assertEquals(180.0, Math.abs(h.at(0.05).pose.headingDegrees()), 1e-9);
    }

    @Test
    public void outsideTheHistoryIsNull() {
        PoseHistory h = new PoseHistory();
        assertNull(h.at(0.0));
        for (int i = 0; i <= 100; i++) {
            h.add(i * 0.02, Pose2.ofDegrees(0, 0, 0), 0, 0);
        }
        assertNull(h.at(2.0 - Vision.HISTORY_SEC - 0.1));  // older than HISTORY_SEC: trimmed
        assertEquals(2.0, h.at(2.05).t, 1e-9);  // just after the newest: the newest
        assertNull(h.at(2.5));
        assertEquals(1.5, h.at(1.5).t, 1e-9);
    }

    @Test
    public void cameraYawRateAddsChassisAndTurret() {
        PoseHistory h = new PoseHistory();
        for (int i = 0; i <= 20; i++) {
            double t = i * 0.01;
            h.add(t, Pose2.ofDegrees(0, 0, 30.0 * t), 100.0 * t, 0);
        }
        assertEquals(130.0, h.cameraYawRateDegPerSec(0.15), 1e-6);
    }

    @Test
    public void offsetMovesTheWholeHistory() {
        PoseHistory h = new PoseHistory();
        h.add(0.0, Pose2.ofDegrees(10, 10, 0), 0, 0);
        h.add(0.1, Pose2.ofDegrees(20, 10, 0), 0, 0);
        h.offset(1.0, -2.0, 0.0);
        assertEquals(16.0, h.at(0.05).pose.x, 1e-9);
        assertEquals(8.0, h.at(0.05).pose.y, 1e-9);
    }
}
