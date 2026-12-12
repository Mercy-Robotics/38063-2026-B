package org.firstinspires.ftc.teamcode.queenbee.logic.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Vision;
import org.firstinspires.ftc.teamcode.queenbee.logic.geometry.Pose2;
import org.junit.Test;

/** Option B mount (on the turret), pitch-corrected bearing and elevation, and the portrait roll. */
public class LimelightGeometryTest {
    @Test
    public void levelCameraBearingIsMinusTx() {
        assertEquals(-12.0, LimelightGeometry.bearingDeg(12.0, 0.0, 0.0), 1e-9);
        assertEquals(7.0, LimelightGeometry.elevationDeg(0.0, 7.0, 0.0), 1e-9);
    }

    @Test
    public void pitchCorrectionRoundTrips() {
        double[] pitches = {0.0, 20.0, 36.0};
        for (double p : pitches) {
            for (double b = -25.0; b <= 25.0; b += 5.0) {
                for (double e = 0.0; e <= 60.0; e += 10.0) {
                    double[] t = LimelightGeometry.txTyFor(b, e, p);
                    assertEquals(b, LimelightGeometry.bearingDeg(t[0], t[1], p), 1e-9);
                    assertEquals(e, LimelightGeometry.elevationDeg(t[0], t[1], p), 1e-9);
                }
            }
        }
    }

    @Test
    public void rawTxIsWrongOnAPitchedCamera() {
        // A tag 20 deg to the side and 55 deg up seen by a 36 deg pitched camera: raw tx is off by more than a degree.
        double[] t = LimelightGeometry.txTyFor(-20.0, 55.0, 36.0);
        assertTrue(Math.abs(t[0] - 20.0) > 1.0);
        assertEquals(-20.0, LimelightGeometry.bearingDeg(t[0], t[1], 36.0), 1e-9);
    }

    @Test
    public void theLensTurnsWithTheTurret() {
        double axisX = -100.0;
        double[] at0 = LimelightGeometry.lensInRobotMm(0.0);
        assertEquals(axisX + Vision.CAMERA_AT_TURRET0_X_MM, at0[0], 1e-9);
        assertEquals(Vision.CAMERA_AT_TURRET0_Y_MM, at0[1], 1e-9);
        double[] at90 = LimelightGeometry.lensInRobotMm(90.0);
        assertEquals(axisX - Vision.CAMERA_AT_TURRET0_Y_MM, at90[0], 1e-9);
        assertEquals(Vision.CAMERA_AT_TURRET0_X_MM, at90[1], 1e-9);
        // It looks along the shot: rearward at turret 0.
        assertEquals(180.0, LimelightGeometry.yawInRobotDeg(0.0), 1e-9);
        assertEquals(270.0, LimelightGeometry.yawInRobotDeg(90.0), 1e-9);
    }

    @Test
    public void cameraPoseRidesTheLift() {
        Pose2 robot = Pose2.ofDegrees(50.0, 60.0, 90.0);
        LimelightGeometry.CameraPose low = LimelightGeometry.cameraPose(robot, 0.0, 0.0);
        LimelightGeometry.CameraPose high = LimelightGeometry.cameraPose(robot, 0.0, 150.0);
        assertEquals(150.0 / 25.4, high.z - low.z, 1e-9);
        // Heading 90, turret 0: the camera faces -y (rearward), and the lens is behind and left of center.
        assertEquals(-90.0, Math.toDegrees(Math.atan2(Math.sin(low.yaw), Math.cos(low.yaw))), 1e-9);
        assertEquals(60.0 - 100.0 / 25.4, low.y, 1e-9);
        assertEquals(50.0 - Vision.CAMERA_AT_TURRET0_Y_MM / 25.4, low.x, 1e-9);
    }

    @Test
    public void predictedBearingIsCounterClockwise() {
        LimelightGeometry.CameraPose c = new LimelightGeometry.CameraPose(0, 0, 0, 10);
        assertEquals(45.0, LimelightGeometry.predictedBearingDeg(c, 10, 10), 1e-9);
        assertEquals(-45.0, LimelightGeometry.predictedBearingDeg(c, 10, -10), 1e-9);
        assertEquals(45.0, LimelightGeometry.predictedElevationDeg(c, 10, 0, 20), 1e-9);
    }

    @Test
    public void portraitRollIsUndone() {
        double was = Vision.RAW_TXTY_ROLL_DEG;
        try {
            Vision.RAW_TXTY_ROLL_DEG = 0.0;
            double[] same = LimelightGeometry.upright(3.0, 4.0);
            assertEquals(3.0, same[0], 1e-12);
            assertEquals(4.0, same[1], 1e-12);
            // Image turned 90 deg: what the camera reports as ty is really -tx.
            Vision.RAW_TXTY_ROLL_DEG = 90.0;
            double[] u = LimelightGeometry.upright(0.0, 10.0);
            assertEquals(-10.0, u[0], 1e-9);
            assertEquals(0.0, u[1], 1e-9);
        } finally {
            Vision.RAW_TXTY_ROLL_DEG = was;
        }
    }
}
