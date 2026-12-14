package org.firstinspires.ftc.teamcode.config.generated;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.RobotGeometry;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.junit.Test;

/** Check C11: every CONFIG-GEN.md 4.8 known answer, with the lens rows at the CAD's 95.0 mm and the code's 100 mm. */
public class FramesKnownAnswerTest {
    private static final double MM = 1e-3;
    private static final double TOL = 0.0006 * MM;

    private static void assertPoint(String what, double x, double y, double z, double[] p) {
        assertEquals(what + " x", x * MM, p[0], TOL);
        assertEquals(what + " y", y * MM, p[1], TOL);
        assertEquals(what + " z", z * MM, p[2], TOL);
    }

    @Test
    public void lensRowsAtTheCadLateralOffset() {
        double[] p = new double[3];
        double x = QbConfig.Limelight.LENS_X_M;
        double z = QbConfig.Limelight.LENS_Z_M;
        RobotGeometry.turretToRobot(x, 0.095, z, 0.0, 0.0, p);
        assertPoint("theta 0", -99.9, 95.0, 424.95, p);
        RobotGeometry.turretToRobot(x, 0.095, z, Math.toRadians(90.0), 0.150, p);
        assertPoint("theta 90, h 150", -195.0, 0.1, 574.95, p);
        RobotGeometry.turretToRobot(x, 0.095, z, Math.toRadians(-200.0), 0.0, p);
        assertPoint("theta -200", -132.586, -89.237, 424.95, p);
        RobotGeometry.turretToRobot(x, 0.095, z, Math.toRadians(180.0), 0.0, p);
        assertPoint("theta 180", -100.1, -95.0, 424.95, p);
    }

    @Test
    public void lensRowsAtTheCodeConstant() {
        double[] p = new double[3];
        RobotGeometry.limelightLensRobot(0.0, 0.0, p);
        assertPoint("theta 0", -99.9, 100.0, 424.95, p);
        RobotGeometry.limelightLensRobot(Math.toRadians(90.0), 0.150, p);
        assertPoint("theta 90, h 150", -200.0, 0.1, 574.95, p);
        RobotGeometry.limelightLensRobot(Math.toRadians(-200.0), 0.0, p);
        assertPoint("theta -200", -134.296, -93.935, 424.95, p);
        RobotGeometry.limelightLensRobot(Math.toRadians(180.0), 0.0, p);
        assertPoint("theta 180", -100.1, -100.0, 424.95, p);
    }

    @Test
    public void shotHeadingInTheRobotFrame() {
        assertEquals(Math.PI, RobotGeometry.shotHeadingRobotRad(0.0), 1e-12);
        assertEquals(Math.toRadians(-20.0), RobotGeometry.shotHeadingRobotRad(Math.toRadians(-200.0)), 1e-12);
        assertEquals(0.0, RobotGeometry.shotHeadingRobotRad(Math.toRadians(180.0)), 1e-12);
    }

    @Test
    public void releaseCenterInTheTurretFrame() {
        double[] c = new double[2];
        RobotGeometry.releaseCenterTurret(false, Math.toRadians(80.0), c);
        assertEquals(-6.49 * MM, c[0], 0.006 * MM);
        assertEquals(410.54 * MM, c[1], 0.006 * MM);
        RobotGeometry.releaseCenterTurret(false, Math.toRadians(45.0), c);
        assertEquals(-24.96 * MM, c[0], 0.006 * MM);
        assertEquals(446.03 * MM, c[1], 0.006 * MM);
    }

    @Test
    public void frontSensorLensToTheField() {
        double[] p = new double[2];
        RobotGeometry.wallLensField(RobotGeometry.WALL_FRONT, 1.0, 2.0, Math.toRadians(90.0), p);
        assertEquals(1.000, p[0], 1e-9);
        assertEquals(2.210, p[1], 1e-9);
        FieldFrames.robotToField(1.0, 2.0, Math.toRadians(90.0), QbConfig.WallSensors.FRONT_LENS_X_M,
                QbConfig.WallSensors.FRONT_LENS_Y_M, p);
        assertEquals(2.210, p[1], 1e-9);
    }

    @Test
    public void wallRayRangeFromTheFieldCenter() {
        double half = FieldFrames.HALF_M;
        double cone = Math.toRadians(12.5);
        assertEquals(half - 0.21, RobotGeometry.wallRayRangeM(RobotGeometry.WALL_FRONT, half, half, 0.0,
                FieldFrames.SIZE_M, cone), 1e-9);
        assertEquals(half - 0.205, RobotGeometry.wallRayRangeM(RobotGeometry.WALL_LEFT, half, half, 0.0,
                FieldFrames.SIZE_M, cone), 1e-9);
        assertTrue(Double.isNaN(RobotGeometry.wallRayRangeM(RobotGeometry.WALL_FRONT, half, half,
                Math.toRadians(45.0), FieldFrames.SIZE_M, cone)));
    }

    @Test
    public void centerFrameToF() {
        // Synthetic numbers, not field dimensions: a point 0.1 m in from F's origin, given from the field center.
        double m = FieldFrames.centerMmToFMeters(100.0 - FieldConfig.FIELD_SIZE_M * 500.0);
        assertEquals(0.1, m, 1e-9);
        assertEquals(0.1 / 0.0254, FieldFrames.toInches(m), 1e-9);
    }

    @Test
    public void allianceFlip() {
        double[] p = new double[3];
        // Synthetic numbers, not field dimensions.
        FieldFrames.flipInches(10.0, 20.0, 0.0, p);
        assertEquals(FieldFrames.SIZE_IN - 10.0, p[0], 1e-9);
        assertEquals(FieldFrames.SIZE_IN - 20.0, p[1], 1e-9);
        assertEquals(Math.PI, p[2], 1e-12);
        // The flip is its own inverse, and F's center is half the size from each wall.
        FieldFrames.flipInches(p[0], p[1], p[2], p);
        assertEquals(10.0, p[0], 1e-9);
        assertEquals(20.0, p[1], 1e-9);
        FieldFrames.flip(FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, 0.0, p);
        assertEquals(FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, p[0], 1e-9);
        assertEquals(FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, p[1], 1e-9);
    }

    @Test
    public void oneFieldSizeEverywhere() {
        // FieldFrames reads field.size from the generated FieldConfig; FieldPoints and Kinetic's project use the same S.
        assertEquals(FieldConfig.FIELD_SIZE_M, FieldFrames.SIZE_M, 0.0);
        assertEquals(FieldConfig.FIELD_SIZE_M / 0.0254, FieldFrames.SIZE_IN, 1e-9);
        assertEquals(FieldConfig.FIELD_SIZE_M / 2.0, FieldFrames.HALF_M, 1e-12);
        assertEquals(FieldConfig.FIELD_SIZE_M * 1000.0 / 2.0, FieldFrames.CENTER_OFFSET_MM, 1e-9);
        assertEquals(FieldFrames.SIZE_IN, FieldPoints.SIZE_IN, 0.0);
        assertEquals(FieldFrames.SIZE_IN / 2.0, FieldPoints.CENTER_IN, 1e-9);
    }

    @Test
    public void ftcFrameRoundTrip() {
        double[] p = new double[3];
        FieldFrames.ftcToF(0.0, 0.0, 0.0, p);
        assertEquals(FieldFrames.HALF_M, p[0], 1e-12);
        assertEquals(FieldFrames.HALF_M, p[1], 1e-12);
        assertEquals(-Math.PI / 2.0, p[2], 1e-12);
        FieldFrames.ftcToF(1.0, 0.5, 0.3, p);
        double[] q = new double[3];
        FieldFrames.fToFtc(p[0], p[1], p[2], q);
        assertEquals(1.0, q[0], 1e-12);
        assertEquals(0.5, q[1], 1e-12);
        assertEquals(0.3, q[2], 1e-12);
    }

    @Test
    public void countsDriveAndAccelerationCaps() {
        assertEquals(62.578, QbConfig.Turret.COUNTS_PER_DEG, 0.0005);
        assertEquals(4.806, QbConfig.Lift.COUNTS_PER_M / 1000.0, 0.0005);
        assertEquals(1.699, QbConfig.Drive.FREE_SPEED_MPS, 0.0005);
        assertEquals(66.89, FieldFrames.toInches(QbConfig.Drive.FREE_SPEED_MPS), 0.005);
        assertEquals(3.2166, QbConfig.Drive.ACCEL_CAP_LIFT_DOWN_MPS2, 0.00005);
        assertEquals(2.7851, QbConfig.Drive.ACCEL_CAP_LIFT_UP_MPS2, 0.00005);
        assertEquals(126.6, FieldFrames.toInches(QbConfig.Drive.ACCEL_CAP_LIFT_DOWN_MPS2), 0.05);
        assertEquals(109.6, FieldFrames.toInches(QbConfig.Drive.ACCEL_CAP_LIFT_UP_MPS2), 0.05);
    }
}
