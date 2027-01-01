package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.teleop.TestView;
import org.junit.Test;

public class DockControllerTest {
    private static final double DT = DriveToPoseTest.DT;

    /** Unit normal out through the field wall nearest the axis. */
    public static double[] wallNormal(double[] axis) {
        double[][] normals = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
        double[] distance = {axis[0], FieldFrames.SIZE_M - axis[0], axis[1], FieldFrames.SIZE_M - axis[1]};
        int nearest = 0;
        for (int i = 1; i < 4; i++) {
            nearest = distance[i] < distance[nearest] ? i : nearest;
        }
        return normals[nearest];
    }

    /** A dock run: the shovel sweeps out 0.3 s into WAIT_SWEEP; returns the plant. */
    private static DriveToPoseTest.Plant dock(DockController d, double[] axis, double trueDepth, double startAlong,
                                              double startLateral, double startYaw, TuningView view, double maxS,
                                              boolean backOffAfterContact) {
        return dock(d, axis, trueDepth, startAlong, startLateral, startYaw, view, maxS, backOffAfterContact, 0.0);
    }

    /** As above; {@code kickM}: the FLOWER shoves the robot this far sideways on every contact. */
    private static DriveToPoseTest.Plant dock(DockController d, double[] axis, double trueDepth, double startAlong,
                                              double startLateral, double startYaw, TuningView view, double maxS,
                                              boolean backOffAfterContact, double kickM) {
        double[] n = wallNormal(axis);
        double nose = Math.atan2(n[1], n[0]);
        double x = axis[0] - n[0] * startAlong - n[1] * startLateral;
        double y = axis[1] - n[1] * startAlong + n[0] * startLateral;
        DriveToPoseTest.Plant p = new DriveToPoseTest.Plant(AccelCaps.FULL_POWER_SPEED_MPS, x, y, nose + startYaw);
        p.nx = n[0];
        p.ny = n[1];
        p.limit = axis[0] * n[0] + axis[1] * n[1] - trueDepth;
        AccelCaps caps = new AccelCaps(view);
        d.start(axis[0], axis[1]);
        double sweepS = 0;
        double contactS = 0;
        DockController.State last = d.state();
        for (double t = 0; t < maxS; t += DT) {
            if (d.state() == DockController.State.WAIT_SWEEP) {
                sweepS += DT;
            }
            boolean swept = sweepS >= 0.3;
            if (d.state() == DockController.State.CONTACT) {
                contactS += DT;
            }
            boolean backOff = backOffAfterContact && contactS >= 0.5;
            double range = p.touching ? 0.01 : Double.NaN;
            d.step(p.x, p.y, p.h, p.vx, p.vy, 0.0, DT, range, swept, backOff, caps.alongRobot(0.0, 1.0, 0.0));
            boolean justContacted = d.state() == DockController.State.CONTACT && last != DockController.State.CONTACT;
            last = d.state();
            if (justContacted && kickM > 0) {
                // the FLOWER shoves the robot sideways as it lands
                p.x += -n[1] * kickM;
                p.y += n[0] * kickM;
                p.step(d.forward(), d.left(), d.turn(), DT);
                continue;
            }
            if (!d.active() || (!backOffAfterContact && d.docked())) {
                break;
            }
            p.step(d.forward(), d.left(), d.turn(), DT);
        }
        return p;
    }

    @Test
    public void oneHundredSeededDocksEndOnContactInsideTheGates() {
        TestView view = new TestView();
        double[] axis = new double[2];
        Random rnd = new Random(38063);
        double worstLat = 0;
        double worstYaw = 0;
        for (int i = 0; i < 100; i++) {
            Assists.flowerAxis(i % 2 == 0 ? Alliance.RED : Alliance.BLUE, (i / 2) % 2, axis);
            DockController d = new DockController(new DriveToPose(new AccelCaps(view)));
            double trueDepth = DockController.ESTIMATE_DEPTH_M + (rnd.nextDouble() - 0.5) * 0.06;
            double along = DockController.ESTIMATE_DEPTH_M + d.standoffM() + 0.2 + rnd.nextDouble() * 0.5;
            double lateral = (rnd.nextDouble() - 0.5) * 0.3;
            double yaw = Math.toRadians((rnd.nextDouble() - 0.5) * 30);
            DriveToPoseTest.Plant p = dock(d, axis, trueDepth, along, lateral, yaw, view, 15.0, false);
            worstLat = Math.max(worstLat, Math.abs(d.lateralM()));
            worstYaw = Math.max(worstYaw, Math.abs(d.yawRad()));
            assertTrue("dock " + i + " ended " + d.state() + " " + d.refuse(), d.docked());
            assertTrue("dock " + i + " touches the FLOWER", p.touching || d.alongM() <= DockController.MIN_DEPTH_M);
        }
        assertTrue(worstLat <= 0.050);
        assertTrue(worstYaw <= Math.toRadians(2.0));
    }

    @Test
    public void theUnmeasuredDepthIsTheManualEstimate() {
        assertEquals(QbConfig.Size.EXTENT_FRONT_M + FieldConfig.FLOWER_RING_RADIUS_M + 0.002,
                DockController.ESTIMATE_DEPTH_M, 1e-12);
        TestView view = new TestView();
        DockController d = new DockController(new DriveToPose(new AccelCaps(view)));
        d.start(FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_RED_WALL_AXIS_Y_M);
        assertEquals(DockController.ESTIMATE_DEPTH_M, d.depthM(), 0);
    }

    @Test
    public void aMeasuredOffsetEndsAtItsDepthWithoutAWall() {
        TestView view = new TestView();
        DockController d = new DockController(new DriveToPose(new AccelCaps(view)));
        d.axisOffsetM = 0.30;
        double[] axis = new double[2];
        Assists.flowerAxis(Alliance.RED, 0, axis);
        dock(d, axis, 0.0, 1.0, 0.05, 0.05, view, 15.0, false);
        assertTrue(d.state() + "", d.docked());
        assertEquals(0.30, d.alongM(), 0.02);
    }

    @Test
    public void anOffCenterContactRetriesOnceThenRefuses() {
        TestView view = new TestView();
        DockController d = new DockController(new DriveToPose(new AccelCaps(view)));
        double[] axis = new double[2];
        Assists.flowerAxis(Alliance.RED, 0, axis);
        dock(d, axis, DockController.ESTIMATE_DEPTH_M, 1.0, 0.0, 0.1, view, 40.0, false, 0.08);
        assertSame(DockController.State.REFUSED, d.state());
        assertSame(DockController.Refuse.OFF_CENTER, d.refuse());
        assertEquals(0.0, d.forward(), 0);
    }

    /** The pose's heading went wrong at the FLOWER: the back-off must not push sideways with the shovel under it. */
    @Test
    public void theBackOffIsStraightBackWithAWrongHeading() {
        for (double wrong = -60.0; wrong <= 60.0; wrong += 30.0) {
            TestView view = new TestView();
            DockController d = new DockController(new DriveToPose(new AccelCaps(view)));
            double[] axis = new double[2];
            Assists.flowerAxis(Alliance.RED, 1, axis);
            DriveToPoseTest.Plant p = dock(d, axis, DockController.ESTIMATE_DEPTH_M, 1.0, 0.0, 0.0, view, 15.0, false);
            assertTrue(d.docked());
            double h = p.h + Math.toRadians(wrong);
            for (int i = 0; i < 5; i++) {
                d.step(p.x, p.y, h, 0.0, 0.0, 0.0, 0.02, Double.NaN, true, true, 2.0);
            }
            assertSame(DockController.State.BACK_OFF, d.state());
            assertTrue("backward", d.forward() < 0.0);
            assertEquals("no sideways push at " + wrong, 0.0, d.left(), 1e-9);
        }
    }

    @Test
    public void anEarlyHitRetriesOnceThenRefuses() {
        TestView view = new TestView();
        DockController d = new DockController(new DriveToPose(new AccelCaps(view)));
        double[] axis = new double[2];
        Assists.flowerAxis(Alliance.RED, 0, axis);
        // stopped 0.12 m short of the FLOWER
        dock(d, axis, DockController.ESTIMATE_DEPTH_M + 0.12, 1.0, 0.0, 0.0, view, 40.0, false);
        assertSame(DockController.State.REFUSED, d.state());
        assertSame(DockController.Refuse.BLOCKED, d.refuse());
        assertEquals(0.0, d.forward(), 0);
    }

    @Test
    public void theShovelsBackOffClearsTheStandoff() {
        TestView view = new TestView();
        DockController d = new DockController(new DriveToPose(new AccelCaps(view)));
        double[] axis = new double[2];
        Assists.flowerAxis(Alliance.RED, 1, axis);
        DriveToPoseTest.Plant p = dock(d, axis, DockController.ESTIMATE_DEPTH_M, 1.0, 0.02, 0.0, view, 20.0, true);
        assertSame(DockController.State.CLEAR, d.state());
        double[] n = wallNormal(axis);
        double along = -((p.x - axis[0]) * n[0] + (p.y - axis[1]) * n[1]);
        assertTrue(along >= DockController.ESTIMATE_DEPTH_M + d.standoffM() - 0.03);
    }

    @Test
    public void aLostPoseRefusesWithZeroPower() {
        TestView view = new TestView();
        DockController d = new DockController(new DriveToPose(new AccelCaps(view)));
        d.start(FieldConfig.FLOWER_REAR_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_Y_M);
        d.step(Double.NaN, 1, 0, 0, 0, 0, DT, Double.NaN, false, false, 2.0);
        assertSame(DockController.Refuse.NO_POSE, d.refuse());
        assertEquals(0.0, d.forward(), 0);
        d.cancel();
        assertSame(DockController.State.IDLE, d.state());
    }

    @Test
    public void theMeasuredAxisMovesTheGoalUntilTheContact() {
        TestView view = new TestView();
        double[] axis = new double[2];
        Assists.flowerAxis(Alliance.RED, 0, axis);
        DockController d = new DockController(new DriveToPose(new AccelCaps(view)));
        d.start(axis[0], axis[1]);
        d.aim(axis[0], axis[1] + 0.04);
        d.step(axis[0] + 1.0, axis[1] + 0.04, Math.PI, 0, 0, 0.0, 0.02, Double.NaN, false, false, 1.0);
        assertEquals("centered on the measured axis", 0.0, d.lateralM(), 1e-9);
        d.cancel();
        d.aim(axis[0], axis[1]);
        assertEquals(DockController.State.IDLE, d.state());
    }
}
