package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

import java.util.SplittableRandom;

/** Wall cones blocked by balls, a robot, the HIVE, and FLOWERs, plus read-through; noise off. */
public class WallRaysBlockTest {
    private static final double L = FieldConfig.FIELD_SIZE_M;
    /** The panel's distance inside the tile edge, and the far panel; the lenses here see the rail first past its reach. */
    private static final double IN = FieldConfig.FIELD_RAIL_INSET_M;

    private static WallRays rays(FieldBlockers b) {
        WallRays w = new WallRays(new SimNoise(new SplittableRandom(1)), false);
        w.blockers = b;
        return w;
    }

    private static SimChassis at(double x, double y, double h) {
        SimChassis c = new SimChassis();
        c.place(x, y, h);
        return c;
    }

    @Test
    public void perimeterOnlyIsTheM1PlanarReading() {
        WallRays w = rays(null);
        SimChassis c = at(1.0, 1.8, 0.0);
        double left = w.nearest(c, WallRays.LEFT);
        assertEquals(L - IN - WallRays.RAIL_STEP_M - 1.8 - QbConfig.WallSensors.LEFT_LENS_Y_M, left, 1e-12);
        assertEquals(left, w.wallRangeM[WallRays.LEFT], 0.0);
        assertEquals(FieldBlockers.Kind.NONE, w.blockedKind[WallRays.LEFT]);
        double front = w.nearest(c, WallRays.FRONT);
        assertEquals(L - IN - WallRays.RAIL_STEP_M - 1.0 - QbConfig.WallSensors.FRONT_LENS_X_M, front, 1e-12);
    }

    @Test
    public void aBallOnTheFloorBlocksTheRearSensorFromItsLowerRow() {
        FieldBlockers b = new FieldBlockers();
        WallRays w = rays(b);
        SimChassis c = at(2.0, 1.0, 0.0);
        double lensX = 2.0 + QbConfig.WallSensors.REAR_LENS_X_M;
        b.addBall(lensX - 0.45, 1.0, FieldConfig.PIECE_NECTAR_DIAMETER_M);
        double r = w.nearest(c, WallRays.REAR);
        assertEquals(FieldBlockers.Kind.BALL, w.blockedKind[WallRays.REAR]);
        assertTrue("the ball, not the wall: " + r, r < 0.45 && r > 0.3);
        assertEquals("the clean wall range is kept as truth", lensX - IN - WallRays.RAIL_STEP_M, w.wallRangeM[WallRays.REAR], 1e-12);
        // A POLLEN right under the lens is below every ray: not seen.
        FieldBlockers b2 = new FieldBlockers();
        WallRays w2 = rays(b2);
        b2.addBall(lensX - 0.12, 1.0, FieldConfig.PIECE_POLLEN_DIAMETER_M);
        w2.nearest(c, WallRays.REAR);
        assertEquals(FieldBlockers.Kind.NONE, w2.blockedKind[WallRays.REAR]);
    }

    @Test
    public void aPartnerRobotBlocksASideSensorAcrossTheCone() {
        FieldBlockers b = new FieldBlockers();
        WallRays w = rays(b);
        SimChassis c = at(1.5, 1.0, 0.0);
        double lensY = 1.0 + QbConfig.WallSensors.LEFT_LENS_Y_M;
        // Square in front of the left lens, 0.5 m away.
        int id = b.addRobot(1.5, lensY + 0.5 + FieldBlockers.ROBOT_SIDE_M / 2.0, 0.0);
        double r = w.nearest(c, WallRays.LEFT);
        assertEquals(FieldBlockers.Kind.ROBOT, w.blockedKind[WallRays.LEFT]);
        assertEquals("its face, 0.5 m away", 0.5, r, 1e-9);
        // Off the axis by 10 deg (inside the 12.5 deg half cone): the edge rays still find it.
        double d = 0.8;
        double off = d * StrictMath.tan(StrictMath.toRadians(10.0));
        b.moveBox(id, 1.5 + off + FieldBlockers.ROBOT_SIDE_M / 2.0, lensY + d + FieldBlockers.ROBOT_SIDE_M / 2.0, 0.0);
        w.nearest(c, WallRays.LEFT);
        assertEquals(FieldBlockers.Kind.ROBOT, w.blockedKind[WallRays.LEFT]);
        // Outside the cone: the wall again.
        b.moveBox(id, 1.5 + 1.0 + FieldBlockers.ROBOT_SIDE_M, lensY + 0.5, 0.0);
        w.nearest(c, WallRays.LEFT);
        assertEquals(FieldBlockers.Kind.NONE, w.blockedKind[WallRays.LEFT]);
        b.boxOn(id, false);
        assertEquals(L - IN - WallRays.RAIL_STEP_M - lensY, w.nearest(c, WallRays.LEFT), 1e-12);
    }

    @Test
    public void theHiveLegBlocksTheFrontSensor() {
        FieldBlockers b = new FieldBlockers().addFieldElements();
        WallRays w = rays(b);
        double mid = L / 2.0;
        double legX = mid - FieldBlockers.HIVE_FRAME_HALF_X_M + FieldBlockers.HIVE_LEG_M / 2.0;
        double legY = mid - FieldBlockers.HIVE_FRAME_DEPTH_M / 2.0 + FieldBlockers.HIVE_LEG_M / 2.0;
        double rx = legX - 0.6;
        SimChassis c = at(rx, legY, 0.0);
        double r = w.nearest(c, WallRays.FRONT);
        assertEquals(FieldBlockers.Kind.HIVE, w.blockedKind[WallRays.FRONT]);
        double face = legX - FieldBlockers.HIVE_LEG_M / 2.0;
        assertEquals(face - (rx + QbConfig.WallSensors.FRONT_LENS_X_M), r, 1e-9);
    }

    @Test
    public void aFlowerBlocksTheFrontSensorNearItsWall() {
        FieldBlockers b = new FieldBlockers().addFieldElements();
        WallRays w = rays(b);
        double y = FieldConfig.FLOWER_RED_WALL_AXIS_Y_M;
        SimChassis c = at(0.6, y, StrictMath.PI);
        double r = w.nearest(c, WallRays.FRONT);
        assertEquals(FieldBlockers.Kind.FLOWER, w.blockedKind[WallRays.FRONT]);
        double pipe = FieldConfig.FLOWER_RED_WALL_AXIS_X_M + FieldConfig.FLOWER_TOP_OPENING_M / 2.0;
        double lensX = 0.6 - QbConfig.WallSensors.FRONT_LENS_X_M;
        assertEquals(lensX - pipe, r, 1e-6);
        assertEquals("the wall would read farther", lensX - IN - WallRays.RAIL_STEP_M, w.wallRangeM[WallRays.FRONT], 1e-9);
    }

    @Test
    public void clearPanelReadThroughReportsBeyondTheWallInItsWindow() {
        WallRays w = rays(null);
        SimChassis c = at(1.0, 3.33, 0.0);
        double wall = L - IN - 3.33 - QbConfig.WallSensors.LEFT_LENS_Y_M;
        w.readThrough(WallRays.LEFT, 0.1, 0.2, 0.6);
        w.step(c, 0.05);
        assertEquals(wall, w.reportedM[WallRays.LEFT], 1e-12);
        assertFalse(w.readThroughNow[WallRays.LEFT]);
        w.step(c, 0.1);                                    // t = 0.15: inside the window
        assertTrue(w.readThroughNow[WallRays.LEFT]);
        assertEquals(wall + 0.6, w.reportedM[WallRays.LEFT], 1e-12);
        assertEquals("truth keeps the wall", wall, w.wallRangeM[WallRays.LEFT], 1e-12);
        w.step(c, 0.1);                                    // t = 0.25: past it
        assertFalse(w.readThroughNow[WallRays.LEFT]);
        assertEquals(wall, w.reportedM[WallRays.LEFT], 1e-12);
    }

    @Test
    public void raysPassOverTheWallTopFromTheUpperRowOnly() {
        // Far from the wall the upper row clears the wall top; the middle row still reads the panel.
        WallRays w = rays(null);
        SimChassis c = at(1.0, 1.0, StrictMath.PI / 2.0);
        double r = w.nearest(c, WallRays.FRONT);
        assertEquals(L - IN - WallRays.RAIL_STEP_M - 1.0 - QbConfig.WallSensors.FRONT_LENS_X_M, r, 1e-12);
    }

    @Test
    public void aMisplacedWallIsReadWhereItStands() {
        SimChassis c = at(1.0, 1.8, 0.0);
        double before = rays(null).nearest(c, WallRays.LEFT);
        try {
            SimTruth.wall[3] -= 0.02;
            assertEquals(before - 0.02, rays(null).nearest(c, WallRays.LEFT), 1e-12);
        } finally {
            SimTruth.draw(0);
        }
    }
}
