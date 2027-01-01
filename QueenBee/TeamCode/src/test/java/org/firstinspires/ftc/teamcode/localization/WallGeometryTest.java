package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.junit.Test;

/**
 * Which wall each face sees, the predicted reading (lens on the robot, bias), the outward
 * normals, and the reading's heading sensitivity (the measurement row the update uses).
 */
public class WallGeometryTest {
    private static final double S = FieldConfig.FIELD_SIZE_M;
    private final WallUpdate w = new WallUpdate(new WallUpdate.Params());

    @Test
    public void normalsPointOutOfTheField() {
        assertEquals(-1.0, WallUpdate.normalX(WallUpdate.WALL_RED), 0.0);
        assertEquals(1.0, WallUpdate.normalX(WallUpdate.WALL_BLUE), 0.0);
        assertEquals(-1.0, WallUpdate.normalY(WallUpdate.WALL_AUDIENCE), 0.0);
        assertEquals(1.0, WallUpdate.normalY(WallUpdate.WALL_REAR), 0.0);
    }

    @Test
    public void eachFaceSeesTheWallItPointsAt() {
        double x = 1.0;
        double y = 1.5;
        // heading 0: front +x (blue), left +y (rear), right -y (audience), rear -x (red)
        assertEquals(WallUpdate.WALL_BLUE, w.facingWall(WallSensorInputs.FRONT, x, y, 0));
        assertEquals(WallUpdate.WALL_REAR, w.facingWall(WallSensorInputs.LEFT, x, y, 0));
        assertEquals(WallUpdate.WALL_AUDIENCE, w.facingWall(WallSensorInputs.RIGHT, x, y, 0));
        assertEquals(WallUpdate.WALL_RED, w.facingWall(WallSensorInputs.REAR, x, y, 0));
        // heading pi/2: front +y
        assertEquals(WallUpdate.WALL_REAR, w.facingWall(WallSensorInputs.FRONT, x, y, Math.PI / 2));
    }

    @Test
    public void thePredictedReadingIsTheLensDistanceLessTheBias() {
        WallUpdate.Params p = new WallUpdate.Params();
        double x = 0.40;
        double y = 2.0;
        // facing the red wall (heading pi): the front lens is FRONT_LENS_X_M ahead of the center
        double r = w.predictedReadingM(WallSensorInputs.FRONT, x, y, Math.PI);
        double face = FieldConfig.FIELD_RAIL_INSET_M;
        assertEquals(x - face - QbConfig.WallSensors.FRONT_LENS_X_M - p.biasM, r, 1e-12);
        // the rear face toward the blue wall at heading pi
        double rr = w.predictedReadingM(WallSensorInputs.REAR, x, y, Math.PI);
        assertEquals(S - face - (x - QbConfig.WallSensors.REAR_LENS_X_M) - p.biasM, rr, 1e-12);
    }

    @Test
    public void aTurnedRobotReadsLongerOnlyThroughTheLensLever() {
        // the beam is perpendicular to the wall only when square; the update's row is d(reading)/d(pose)
        double x = 0.40;
        double y = 2.0;
        double e = 1e-6;
        double r0 = w.predictedReadingM(WallSensorInputs.FRONT, x, y, Math.PI);
        double rx = w.predictedReadingM(WallSensorInputs.FRONT, x + e, y, Math.PI);
        double ry = w.predictedReadingM(WallSensorInputs.FRONT, x, y + e, Math.PI);
        assertEquals(1.0, (rx - r0) / e, 1e-6); // the red wall's outward normal is -x: H = -n
        assertEquals(0.0, (ry - r0) / e, 1e-6);
        double rh = w.predictedReadingM(WallSensorInputs.FRONT, x, y, Math.PI + 0.01);
        assertTrue(Math.abs(rh - r0) < 0.001); // midline mounting: almost no heading lever (9.4)
    }
}
