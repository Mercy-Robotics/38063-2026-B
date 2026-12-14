package org.firstinspires.ftc.teamcode.config.generated;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.RobotGeometry;
import org.junit.Test;

/** Check C8: RobotGeometry reproduces every golden point (CAD points at named poses) within 0.01 mm. */
public class GoldenPosesTest {
    private static final double TOL = 1e-5;

    @Test
    public void robotGeometryReproducesEveryGoldenPoint() {
        double[] out = new double[3];
        double[] rel = new double[2];
        assertTrue(GoldenPoses.COUNT > 0);
        for (int i = 0; i < GoldenPoses.COUNT; i++) {
            double th = Math.toRadians(GoldenPoses.TURRET_DEG[i]);
            double[] in = GoldenPoses.INPUT_TURRET_M[i];
            String what = GoldenPoses.NAME[i] + " at turret " + GoldenPoses.TURRET_DEG[i] + ", lift "
                    + GoldenPoses.LIFT_M[i];
            if ("release".equals(GoldenPoses.KIND[i])) {
                boolean nectar = "NECTAR".equals(GoldenPoses.BALL[i]);
                double hood = Math.toRadians(GoldenPoses.HOOD_DEG[i]);
                RobotGeometry.releaseCenterTurret(nectar, hood, rel);
                assertEquals(what + " x", in[0], rel[0], TOL);
                assertEquals(what + " z", in[2], rel[1], TOL);
                RobotGeometry.releaseCenterRobot(nectar, hood, th, GoldenPoses.LIFT_M[i], out);
            } else {
                RobotGeometry.turretToRobot(in[0], in[1], in[2], th, GoldenPoses.LIFT_M[i], out);
            }
            for (int k = 0; k < 3; k++) {
                assertEquals(what + " axis " + k, GoldenPoses.ROBOT_M[i][k], out[k], TOL);
            }
        }
    }

    @Test
    public void theGoldenLensIsTheCadLensNotTheCodeConstant() {
        for (int i = 0; i < GoldenPoses.COUNT; i++) {
            if ("limelight.lens".equals(GoldenPoses.NAME[i])) {
                double[] in = GoldenPoses.INPUT_TURRET_M[i];
                assertEquals(QbConfig.Limelight.LENS_X_M, in[0], 1e-9);
                assertEquals(0.095, in[1], 1e-9);
                assertEquals(QbConfig.Limelight.LENS_Z_M, in[2], 1e-9);
            }
        }
    }
}
