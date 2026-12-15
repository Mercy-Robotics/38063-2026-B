package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * LOCALIZATION.md 8.4: the lens rides the turret and the lift. Known answers at turret 0, +90, 180, and -200 deg and
 * lift 0 and 150 mm; the fixed 100 mm lateral offset (decision 8b); the portrait roll; the angles against the test-only
 * projector of {@link LocFixtures}; the analytic Jacobian against a numeric one.
 */
public class CameraChainTest {
    private static final double DEG = Math.PI / 180.0;
    private final CameraChain chain = CameraChain.fromConfig();

    @Test
    public void theLensOffsetIsTheFixed100Mm() {
        assertEquals(0.100, chain.lensLateralM(), 1e-12);
        assertEquals(QbConfig.Limelight.BODY_OFFSET_DECISION_M, chain.lensLateralM(), 1e-12);
        assertEquals(0.0, chain.imageRollRad(), 0.0);
    }

    @Test
    public void knownLensPointsOnTheTurretAndLift() {
        double ax = QbConfig.Turret.AXIS_X_M;
        double ay = QbConfig.Turret.AXIS_Y_M;
        double lx = QbConfig.Limelight.LENS_X_M;
        double ly = QbConfig.Limelight.LENS_Y_M;
        double z0 = QbConfig.Limelight.LENS_Z_M;
        double[][] cases = {
                // turret deg, lift m, expected lens x, y (robot at the origin, heading 0)
                {0, 0, ax + lx, ay + ly},
                {90, 0, ax - ly, ay + lx},
                {180, 0.15, ax - lx, ay - ly},
                {-200, 0.15, ax + Math.cos(-200 * DEG) * lx - Math.sin(-200 * DEG) * ly,
                        ay + Math.sin(-200 * DEG) * lx + Math.cos(-200 * DEG) * ly}};
        CameraChain.CamPose cam = new CameraChain.CamPose();
        for (double[] c : cases) {
            chain.cameraInField(0, 0, 0, c[0] * DEG, c[1], 0, cam);
            assertEquals("x at " + c[0], c[2], cam.xM, 1e-12);
            assertEquals("y at " + c[0], c[3], cam.yM, 1e-12);
            assertEquals(z0 + c[1], cam.zM, 1e-12);
            // the optical axis: yaw = heading + yaw0 + turret, pitched up by PITCH_RAD
            double yaw = QbConfig.Limelight.YAW_AT_TURRET0_RAD + c[0] * DEG;
            double p = QbConfig.Limelight.PITCH_RAD;
            assertEquals(Math.cos(p) * Math.cos(yaw), cam.r[0], 1e-12);
            assertEquals(Math.cos(p) * Math.sin(yaw), cam.r[3], 1e-12);
            assertEquals(Math.sin(p), cam.r[6], 1e-12);
        }
        // at turret 0 the camera looks along -x (the shot direction)
        chain.cameraInField(0, 0, 0, 0, 0, 0, cam);
        assertTrue(cam.r[0] < -0.5);
    }

    @Test
    public void anglesAgreeWithTheIndependentProjector() {
        Random r = new Random(7);
        LocFixtures.Camera ref = new LocFixtures.Camera();
        CameraChain.CamPose cam = new CameraChain.CamPose();
        double[] a = new double[2];
        double[] b = new double[2];
        for (int i = 0; i < 500; i++) {
            double x = 3 * r.nextDouble();
            double y = 3 * r.nextDouble();
            double h = (r.nextDouble() * 2 - 1) * Math.PI;
            double psi = (r.nextDouble() * 2 - 1) * 200 * DEG;
            double lift = 0.15 * r.nextDouble();
            ref.pose(x, y, h, psi, lift);
            chain.cameraInField(x, y, h, psi, lift, 0, cam);
            double px = cam.xM + 2 * cam.r[0] + 0.3 * r.nextGaussian();
            double py = cam.yM + 2 * cam.r[3] + 0.3 * r.nextGaussian();
            double pz = cam.zM + 2 * cam.r[6] + 0.3 * r.nextGaussian();
            if (!ref.angles(px, py, pz, a)) {
                continue;
            }
            CameraChain.predictAngles(cam, px, py, pz, b);
            assertEquals(a[0], b[0], 1e-9);
            assertEquals(a[1], b[1], 1e-9);
        }
    }

    @Test
    public void thePortraitRollTurnsTheImageAQuarterTurn() {
        CameraChain upright = CameraChain.fromConfig();
        CameraChain rolled = new CameraChain(QbConfig.Turret.AXIS_X_M, QbConfig.Turret.AXIS_Y_M,
                QbConfig.Limelight.LENS_X_M, QbConfig.Limelight.LENS_Y_M, QbConfig.Limelight.LENS_Z_M,
                QbConfig.Limelight.YAW_AT_TURRET0_RAD, QbConfig.Limelight.PITCH_RAD, Math.PI / 2);
        CameraChain.CamPose c0 = new CameraChain.CamPose();
        CameraChain.CamPose c1 = new CameraChain.CamPose();
        upright.cameraInField(2, 1.8, 0, 0, 0, 0, c0);
        rolled.cameraInField(2, 1.8, 0, 0, 0, 0, c1);
        double[] a = new double[2];
        double[] b = new double[2];
        CameraChain.predictAngles(c0, 1.2, 1.6, 1.1, a);
        CameraChain.predictAngles(c1, 1.2, 1.6, 1.1, b);
        assertEquals(-a[1], b[0], 1e-9);
        assertEquals(a[0], b[1], 1e-9);
    }

    @Test
    public void theAnalyticJacobianMatchesANumericOne() {
        double[] out = new double[2];
        double[] jac = new double[8];
        double[] p = new double[2];
        double[] m = new double[2];
        double[] q = {2.8, 1.8, 0.2, 0.01};
        double turret = -0.25;
        double lift = 0.07;
        double tx = 1.4;
        double ty = 1.45;
        double tz = 1.2;
        chain.predictWithJacobian(q[0], q[1], q[2], turret, lift, q[3], tx, ty, tz, out, jac);
        double e = 1e-6;
        double[] scratch = new double[8];
        for (int k = 0; k < 4; k++) {
            double[] qp = q.clone();
            double[] qm = q.clone();
            qp[k] += e;
            qm[k] -= e;
            chain.predictWithJacobian(qp[0], qp[1], qp[2], turret, lift, qp[3], tx, ty, tz, p, scratch);
            chain.predictWithJacobian(qm[0], qm[1], qm[2], turret, lift, qm[3], tx, ty, tz, m, scratch);
            assertEquals("d tx / d q" + k, (p[0] - m[0]) / (2 * e), jac[k], 1e-6);
            assertEquals("d ty / d q" + k, (p[1] - m[1]) / (2 * e), jac[4 + k], 1e-6);
        }
    }
}
