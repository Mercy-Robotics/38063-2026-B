package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.logging.AScopeFrame;
import org.junit.Test;

import java.util.SplittableRandom;

/**
 * {@code AScopeFrameTest} (SIM-3D-DESIGN 3.1): the P to A transform at known points (corners, the center, the wall
 * middles, a robot near the red-audience corner facing blue), headings, and rotations: a P-axes rotation turned into
 * A with {@code q_z(+90) * q_P} moves a vector the same way as moving it in P and then changing its axes.
 */
public class AScopeFrameTest {
    private static final double S = FieldConfig.FIELD_SIZE_M;
    private static final double C = S / 2.0;
    private static final double EPS = 1e-12;

    @Test
    public void knownPoints() {
        AScopeFrame f = AScopeFrame.manual();
        assertEquals(C, f.centerM, 0.0);
        assertTrue(f.isManual());
        // the field center is A's origin
        assertEquals(0.0, f.x(C, C), EPS);
        assertEquals(0.0, f.y(C, C), EPS);
        // P's origin (red-alliance-wall and audience-wall corner)
        assertEquals(C, f.x(0.0, 0.0), EPS);
        assertEquals(-C, f.y(0.0, 0.0), EPS);
        // the blue wall's middle is +Y_A; the red wall's middle -Y_A
        assertEquals(0.0, f.x(S, C), EPS);
        assertEquals(C, f.y(S, C), EPS);
        assertEquals(-C, f.y(0.0, C), EPS);
        // the audience wall's middle is +X_A; the far (rear) wall's middle -X_A
        assertEquals(C, f.x(C, 0.0), EPS);
        assertEquals(-C, f.x(C, S), EPS);
        // a robot at P (0.5 m, 0.5 m) facing blue (+x_P)
        assertEquals(C - 0.5, f.x(0.5, 0.5), EPS);
        assertEquals(0.5 - C, f.y(0.5, 0.5), EPS);
        assertEquals(StrictMath.PI / 2.0, AScopeFrame.heading(0.0), EPS);
    }

    @Test
    public void headingsWrap() {
        assertEquals(StrictMath.PI, AScopeFrame.heading(StrictMath.PI / 2.0), EPS);
        assertEquals(0.0, AScopeFrame.heading(-StrictMath.PI / 2.0), EPS);
        assertEquals(-StrictMath.PI / 2.0, AScopeFrame.heading(StrictMath.PI), EPS);
        assertEquals(-StrictMath.PI / 2.0, AScopeFrame.heading(-StrictMath.PI), EPS);
    }

    @Test
    public void localCenterOverride() {
        AScopeFrame f = new AScopeFrame(1.75);
        assertEquals(false, f.isManual());
        assertEquals(1.75, f.x(0.0, 0.0), EPS);
        assertEquals(0.25, f.y(2.0, 0.0), EPS);
    }

    @Test
    public void rotationsMatchTheAxisChange() {
        double[] qa = new double[4];
        AScopeFrame.rotation(1.0, 0.0, 0.0, 0.0, qa, 0);
        double c = StrictMath.sqrt(0.5);
        assertEquals(c, qa[0], EPS);
        assertEquals(0.0, qa[1], EPS);
        assertEquals(0.0, qa[2], EPS);
        assertEquals(c, qa[3], EPS);
        SplittableRandom rng = new SplittableRandom(3L);
        for (int t = 0; t < 50; t++) {
            double[] qp = {rng.nextDouble(-1, 1), rng.nextDouble(-1, 1), rng.nextDouble(-1, 1), rng.nextDouble(-1, 1)};
            double n = Math.sqrt(qp[0] * qp[0] + qp[1] * qp[1] + qp[2] * qp[2] + qp[3] * qp[3]);
            for (int i = 0; i < 4; i++) {
                qp[i] /= n;
            }
            double[] v = {rng.nextDouble(-1, 1), rng.nextDouble(-1, 1), rng.nextDouble(-1, 1)};
            // the model vector placed in P, then written in A's axes (X_A = -y_P, Y_A = x_P)
            double[] inP = rotate(qp, v);
            double[] expect = {-inP[1], inP[0], inP[2]};
            AScopeFrame.rotation(qp[0], qp[1], qp[2], qp[3], qa, 0);
            // the same model vector posed with the A rotation lands on it
            double[] got = rotate(qa, v);
            for (int i = 0; i < 3; i++) {
                assertEquals(expect[i], got[i], 1e-12);
            }
        }
    }

    /** v rotated by the unit quaternion q = (w, x, y, z). */
    static double[] rotate(double[] q, double[] v) {
        double w = q[0];
        double x = q[1];
        double y = q[2];
        double z = q[3];
        double[][] r = {
                {1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
                {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
                {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
        return new double[]{r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
                r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2], r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2]};
    }
}
