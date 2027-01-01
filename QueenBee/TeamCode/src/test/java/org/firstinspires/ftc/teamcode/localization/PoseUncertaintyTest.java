package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.math.Kalman3;
import org.junit.Test;

/**
 * No growth when still; growth with distance and turn only; {@code F} against a numeric
 * Jacobian; the floors (5 mm, 0.05 deg); the start covariance in wall axes; the tag accept; the reset inflation.
 */
public class PoseUncertaintyTest {
    private static final double DEG = Math.PI / 180.0;
    private final double[] c = new double[9];

    private static PoseUncertainty fresh() {
        PoseUncertainty u = new PoseUncertainty(new Kalman3());
        u.setNoise(0.015, 0.010, 0.003, 0.001, 0.0, 0.02);
        u.setFloors(0.005, 0.05 * DEG);
        u.resetDiagonal(0.01, 0.01, 0.5 * DEG);
        return u;
    }

    @Test
    public void noGrowthWhenStill() {
        PoseUncertainty u = fresh();
        u.covariance(c);
        double[] before = c.clone();
        for (int i = 0; i < 1000; i++) {
            u.predict(0, 0, 0, 0, 0, 0.3, 1.0);
        }
        u.covariance(c);
        for (int i = 0; i < 9; i++) {
            assertEquals(before[i], c[i], 1e-18);
        }
    }

    @Test
    public void growsWithDistanceAndTurnOnly() {
        PoseUncertainty a = fresh();
        PoseUncertainty b = fresh();
        for (int i = 0; i < 100; i++) {
            a.predict(0.01, 0, 0, 0.02, 0, 0, 0); // 1 m straight
        }
        assertTrue(a.sigmaXM() > 0.01);
        assertEquals(0.015 * 0.015 * 1.0 + 0.0001, a.sigmaXM() * a.sigmaXM(), 1e-9); // along: k_along^2 per meter
        assertEquals(0.010 * 0.010 * 1.0 + 0.0001, a.sigmaYM() * a.sigmaYM(), 1e-4);
        for (int i = 0; i < 100; i++) {
            b.predict(0, 0, 0.01 * Math.PI, 0.02, 0, 0, 0); // half a turn in place
        }
        assertEquals(0.01, b.sigmaXM(), 1e-12);
        assertEquals(0.003 * 0.003 * Math.PI + (0.5 * DEG) * (0.5 * DEG), b.sigmaHeadingRad() * b.sigmaHeadingRad(),
                1e-12);
    }

    @Test
    public void theTransitionMatchesANumericJacobian() {
        // P = diag(0, 0, s^2) with no noise: P' = F P F^T, so P'_xh = F_x,theta s^2 and P'_yh = F_y,theta s^2
        PoseUncertainty u = new PoseUncertainty(new Kalman3());
        u.setNoise(0, 0, 0, 0, 0, 0);
        u.setFloors(0, 0);
        double s2 = 1e-4;
        u.set(new double[] {0, 0, 0, 0, 0, 0, 0, 0, s2});
        double dx = 0.03;
        double dy = -0.01;
        double offH = 0.7;
        u.predict(dx, dy, 0.02, 0.02, 0, offH, 1.2);
        u.covariance(c);
        // the motion model: p' = p + Rz(theta - theta_odo) d, so d p' / d theta at theta - theta_odo = offH
        double e = 1e-7;
        double fx = ((Math.cos(offH + e) * dx - Math.sin(offH + e) * dy) - (Math.cos(offH - e) * dx
                - Math.sin(offH - e) * dy)) / (2 * e);
        double fy = ((Math.sin(offH + e) * dx + Math.cos(offH + e) * dy) - (Math.sin(offH - e) * dx
                + Math.cos(offH - e) * dy)) / (2 * e);
        assertEquals(fx * s2, c[2], 1e-12);
        assertEquals(fy * s2, c[5], 1e-12);
        assertEquals(s2, c[8], 1e-18);
    }

    @Test
    public void floorsHold() {
        PoseUncertainty u = fresh();
        for (int i = 0; i < 50; i++) {
            u.tagAccepted(1e-8, 1e-8, 1e-10);
        }
        assertEquals(0.005, u.sigmaXM(), 1e-9);
        assertEquals(0.005, u.sigmaYM(), 1e-9);
        assertEquals(0.05 * DEG, u.sigmaHeadingRad(), 1e-9);
    }

    @Test
    public void theStartCovarianceIsInWallAxes() {
        PoseUncertainty u = fresh();
        // touching a wall whose normal is +y: 3 mm across it, 25 mm along it
        u.reset(0.003, 0.025, 1.5 * DEG, Math.PI / 2);
        assertEquals(0.025, u.sigmaXM(), 1e-9);
        assertEquals(0.005, u.sigmaYM(), 1e-9); // 3 mm, floored at 5 mm
        assertEquals(0.025 * 0.025, u.varianceAlong(1, 0), 1e-12);
        assertEquals(1.5 * DEG, u.sigmaHeadingRad(), 1e-12);
    }

    /** Positions never turn the heading, so they must not make it look surer, however the two are correlated. */
    @Test
    public void aPositionFixNeverLowersTheHeadingVariance() {
        PoseUncertainty u = new PoseUncertainty(new Kalman3());
        u.setNoise(0, 0, 0, 0, 0, 0);
        u.setFloors(0.005, 0.05 * DEG);
        u.resetDiagonal(0.02, 0.02, 3 * DEG);
        for (int i = 0; i < 40; i++) {
            u.predict(0.05, 0.02, 0.0, 0.02, 0, 0.0, 0.0);
            u.tagAccepted(0.02 * 0.02, 0.02 * 0.02, Double.POSITIVE_INFINITY);
            assertEquals("fix " + i, 3 * DEG, u.sigmaHeadingRad(), 1e-9);
        }
        // and the position stays as unsure as that heading makes it between fixes
        assertTrue(u.sigmaPosMaxM() > 0.005);
        u.tagAccepted(0.02 * 0.02, 0.02 * 0.02, DEG * DEG);
        assertTrue("its own heading does", u.sigmaHeadingRad() < DEG);
    }

    @Test
    public void aTagAcceptShrinksAndAResetJumpInflates() {
        PoseUncertainty u = fresh();
        u.resetDiagonal(0.1, 0.1, 5 * DEG);
        u.tagAccepted(0.015 * 0.015, 0.015 * 0.015, Double.POSITIVE_INFINITY);
        assertTrue(u.sigmaXM() < 0.016);
        assertEquals(5 * DEG, u.sigmaHeadingRad(), 1e-12); // XY mode: heading untouched
        u.inflate(0.05, 0.05, 3 * DEG);
        assertTrue(u.sigmaXM() > 0.05);
        assertTrue(u.sigmaPosMaxM() >= u.sigmaXM());
    }
}
