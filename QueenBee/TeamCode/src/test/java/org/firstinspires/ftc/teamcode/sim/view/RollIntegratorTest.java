package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/**
 * {@code RollIntegratorTest} (SIM-3D-DESIGN 10.2): a floor ball's orientation advances by distance / radius about
 * {@code z x v}: rolling pi r along +x is a half turn about +y (the top goes forward); a full turn comes back (q = -1);
 * a carried ball keeps its orientation; a reset slot starts at identity.
 */
public class RollIntegratorTest {
    private static final double EPS = 1e-9;

    @Test
    public void rollingAlongXTurnsAboutY() {
        RollIntegrator r = new RollIntegrator(2);
        double rad = 0.05;
        r.roll(0, 1.0, 1.0, rad);
        int steps = 50;
        for (int i = 1; i <= steps; i++) {
            r.roll(0, 1.0 + StrictMath.PI * rad * i / steps, 1.0, rad);
        }
        assertEquals(0.0, r.w(0), EPS);
        assertEquals(0.0, r.x(0), EPS);
        assertEquals(1.0, Math.abs(r.y(0)), EPS);
        assertEquals(0.0, r.z(0), EPS);
        // the top of the ball (+z) went forward and down to -z: a half turn about +y
        double[] top = AScopeFrameTest.rotate(new double[]{r.w(0), r.x(0), r.y(0), r.z(0)}, new double[]{0, 0, 1});
        assertEquals(-1.0, top[2], EPS);
        // a quarter turn shows the direction: the top points +x
        RollIntegrator q = new RollIntegrator(1);
        q.roll(0, 0.0, 0.0, rad);
        q.roll(0, 0.5 * StrictMath.PI * rad, 0.0, rad);
        top = AScopeFrameTest.rotate(new double[]{q.w(0), q.x(0), q.y(0), q.z(0)}, new double[]{0, 0, 1});
        assertEquals(1.0, top[0], EPS);
        for (int i = 1; i <= steps; i++) {
            r.roll(0, 1.0 + StrictMath.PI * rad + StrictMath.PI * rad * i / steps, 1.0, rad);
        }
        assertEquals(1.0, Math.abs(r.w(0)), EPS);
    }

    @Test
    public void rollingAlongYTurnsAboutMinusX() {
        RollIntegrator r = new RollIntegrator(1);
        double rad = 0.04;
        r.roll(0, 0.0, 0.0, rad);
        r.roll(0, 0.0, 0.5 * StrictMath.PI * rad, rad);
        double[] top = AScopeFrameTest.rotate(new double[]{r.w(0), r.x(0), r.y(0), r.z(0)}, new double[]{0, 0, 1});
        assertEquals(1.0, top[1], EPS);
        assertEquals(-StrictMath.sqrt(0.5), r.x(0), EPS);
    }

    @Test
    public void carriedBallsKeepTheirOrientationAndResetStartsFresh() {
        RollIntegrator r = new RollIntegrator(1);
        r.roll(0, 0.0, 0.0, 0.05);
        r.roll(0, 0.1, 0.0, 0.05);
        double w = r.w(0);
        r.carry(0, 2.0, 2.0);
        r.roll(0, 2.0, 2.0, 0.05); // no move since the carry: no turn
        assertEquals(w, r.w(0), 0.0);
        r.reset(0);
        assertEquals(1.0, r.w(0), 0.0);
        r.roll(0, 5.0, 5.0, 0.05); // the first position after a reset sets the reference only
        assertEquals(1.0, r.w(0), 0.0);
    }
}
