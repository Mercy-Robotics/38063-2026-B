package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** PORT-MAP.md 6.1 known answers: radial deadband, rescale, square; turn sign x squared x 0.9. */
public class StickShapingTest {
    private static final double EPS = 1e-9;

    private static TeleOpDriveMixer mix(double f, double l, double t) {
        TeleOpDriveMixer m = new TeleOpDriveMixer(null);
        m.mix(f, l, t, false, false, 0.0, 0.0, 1.0);
        return m;
    }

    @Test
    public void aSmallPushGivesNothing() {
        TeleOpDriveMixer m = mix(0.04, 0.0, 0.0);
        assertEquals(0.0, m.forward(), EPS);
        assertEquals(0.0, m.left(), EPS);
        // radial: 0.035 on each axis is a 0.0495 push, still inside
        m = mix(0.035, 0.035, 0.0);
        assertEquals(0.0, Math.hypot(m.forward(), m.left()), EPS);
    }

    @Test
    public void aFullDiagonalHasMagnitudeOne() {
        double d = Math.sqrt(0.5);
        TeleOpDriveMixer m = mix(d, d, 0.0);
        assertEquals(1.0, Math.hypot(m.forward(), m.left()), 1e-9);
        assertEquals(m.forward(), m.left(), EPS);
        // a corner of the stick square (1, 1) clamps to magnitude 1, not 1.41
        m = mix(1.0, 1.0, 0.0);
        assertEquals(1.0, Math.hypot(m.forward(), m.left()), 1e-9);
    }

    @Test
    public void rescaledThenSquared() {
        double r = (0.5 - TeleOpDriveMixer.DEADBAND) / (1.0 - TeleOpDriveMixer.DEADBAND);
        assertEquals(r * r, mix(0.5, 0, 0).forward(), EPS);
        assertEquals(-r * r, mix(-0.5, 0, 0).forward(), EPS);
        assertEquals(1.0, mix(1.0, 0, 0).forward(), EPS);
    }

    @Test
    public void turnIsSignSquaredTimesScale() {
        assertEquals(0.9, mix(0, 0, 1.0).turn(), EPS);
        assertEquals(-0.25 * 0.9, mix(0, 0, -0.5).turn(), EPS);
        assertEquals(0.0, mix(0, 0, Double.NaN).turn(), EPS);
    }

    @Test
    public void nanSticksGiveZero() {
        TeleOpDriveMixer m = mix(Double.NaN, Double.POSITIVE_INFINITY, 0);
        assertEquals(0.0, m.forward(), EPS);
        assertEquals(0.0, m.left(), EPS);
    }
}
