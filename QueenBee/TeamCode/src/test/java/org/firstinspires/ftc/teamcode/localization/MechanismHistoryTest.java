package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** LOCALIZATION.md 8.3: the turret and lift ring (interpolation, validity, the reversal stamp, window maxima). */
public class MechanismHistoryTest {
    private static final long MS = 1_000_000L;

    @Test
    public void interpolatesAndKeepsValidity() {
        MechanismHistory h = new MechanismHistory();
        MechanismHistory.MechSample s = new MechanismHistory.MechSample();
        assertFalse(h.sample(0, s));
        h.push(0, 0.0, 0.0, true, true);
        h.push(20 * MS, 0.2, 0.1, true, false);
        assertTrue(h.sample(10 * MS, s));
        assertEquals(0.1, s.turretRad, 1e-12);
        assertEquals(0.05, s.liftM, 1e-12);
        assertTrue(s.turretValid);
        assertFalse(s.liftValid); // an invalid end makes the interpolated sample invalid
        assertEquals(0.1, h.turretAtRad(10 * MS), 1e-12);
        assertEquals(10.0, h.turretRateRadPerS(), 1e-9);
    }

    @Test
    public void stampsAReversalAndFindsTheWindowMaximum() {
        MechanismHistory h = new MechanismHistory();
        double a = 0;
        for (int i = 0; i <= 10; i++) {
            a += 0.02; // +1 rad/s
            h.push(i * 20 * MS, a, 0, true, true);
        }
        assertEquals(Long.MIN_VALUE, h.lastReversalNs());
        for (int i = 11; i <= 20; i++) {
            a -= i == 15 ? 0.1 : 0.02; // reversed, with one 5 rad/s segment
            h.push(i * 20 * MS, a, 0, true, true);
        }
        assertEquals(200 * MS, h.lastReversalNs());
        assertEquals(5.0, h.maxTurretRateRadPerS(200 * MS, 400 * MS), 1e-9);
        assertEquals(1.0, h.maxTurretRateRadPerS(0, 200 * MS), 1e-9);
    }
}
