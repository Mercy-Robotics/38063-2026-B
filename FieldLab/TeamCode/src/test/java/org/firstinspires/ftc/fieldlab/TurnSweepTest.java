package org.firstinspires.ftc.fieldlab;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * FL-09 part d's sweep (M2 review M3 and M4): it stays inside the camera's view, a failed IMU read or a bad probe gain
 * halts instead of turning one way, and a step that never reaches its rate says so.
 */
public class TurnSweepTest {
    private static final double GAIN = 400.0; // deg/s per unit power, synthetic

    @Test
    public void theSweepStaysInsideTheView() {
        assertTrue(TurnSweep.SWEEP_DEG < TurnSweep.IN_VIEW_DEG);
        TurnSweep s = new TurnSweep();
        assertTrue(s.power(0.0, 0.0, 60.0, GAIN) > 0.0);
        assertTrue("past the edge it turns back", s.power(TurnSweep.SWEEP_DEG + 0.1, 60.0, 60.0, GAIN) < 0.0);
        assertEquals(-1.0, s.direction(), 0.0);
        assertTrue("inside the edge it keeps the direction", s.power(0.0, -60.0, 60.0, GAIN) < 0.0);
        assertTrue(s.power(-TurnSweep.SWEEP_DEG - 0.1, -60.0, 60.0, GAIN) > 0.0);
        assertEquals(1.0, s.direction(), 0.0);
    }

    @Test
    public void aFailedImuReadHalts() {
        TurnSweep s = new TurnSweep();
        assertTrue(Double.isNaN(s.power(Double.NaN, 30.0, 30.0, GAIN)));
        assertTrue(Double.isNaN(s.power(5.0, Double.NaN, 30.0, GAIN)));
        assertTrue(Double.isNaN(s.power(5.0, 30.0, 30.0, Double.NaN)));
        assertTrue(Double.isNaN(s.power(5.0, 30.0, 30.0, 0.0)));
        assertTrue(Double.isNaN(s.power(Double.POSITIVE_INFINITY, 30.0, 30.0, GAIN)));
        // NaN through the guard's clamp is zero power, never a turn.
        FieldLabGuard g = new FieldLabGuard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, 0, null);
        g.update(0, 0);
        g.begin(1);
        assertEquals(0.0, g.clamp(s.power(Double.NaN, 0.0, 30.0, GAIN)), 0.0);
    }

    @Test
    public void theProbeRejectsNoTurnAndNoHeading() {
        assertNull(TurnSweep.probeProblem(40.0, 0.15));
        assertNull(TurnSweep.probeProblem(-40.0, 0.15));
        assertNotNull(TurnSweep.probeProblem(1.0, 0.15));
        assertNotNull("a NaN IMU heading is not a gain", TurnSweep.probeProblem(Double.NaN, 0.15));
        assertNotNull(TurnSweep.probeProblem(Double.NEGATIVE_INFINITY, 0.15));
    }

    @Test
    public void aStepKnowsWhetherItReachedItsRate() {
        TurnSweep s = new TurnSweep();
        s.newRate();
        s.power(0.0, 100.0, 180.0, GAIN);
        assertFalse(s.reached(180.0, 0.10));
        s.power(0.0, -165.0, 180.0, GAIN);
        assertTrue(s.reached(180.0, 0.10));
        assertEquals(165.0, s.bestDps(), 0.0);
        s.newRate();
        assertEquals(0.0, s.bestDps(), 0.0);
    }
}
