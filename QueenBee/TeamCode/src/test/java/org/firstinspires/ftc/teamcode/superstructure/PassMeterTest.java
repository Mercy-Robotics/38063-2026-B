package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.junit.Test;

public class PassMeterTest {
    @Test
    public void aSingleBallPassIsOne() {
        PassMeter p = new PassMeter();
        p.onStart(100.0);
        assertTrue(p.open());
        assertEquals(1, p.onEnd(100.0 + p.passLenPollenTicks, BallType.POLLEN));
        assertFalse(p.open());
    }

    @Test
    public void touchingBallsAreCountedByTheLength() {
        PassMeter p = new PassMeter();
        p.onStart(0.0);
        assertEquals(2, p.onEnd(2.0 * p.passLenPollenTicks, BallType.POLLEN));
        p.onStart(0.0);
        assertEquals(3, p.onEnd(2.8 * p.passLenPollenTicks, BallType.POLLEN));
        p.onStart(0.0);
        assertEquals("a short pass is still a ball", 1, p.onEnd(2.0, BallType.POLLEN));
    }

    @Test
    public void nectarUsesItsOwnLongerLength() {
        PassMeter p = new PassMeter();
        double len = 1.5 * p.passLenPollenTicks + 1.0;
        p.onStart(0.0);
        assertEquals(1, p.onEnd(len, BallType.OWN_NECTAR));
        p.onStart(0.0);
        assertEquals(2, p.onEnd(len, BallType.POLLEN));
        assertEquals(p.passLenNectarTicks, p.singleLength(BallType.OPPONENT_NECTAR), 0.0);
        assertEquals(p.passLenPollenTicks, p.singleLength(BallType.UNKNOWN), 0.0);
    }

    @Test
    public void theRollerTurningBackwardStillMeasuresTheLength() {
        PassMeter p = new PassMeter();
        p.onStart(500.0);
        assertEquals(3, p.onEnd(500.0 - 3.0 * p.passLenPollenTicks, BallType.POLLEN));
    }

    @Test
    public void noEncoderNeverCountsTwo() {
        PassMeter p = new PassMeter();
        p.onStart(Double.NaN);
        assertFalse("a NaN start opens nothing", p.open());
        assertEquals(1, p.onEnd(1000.0, BallType.POLLEN));
        p.onStart(0.0);
        assertEquals(1, p.onEnd(Double.NaN, BallType.POLLEN));
    }

    @Test
    public void anEndWithoutAStartIsIgnoredAndResetCloses() {
        PassMeter p = new PassMeter();
        assertEquals(1, p.onEnd(1000.0, BallType.POLLEN));
        p.onStart(0.0);
        p.reset();
        assertFalse(p.open());
    }
}
