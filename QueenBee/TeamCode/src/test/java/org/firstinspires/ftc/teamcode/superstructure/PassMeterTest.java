package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.junit.Test;

/** PassMeter (M5-PLAN.md 1.1 SUPER row): two touching balls make one long S1 pass, which counts 2 (PORT-MAP.md 4). */
public class PassMeterTest {
    @Test
    public void aSingleBallPassIsOne() {
        PassMeter p = new PassMeter();
        p.onStart(100.0);
        assertTrue(p.open());
        assertFalse(p.onEnd(100.0 + p.passLenPollenTicks, BallType.POLLEN));
        assertFalse(p.open());
        assertEquals(p.passLenPollenTicks, p.lastLength(), 1e-9);
    }

    @Test
    public void twoTouchingBallsAreTwo() {
        PassMeter p = new PassMeter();
        p.onStart(0.0);
        assertTrue(p.onEnd(2.0 * p.passLenPollenTicks, BallType.POLLEN));
    }

    @Test
    public void nectarUsesItsOwnLongerLength() {
        PassMeter p = new PassMeter();
        double len = p.doublePassFactor * p.passLenPollenTicks + 1.0;
        assertTrue("past the pollen double length", len > p.doublePassFactor * p.passLenPollenTicks);
        p.onStart(0.0);
        assertEquals(len > p.doublePassFactor * p.passLenNectarTicks, p.onEnd(len, BallType.OWN_NECTAR));
        assertEquals(p.passLenNectarTicks, p.singleLength(BallType.OPPONENT_NECTAR), 0.0);
        assertEquals(p.passLenPollenTicks, p.singleLength(BallType.UNKNOWN), 0.0);
    }

    @Test
    public void theRollerTurningBackwardStillMeasuresTheLength() {
        PassMeter p = new PassMeter();
        p.onStart(500.0);
        assertEquals(40.0, p.travel(460.0), 1e-9);
        assertTrue(p.onEnd(500.0 - 3.0 * p.passLenPollenTicks, BallType.POLLEN));
    }

    @Test
    public void noEncoderNeverCountsTwo() {
        PassMeter p = new PassMeter();
        p.onStart(Double.NaN);
        assertFalse("a NaN start opens nothing", p.open());
        assertFalse(p.onEnd(1000.0, BallType.POLLEN));
        p.onStart(0.0);
        assertFalse(p.onEnd(Double.NaN, BallType.POLLEN));
        assertTrue(Double.isNaN(p.lastLength()));
    }

    @Test
    public void anEndWithoutAStartIsIgnoredAndResetCloses() {
        PassMeter p = new PassMeter();
        assertFalse(p.onEnd(1000.0, BallType.POLLEN));
        p.onStart(0.0);
        p.reset();
        assertFalse(p.open());
        assertTrue(Double.isNaN(p.travel(5.0)));
    }
}
