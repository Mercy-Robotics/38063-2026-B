package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.junit.Test;

public class PassMeterTest {
    @Test
    public void aSingleBallPassIsOne() {
        PassMeter p = new PassMeter();
        p.onStart(100.0, Double.NaN);
        assertTrue(p.open());
        assertEquals(1, p.onEnd(100.0 + p.passLenPollenTicks, Double.NaN, BallType.POLLEN));
        assertFalse(p.open());
    }

    @Test
    public void touchingBallsAreCountedByTheLength() {
        PassMeter p = new PassMeter();
        p.onStart(0.0, Double.NaN);
        assertEquals(2, p.onEnd(2.0 * p.passLenPollenTicks, Double.NaN, BallType.POLLEN));
        p.onStart(0.0, Double.NaN);
        assertEquals(3, p.onEnd(2.8 * p.passLenPollenTicks, Double.NaN, BallType.POLLEN));
        p.onStart(0.0, Double.NaN);
        assertEquals("a short pass is still a ball", 1, p.onEnd(2.0, Double.NaN, BallType.POLLEN));
    }

    @Test
    public void nectarUsesItsOwnLongerLength() {
        PassMeter p = new PassMeter();
        double len = p.passLenPollenTicks + 0.6 * FieldConfig.PIECE_POLLEN_DIAMETER_M * p.ticksPerM;
        p.onStart(0.0, Double.NaN);
        assertEquals(1, p.onEnd(len, Double.NaN, BallType.OWN_NECTAR));
        p.onStart(0.0, Double.NaN);
        assertEquals(2, p.onEnd(len, Double.NaN, BallType.POLLEN));
        assertEquals(p.passLenNectarTicks, p.singleLength(BallType.OPPONENT_NECTAR), 0.0);
        assertEquals(p.passLenPollenTicks, p.singleLength(BallType.UNKNOWN), 0.0);
    }

    @Test
    public void aLaneSlippingUnderAHeldBallAddsNone() {
        PassMeter p = new PassMeter();
        p.onStart(0.0, 0.0);
        assertEquals(1, p.count(2000.0, p.passLenIntakeTicks, BallType.POLLEN));
    }

    @Test
    public void aHoleDoesNotSplitABallAndANewBallIsNotJoined() {
        PassMeter p = new PassMeter();
        double lane = FieldConfig.PIECE_POLLEN_DIAMETER_M * p.ticksPerM;
        double intake = FieldConfig.PIECE_POLLEN_DIAMETER_M * p.intakeTicksPerM;
        p.onStart(0.0, 0.0);
        p.seen(0.2 * lane, 0.2 * intake);
        p.onEnd(0.3 * lane, 0.3 * intake, BallType.POLLEN);
        assertTrue("seen again past a hole", p.resume(0.6 * lane, 0.6 * intake));
        p.seen(0.7 * lane, 0.7 * intake);
        p.onEnd(0.9 * lane, 0.9 * intake, BallType.POLLEN);
        assertFalse("the next ball", p.resume(1.3 * lane, 1.3 * intake));
        p.reset();
        assertFalse("nothing after a reset", p.resume(0.0, 0.0));
    }

    @Test
    public void theRollerTurningBackwardStillMeasuresTheLength() {
        PassMeter p = new PassMeter();
        p.onStart(500.0, Double.NaN);
        assertEquals(3, p.onEnd(500.0 - 3.0 * p.passLenPollenTicks, Double.NaN, BallType.POLLEN));
    }

    @Test
    public void noEncoderNeverCountsTwo() {
        PassMeter p = new PassMeter();
        p.onStart(Double.NaN, Double.NaN);
        assertFalse("a NaN start opens nothing", p.open());
        assertEquals(1, p.onEnd(1000.0, Double.NaN, BallType.POLLEN));
        p.onStart(0.0, Double.NaN);
        assertEquals(1, p.onEnd(Double.NaN, Double.NaN, BallType.POLLEN));
    }

    @Test
    public void anEndWithoutAStartIsIgnoredAndResetCloses() {
        PassMeter p = new PassMeter();
        assertEquals(1, p.onEnd(1000.0, Double.NaN, BallType.POLLEN));
        p.onStart(0.0, Double.NaN);
        p.reset();
        assertFalse(p.open());
    }
}
