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

    /** A row of touching balls at a steady speed past S1's 30 mm window, sampled every loop, from every phase. */
    @Test
    public void rowsOfTouchingBallsAreNeverCountedLow() {
        StringBuilder bad = new StringBuilder();
        int high = 0;
        int all = 0;
        for (double d : new double[] {FieldConfig.PIECE_POLLEN_DIAMETER_M, FieldConfig.PIECE_NECTAR_DIAMETER_M}) {
            BallType type = d == FieldConfig.PIECE_POLLEN_DIAMETER_M ? BallType.POLLEN : BallType.OWN_NECTAR;
            for (double mps : new double[] {0.3, 0.7, 1.0, 1.2, 1.4}) {
                for (int n = 1; n <= 4; n++) {
                    for (int phase = 0; phase < 10; phase++) {
                        int got = countRow(n, d, type, mps, 0.02, phase / 10.0);
                        all++;
                        high += got > n ? 1 : 0;
                        if (got < n) {
                            bad.append(type).append(' ').append(mps).append(" m/s ").append(n).append(" -> ").append(got).append('\n');
                        }
                    }
                }
            }
        }
        assertEquals("counted low", "", bad.toString());
        assertTrue("counted high " + high + " of " + all, high <= all / 10);
    }

    private static int countRow(int n, double d, BallType type, double mps, double loopS, double phase) {
        PassMeter p = new PassMeter();
        int count = 0;
        boolean was = false;
        for (double x = -0.1 + phase * mps * loopS; x < 0.1 + n * d; x += mps * loopS) {
            boolean now = false;
            for (int i = 0; i < n; i++) {
                now |= Math.abs(x - i * d) <= 0.015;
            }
            double lane = x * p.ticksPerM;
            double roller = x * p.intakeTicksPerM;
            if (now && !was && !p.resume(lane, roller)) {
                p.onStart(lane, roller);
            } else if (!now && was) {
                count += p.onEnd(lane, roller, type);
            }
            if (now) {
                p.seen(lane, roller);
            }
            was = now;
        }
        return count;
    }
}
