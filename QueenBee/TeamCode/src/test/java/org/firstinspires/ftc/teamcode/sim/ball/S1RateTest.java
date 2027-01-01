package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;

import org.junit.Test;

import java.util.SplittableRandom;

/** The reason for the fast rate: a ball at the intake's 2.9 m/s, read by a 15 ms loop. */
public class S1RateTest {
    /** Share of balls that any loop sees, over random chip phase and loop phase. The window is the ball's diameter. */
    private static double seen(double periodS, double loopS, double diameterM, int piece) {
        SplittableRandom r = new SplittableRandom(3);
        int n = 2000;
        int seen = 0;
        for (int i = 0; i < n; i++) {
            IndexerPath p = new IndexerPath();
            Ball b = new Ball(0);
            b.set(piece, Alliance.BLUE, Ball.Where.NONE, 0.0, 0.0);
            p.enter(b, 0.0, 0L);
            b.s1EnterNs = (long) ((1.0 + 0.1 * r.nextDouble()) * 1e9);
            b.s1ExitNs = b.s1EnterNs + (long) (diameterM / 2.9 * 1e9);
            S1Model s1 = new S1Model(r.nextLong());
            s1.proximityPeriodS = periodS;
            for (double t = 0.9 + loopS * r.nextDouble(); t < 1.4; t += loopS) {
                s1.read(p, (long) (t * 1e9));
                if (s1.distMm < S1Model.EMPTY_MIN_MM) {
                    seen++;
                    break;
                }
            }
        }
        return (double) seen / n;
    }

    @Test
    public void atTheSdksRateMostFastBallsPassUnseenAndAtTheFastRateNone() {
        double pollen = FieldConfig.PIECE_POLLEN_DIAMETER_M;
        double nectar = FieldConfig.PIECE_NECTAR_DIAMETER_M;
        assertTrue(seen(0.1, 0.015, pollen, Ball.POLLEN) < 0.3);
        assertTrue(seen(0.1, 0.015, nectar, Ball.NECTAR) < 0.4);
        assertEquals(1.0, seen(0.00625, 0.015, pollen, Ball.POLLEN), 0.0);
        assertEquals(1.0, seen(0.00625, 0.015, nectar, Ball.NECTAR), 0.0);
    }

    /** What a slow loop still costs; step 17b of docs/ROBOT-TESTS.md quotes these. */
    @Test
    public void aSlowLoopMissesSomeFastPollen() {
        double pollen = FieldConfig.PIECE_POLLEN_DIAMETER_M;
        assertEquals(0.995, seen(0.00625, 0.020, pollen, Ball.POLLEN), 0.005);
        assertEquals(0.88, seen(0.00625, 0.028, pollen, Ball.POLLEN), 0.02);
        assertEquals(0.59, seen(0.00625, 0.040, pollen, Ball.POLLEN), 0.03);
    }
}
