package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/** How often a ball at rest at the gate reads clear, and how often the purge's back turn misses it too. */
public class HoleOnBeamTest {
    private static final int N = 40000;
    private static final double LOOP_S = 0.02;
    /** The back turn: 0.06 s at the 3 V limit. */
    private static final double BACK_MPS = QbConfig.Indexer.BALL_SPEED_MPS * 3.0 / 12.0;
    private static final double BACK_S = 0.06;

    @Test
    public void theBackTurnFindsNearlyEveryBallThatRestsWithAHoleOnTheBeam() {
        for (int piece : new int[] {Ball.POLLEN, Ball.NECTAR}) {
            int clear = 0;
            int missed = 0;
            for (int i = 0; i < N; i++) {
                Ball b = new Ball(i);
                b.piece = piece;
                BallHoles.turn(b, 1000003L * i);
                double home = IndexerPath.p1(b.radius());
                if (blocked(b, home)) {
                    continue;
                }
                clear++;
                boolean seen = false;
                for (double t = (i % 20) / 20.0 * LOOP_S; t < BACK_S; t += LOOP_S) {
                    seen |= blocked(b, home - BACK_MPS * t);
                }
                missed += seen ? 0 : 1;
            }
            System.out.printf("piece %d: clear at rest %.2f%%, missed by the back turn %.2f%% of those%n", piece,
                    100.0 * clear / N, 100.0 * missed / clear);
            assertTrue("some balls rest with a hole on the beam", clear > 0);
            assertTrue("the back turn must see it: " + missed + " of " + clear, missed < 0.05 * clear);
        }
    }

    private static boolean blocked(Ball b, double s) {
        b.s = s;
        return BallHoles.blocks(b, IndexerPath.S2_S - s);
    }
}
