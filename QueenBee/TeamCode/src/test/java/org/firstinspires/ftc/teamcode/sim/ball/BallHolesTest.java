package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.Alliance;

import org.junit.Test;

/** The break-beam and S1 through a hollow ball's holes, against a ray trace of the maker's models. */
public class BallHolesTest {
    private static Ball ball(int piece, int k) {
        Ball b = new Ball(k);
        b.set(piece, Alliance.RED, Ball.Where.NONE, 0.0, 0.0);
        BallHoles.turn(b, 1_000L * k);
        return b;
    }

    /** At the gate the beam misses the center by 17.4 mm (POLLEN) and 7 mm (NECTAR): the trace has 6% and 9% shine through. */
    @Test
    public void aRestingBallSometimesLetsTheBeamThrough() {
        double[] off = {0.0174, 0.007};
        double[] share = {0.055, 0.085};
        for (int piece = 0; piece < 2; piece++) {
            int open = 0;
            for (int k = 0; k < 20000; k++) {
                open += BallHoles.blocks(ball(piece, k), off[piece]) ? 0 : 1;
            }
            assertEquals("piece " + piece, share[piece], open / 20000.0, 0.02);
        }
    }

    @Test
    public void theBeamIsClearBesideTheBall() {
        Ball b = ball(Ball.POLLEN, 1);
        assertFalse(BallHoles.blocks(b, b.radius() + 0.003));
        assertTrue("its solid rim", BallHoles.blocks(b, b.radius() - 0.0035));
    }

    /** S1 looks straight at the ball: the near wall, or the far one through a hole. */
    @Test
    public void s1SeesTheNearWallOrTheFarOne() {
        int far = 0;
        for (int k = 0; k < 5000; k++) {
            Ball b = ball(Ball.NECTAR, k);
            double d = BallHoles.range(b, 0.0, 0.0545, 0.0, 0.0, -1.0, 0.0);
            if (d > 0.0545 - b.radius() + 1e-9) {
                far++;
                assertTrue(d > 0.095);
            }
        }
        assertEquals("26 holes, a fifth of the skin", 0.20, far / 5000.0, 0.03);
    }
}
