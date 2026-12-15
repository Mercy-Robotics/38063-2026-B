package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;
import org.junit.Test;

/**
 * {@code HiveTipStateTest} (SIM-3D-DESIGN 10.3): {@code tipStateAt} is exactly +1 or -1 when settled (+1 when
 * {@code audUpAt} is true), moves monotonically between them within {@code SWING_S}, stays within the wobble bound
 * while it settles and never passes a stop, and the CELL contents read per side.
 */
public class HiveTipStateTest {
    private static final long S = 1_000_000_000L;

    @Test
    public void settledStatesAreTheStops() {
        HivePlant h = new HivePlant(true, false);
        assertEquals(1.0, h.tipStateAt(Hives.RED, 0L), 0.0);
        assertEquals(-1.0, h.tipStateAt(Hives.BLUE, 0L), 0.0);
        assertTrue(h.audUpAt(Hives.RED, 0L));
        assertTrue(!h.audUpAt(Hives.BLUE, 0L));
    }

    @Test
    public void aTipSwingsMonotonicallyThenBouncesInsideTheStop() {
        HivePlant h = new HivePlant(true, true);
        long t0 = 2 * S;
        h.tip(Hives.RED, t0);
        assertEquals(1.0, h.tipStateAt(Hives.RED, t0 - 1), 0.0);
        long swing = (long) (HivePlant.SWING_S * 1e9);
        double prev = 1.0;
        for (int i = 0; i <= 60; i++) {
            long t = t0 + swing * i / 60;
            double s = h.tipStateAt(Hives.RED, t);
            assertTrue("monotonic at " + i, s <= prev + 1e-15);
            assertTrue(s >= -1.0 && s <= 1.0);
            prev = s;
        }
        assertEquals(-1.0, h.tipStateAt(Hives.RED, t0 + swing), 1e-12);
        double bound = StrictMath.toRadians(HivePlant.WOBBLE_DEG) / Hives.HALF_SWING_RAD;
        double most = 0.0;
        long settle = (long) (HivePlant.SETTLE_S * 1e9);
        for (int i = 0; i <= 300; i++) {
            long t = t0 + swing + settle * i / 300;
            double s = h.tipStateAt(Hives.RED, t);
            assertTrue("never past the stop", s >= -1.0);
            assertTrue("within the wobble bound", s + 1.0 <= bound + 1e-12);
            most = Math.max(most, s + 1.0);
            assertEquals(!h.audUpAt(Hives.RED, t) ? -1.0 : 1.0, Math.signum(s), 0.0);
        }
        assertTrue("it bounces", most > 0.1 * bound);
        assertEquals(-1.0, h.tipStateAt(Hives.RED, t0 + swing + settle), 0.0);
        assertEquals(-1.0, h.tipStateAt(Hives.RED, t0 + 10 * S), 0.0);
        assertTrue(!h.audUpAt(Hives.RED, t0 + 10 * S));
        // a second TIP comes back to +1; the blue HIVE never moved
        h.tip(Hives.RED, 20 * S);
        assertEquals(1.0, h.tipStateAt(Hives.RED, 30 * S), 0.0);
        assertEquals(1.0, h.tipStateAt(Hives.BLUE, 30 * S), 0.0);
    }

    @Test
    public void cellContentsReadPerSide() {
        HivePlant h = new HivePlant(true, false);
        int[] c = new int[3];
        h.cellContents(Hives.RED, true, 0L, c);
        assertEquals(0, c[0]);
        assertEquals(HivePlant.START_NECTAR, c[1]);
        assertEquals(0, c[2]);
        h.cellContents(Hives.RED, false, 0L, c);
        assertEquals(0, c[0] + c[1] + c[2]);
        h.cellContents(Hives.BLUE, false, 0L, c);
        assertEquals(HivePlant.START_NECTAR, c[2]);
        h.addToUpCell(Hives.RED, Ball.POLLEN, Alliance.RED, S, null);
        h.cellContents(Hives.RED, true, S, c);
        assertEquals(1, c[0]);
        assertEquals(h.upCellCount(Hives.RED, S), c[0] + c[1] + c[2]);
    }

    @Test
    public void aForcedTipThroughTheWorldMovesOnlyThatHive() {
        SimWorld w = new SimWorld(new SimWorld.Options().seed(4L));
        w.forceTip(Hives.BLUE, S / 2);
        w.advanceToNs(3 * S);
        // the match start: red AUD UP (+1), blue REAR UP (-1); the forced TIP takes blue to AUD UP
        assertEquals(1.0, w.hives().tipStateAt(Hives.BLUE, w.nowNs()), 1e-9);
        assertEquals(1.0, w.hives().tipStateAt(Hives.RED, w.nowNs()), 0.0);
    }
}
