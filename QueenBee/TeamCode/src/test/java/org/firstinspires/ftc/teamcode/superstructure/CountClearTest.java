package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.sim.ball.IndexerPath;
import org.junit.Before;
import org.junit.Test;

/**
 * A count that is too high clears after gate turns that show no ball, and never while one shows: a fifth ball is a
 * G407.
 */
public class CountClearTest {
    private static final double DT = 0.02;
    private IndexMachine m;
    private SuperState s;
    private IndexMachine.In in;
    private double t;
    private double share;

    @Before
    public void setUp() {
        m = new IndexMachine();
        s = new SuperState();
        in = new IndexMachine.In();
        m.reset(s);
        t = 0.0;
        share = 1.0;
        in.rollerTicks = 0.0;
    }

    private void step() {
        in.tS = t;
        in.rollerTicks += share * m.indexerPower() * m.laneFreeTicksPerS * DT;
        m.update(in, s);
        in.s2Rising = false;
        in.s2Falling = false;
        in.dipShot = false;
        in.countEntry = -1;
        t += DT;
    }

    private void known(int n) {
        in.countEntry = n;
        step();
    }

    private void beam(boolean blocked) {
        in.s2Rising = blocked && !in.s2Blocked;
        in.s2Falling = !blocked && in.s2Blocked;
        in.s2Blocked = blocked;
    }

    private void waitForStaged() {
        for (int i = 0; i < 200 && !(s.countKnown && s.ballStaged); i++) {
            step();
        }
    }

    /** One gate turn once the fire gate would ask for it; the lane shows {@code turnShare} of its command in it. */
    private void turn(double turnShare) {
        waitForStaged();
        assertTrue("staged", s.ballStaged);
        in.feeding = true;
        share = turnShare;
        for (int i = 0; i < 20; i++) {
            step();
        }
        in.feeding = false;
        share = 1.0;
        step();
    }

    private void emptyTurns(int n) {
        for (int i = 0; i < n; i++) {
            turn(1.0);
        }
    }

    /** From here the lane is empty: exactly {@link IndexMachine#emptyTurns} turns clear the count. */
    private void assertClearsAfterAFullRunOfEmptyTurns() {
        int held = s.heldCount;
        assertTrue(held > 0);
        emptyTurns(m.emptyTurns - 1);
        assertEquals(held, s.heldCount);
        emptyTurns(1);
        assertEquals(0, s.heldCount);
        assertEquals(0, s.queue.size());
        assertTrue(s.countKnown);
        for (int i = 0; i < 300; i++) {
            step();
            assertFalse("no more turns on the empty lane", s.ballStaged);
        }
    }

    @Test
    public void emptyTurnsAlsoForgetTheUnreadBalls() throws Exception {
        known(3);
        java.lang.reflect.Field unread = IndexMachine.class.getDeclaredField("unread");
        unread.setAccessible(true);
        unread.setInt(m, 1);
        assertClearsAfterAFullRunOfEmptyTurns();
        assertEquals(0, m.hidden());
    }

    @Test
    public void aCountThatIsTooHighClears() {
        known(3);
        assertClearsAfterAFullRunOfEmptyTurns();
    }

    /** Every rest that shows nothing: the purge turns the lane back, the ball rolls, and the beam sees its wall. */
    @Test
    public void aRestingBallWithAHoleOnTheBeamIsNeverCleared() {
        for (int piece = 0; piece < 2; piece++) {
            double r = 0.5 * (piece == 0 ? FieldConfig.PIECE_POLLEN_DIAMETER_M : FieldConfig.PIECE_NECTAR_DIAMETER_M);
            double ds = IndexerPath.S2_S - IndexerPath.p1(r);
            int cases = 0;
            for (int turn = 0; turn < 400 && cases < 5; turn++) {
                double[] q = BeamHoles.turn(turn);
                double rest = Math.toRadians(turn % 360);
                if (BeamHoles.blocks(piece, r, q, rest, ds)) {
                    continue;
                }
                cases++;
                setUp();
                known(1);
                double back = 0.0; // m behind the finger
                for (int i = 0; i < 1000; i++) {
                    in.feeding = i % 100 >= 80;
                    // a turn that cannot take it: it stays where it is, and the lane slips under it
                    if (!in.feeding) {
                        back = Math.max(0.0, back - m.indexerPower() * QbConfig.Indexer.BALL_SPEED_MPS * DT);
                    }
                    beam(BeamHoles.blocks(piece, r, q, rest - back / r, ds + back));
                    step();
                    assertEquals("piece " + piece + " turn " + turn + " step " + i, 1, s.heldCount);
                }
            }
            assertEquals(5, cases);
        }
        // it leaves unseen but for one last sight: the empty lane then clears
        in.feeding = false;
        beam(true);
        step();
        beam(false);
        step();
        assertClearsAfterAFullRunOfEmptyTurns();
    }

    @Test
    public void aLaneWedgedInTheTurnsNeverClears() {
        for (double crawl : new double[] {0.0, 0.1}) {
            setUp();
            known(2);
            for (int i = 0; i < 12; i++) {
                turn(crawl);
                assertEquals("crawl " + crawl, 2, s.heldCount);
            }
            assertClearsAfterAFullRunOfEmptyTurns();
        }
    }

    /** It left S2 and came back from the kicker: one sight of it starts the run of empty turns again. */
    @Test
    public void aBallFallenBackIsNeverCleared() {
        known(2);
        for (int i = 0; i < 5; i++) {
            emptyTurns(m.emptyTurns - 1);
            beam(true);
            step();
            beam(false);
            step();
            assertTrue(s.heldCount >= 1);
        }
        assertClearsAfterAFullRunOfEmptyTurns();
    }

    @Test
    public void aWheelDipOrABallOnS1StartsTheRunAgain() {
        known(4);
        emptyTurns(m.emptyTurns - 1);
        in.dipShot = true;
        step();
        assertEquals(3, s.heldCount);
        emptyTurns(m.emptyTurns - 1);
        in.s1Present = true;
        step();
        in.s1Present = false;
        assertClearsAfterAFullRunOfEmptyTurns();
    }

    /** Nobody corrects the count of a self-driving robot: without this it turns the gate on nothing until 0:00. */
    @Test
    public void selfDrivingAFaultedBeamClearsAPhantomCountOnce() {
        known(1);
        in.s2Fault = true;
        in.selfDriving = true;
        assertClearsAfterAFullRunOfEmptyTurns();
        known(1);
        for (int i = 0; i < 12; i++) {
            turn(1.0);
        }
        assertEquals("once", 1, s.heldCount);
    }

    @Test
    public void selfDrivingABlockedBeamIsNeverCleared() {
        known(1);
        in.s2Fault = true;
        in.selfDriving = true;
        in.s2Blocked = true;
        for (int i = 0; i < 12; i++) {
            turn(1.0);
        }
        assertEquals(1, s.heldCount);
    }

    @Test
    public void aFaultedBeamNeverClears() {
        known(2);
        in.s2Fault = true;
        for (int i = 0; i < 12; i++) {
            turn(1.0);
        }
        assertEquals(2, s.heldCount);
        in.s2Fault = false;
        step();
        assertClearsAfterAFullRunOfEmptyTurns();
    }

    /** The Control Hub's reading is lost: the turns only look empty. */
    @Test
    public void turnsWithoutABeamReadingNeverClear() {
        known(3);
        for (int i = 0; i < 3 * m.emptyTurns; i++) {
            waitForStaged();
            in.feeding = true;
            for (int k = 0; k < 20; k++) {
                in.s2Read = k != 10; // one loop is enough: a ball could have shown in it
                step();
            }
            in.feeding = false;
            step();
        }
        assertEquals(3, s.heldCount);
    }
}
