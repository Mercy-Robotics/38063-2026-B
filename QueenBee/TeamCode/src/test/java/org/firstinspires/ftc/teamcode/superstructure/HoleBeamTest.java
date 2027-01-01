package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.sim.ball.IndexerPath;
import org.junit.Before;
import org.junit.Test;

/** The balls are hollow with holes: S2 can read clear with a ball at the gate. */
public class HoleBeamTest {
    private static final double DT = 0.02;
    private IndexMachine m;
    private SuperState s;
    private IndexMachine.In in;
    private double t;
    /** The share of its command the lane's encoder shows: 1 runs free, 0 stands. */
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
        in.s1PassStart = false;
        in.s1PassEnd = false;
        in.s2Rising = false;
        in.s2Falling = false;
        in.dipShot = false;
        in.countEntry = -1;
        t += DT;
    }

    private void run(double seconds) {
        for (int i = 0; i < Math.round(seconds / DT); i++) {
            step();
        }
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

    private static double radius(int piece) {
        return 0.5 * (piece == 0 ? FieldConfig.PIECE_POLLEN_DIAMETER_M : FieldConfig.PIECE_NECTAR_DIAMETER_M);
    }

    /** The beam's place ahead of the front ball's center as it rests under the gate finger. */
    private static double restDs(int piece) {
        return IndexerPath.S2_S - IndexerPath.p1(radius(piece));
    }

    /** One gate turn: the fire machine feeds for {@code feedS}. */
    private void feed(double feedS) {
        in.feeding = true;
        run(feedS);
        in.feeding = false;
        run(0.1);
    }

    @Test
    public void aRestingBallIsStagedAtEveryRollAngleByItself() {
        for (int piece = 0; piece < 2; piece++) {
            int full = piece == 0 ? 4 : 3;
            int clear = 0;
            for (int turn = 0; turn < 40; turn++) {
                double[] q = BeamHoles.turn(turn);
                for (int deg = 0; deg < 360; deg++) {
                    boolean blocked = BeamHoles.blocks(piece, radius(piece), q, Math.toRadians(deg), restDs(piece));
                    clear += blocked ? 0 : 1;
                    setUp();
                    in.s2Blocked = blocked;
                    known(full);
                    run(0.5);
                    assertTrue("piece " + piece + " turn " + turn + " deg " + deg, s.ballStaged);
                    assertEquals(full, s.heldCount);
                }
            }
            assertTrue("the holes do line up, piece " + piece, clear > 0);
        }
    }

    /** A ball rolls up to the gate at the lane's speed and comes to rest with a hole on the beam. */
    @Test
    public void aBallRollingUpToALinedUpHoleIsStagedAtBothLaneSpeeds() {
        for (int piece = 0; piece < 2; piece++) {
            int cases = 0;
            for (int turn = 0; turn < 400 && cases < 5; turn++) {
                double[] q = BeamHoles.turn(turn);
                double r = radius(piece);
                double ds = restDs(piece);
                double restRoll = Math.toRadians(turn % 360);
                if (BeamHoles.blocks(piece, r, q, restRoll, ds)) {
                    continue;
                }
                cases++;
                for (boolean typing : new boolean[] {false, true}) {
                    setUp();
                    known((piece == 0 ? 4 : 3) - (typing ? 1 : 0)); // S1 counts the one lying on it
                    in.s1PassStart = typing; // the last ball still lies on S1, and the lane is at the typing speed
                    in.s1Present = typing;
                    double short_ = 0.15; // m still to roll
                    for (int i = 0; i < 100; i++) {
                        short_ = Math.max(0.0, short_ - m.indexerPower() * QbConfig.Indexer.BALL_SPEED_MPS * DT);
                        beam(BeamHoles.blocks(piece, r, q, restRoll - short_ / r, ds + short_));
                        step();
                    }
                    assertEquals(0.0, short_, 0.0);
                    assertFalse(in.s2Blocked);
                    assertTrue("piece " + piece + " turn " + turn + " typing " + typing, s.ballStaged);
                    assertTrue(s.countKnown);
                    assertEquals("a flickering beam adds no ball", piece == 0 ? 4 : 3, s.heldCount);
                }
            }
            assertEquals(5, cases);
        }
    }

    @Test
    public void aSlowLaneNeedsLonger() {
        known(4);
        in.s1PassStart = true;
        in.s1Present = true;
        run(m.holeS + 0.1);
        assertEquals(SuperState.Index.TYPING, m.state());
        assertFalse("0.36 power has not brought it there yet", s.ballStaged);
        run(m.holeS / m.typeSpeedFrac);
        assertTrue(s.ballStaged);
    }

    @Test
    public void s1ReadingThroughAHoleStillLeavesTheWaitingState() {
        known(4);
        for (int i = 0; i < 40; i++) {
            in.s1PassStart = i % 10 == 0; // the ball on S1 shows a hole, then its wall again
            in.s1Present = i % 10 < 5;
            in.s1PassEnd = i % 10 == 5;
            step();
        }
        run(1.0);
        assertTrue(s.ballStaged);
        assertEquals(4, s.heldCount);
    }

    @Test
    public void anEmptyGateIsNeverTakenForAStagedBallWithoutACount() {
        known(0);
        in.collect = true;
        for (int i = 0; i < 500; i++) {
            step();
            assertFalse(s.ballStaged);
        }
        setUp(); // no entry: the count is unknown
        in.collect = true;
        for (int i = 0; i < 500; i++) {
            step();
            assertFalse(s.ballStaged);
        }
    }

    /** A wedge holds the roller at a crawl or at a stand: the jam watch's case, not a ball at the gate. */
    @Test
    public void aWedgedLaneNeverReadsAsStaged() {
        for (double crawl : new double[] {0.0, 0.1}) {
            for (boolean typing : new boolean[] {false, true}) {
                setUp();
                share = crawl;
                known(2);
                in.s1PassStart = typing;
                in.s1Present = typing;
                for (int i = 0; i < 1000; i++) {
                    step();
                    assertFalse("crawl " + crawl + " typing " + typing, s.ballStaged);
                }
            }
        }
    }

    /** No encoder or no hub proves no travel. */
    @Test
    public void aLaneThatCannotBeReadNeverReadsAsStaged() {
        known(2);
        in.rollerTicks = Double.NaN;
        for (int i = 0; i < 200; i++) {
            step();
            assertFalse(s.ballStaged);
        }
        in.rollerTicks = 1.0e6; // the hub comes back with other counts
        step();
        assertFalse(s.ballStaged);
    }

    @Test
    public void aSlowLaneAtLowBatteryStillStagesBeforeStagingStops() {
        share = 0.55; // 9 V under a full lane's load
        known(4);
        run(m.stageTimeoutS - 0.1);
        assertTrue(s.ballStaged);
    }

    @Test
    public void onlyForwardDriveCounts() {
        known(1);
        in.indexerOk = false;
        run(2.0);
        assertFalse("the lane stood still", s.ballStaged);
        in.indexerOk = true;
        run(0.5);
        assertTrue(s.ballStaged);
        in.reverseIndexer = true;
        step();
        assertFalse("a reverse run takes it away from the gate", s.ballStaged);
        in.reverseIndexer = false;
        step();
        assertFalse(s.ballStaged);
        run(1.0);
        in.gentleReverse = true;
        step();
        assertFalse(s.ballStaged);
        in.gentleReverse = false;
        run(1.0);
        in.reverseRoller = true;
        step();
        assertFalse(s.ballStaged);
    }

    /** With S2 faulted a missed dip proves nothing: the purge would read the dead beam and empty the count. */
    @Test
    public void aMissedDipWithAFaultedBeamKeepsTheCount() {
        known(2);
        in.s2Fault = true;
        run(0.6);
        feed(0.4);
        run(0.5);
        feed(0.4);
        run(2.0);
        assertTrue(s.countKnown);
        assertEquals(2, s.heldCount);
    }

    /** 9 of 100 rests show nothing, and the shot of such a ball may show nothing too. */
    @Test
    public void unseenShotsCountTheBalls() {
        known(4);
        for (int left = 3; left >= 0; left--) {
            run(0.5);
            assertTrue(s.ballStaged);
            in.feeding = true;
            run(0.4);
            in.feeding = false;
            in.dipShot = true;
            step();
            assertTrue(s.countKnown);
            assertEquals(left, s.heldCount);
        }
        run(2.0);
        assertFalse("the empty gate", s.ballStaged);
    }

    @Test
    public void oneGateTurnCountsOneBallOut() {
        for (double gapS : new double[] {0.04, 0.08, 0.3}) {
            setUp();
            known(3);
            in.s2Blocked = true;
            step();
            in.feeding = true;
            beam(false);
            step();
            run(gapS - 2 * DT);
            beam(true);
            step();
            beam(false);
            step();
            assertEquals("gap " + gapS, 2, s.heldCount);
        }
    }

    /** The lane runs for the whole turn, so the next ball reaches the beam and shows it a hole after its wall. */
    @Test
    public void theNextBallRollingUpInTheSameFeedIsNotCountedOut() {
        for (int piece = 0; piece < 2; piece++) {
            int full = piece == 0 ? 4 : 3;
            for (int turn = 0; turn < 5; turn++) {
                double[] q = BeamHoles.turn(turn);
                for (int deg = 0; deg < 360; deg++) {
                    setUp();
                    double r = radius(piece);
                    double rest = Math.toRadians(deg);
                    in.s2Blocked = true;
                    known(full);
                    in.feeding = true;
                    beam(false); // the fed ball leaves
                    step();
                    double short_ = 0.12;
                    for (int i = 0; i < 25; i++) {
                        short_ = Math.max(0.0, short_ - 0.007);
                        beam(BeamHoles.blocks(piece, r, q, rest - short_ / r, restDs(piece) + short_));
                        step();
                    }
                    in.feeding = false;
                    run(0.2);
                    assertEquals("piece " + piece + " turn " + turn + " deg " + deg, full - 1, s.heldCount);
                }
            }
        }
    }

    @Test
    public void aBallStillAtTheGateAfterTheLastCountedOneIsCounted() {
        known(1);
        in.s2Blocked = true;
        step();
        in.feeding = true;
        beam(false);
        step();
        run(0.1);
        beam(true); // one that S1 never saw
        step();
        run(0.2);
        in.feeding = false;
        run(0.2);
        assertEquals(1, s.heldCount);
    }

    @Test
    public void theLastBallsNextHoleAddsNoBall() {
        known(1);
        in.s2Blocked = true;
        step();
        in.feeding = true;
        beam(false);
        step();
        beam(true);
        step();
        beam(false);
        step();
        in.feeding = false;
        run(2.0);
        assertEquals(0, s.heldCount);
        assertFalse(s.ballStaged);
    }

    /** A ball stuck short of the gate looks like an empty lane: the count stays, and it is tried again. */
    @Test
    public void twoGateTurnsWithNothingOutRunThePurgeWhichNeverEmptiesACount() {
        known(2);
        run(0.5);
        feed(0.4);
        assertTrue(s.countKnown);
        run(0.5);
        assertTrue("one more try", s.ballStaged);
        feed(0.4);
        assertFalse(s.countKnown);
        assertFalse(s.ballStaged);
        step();
        assertEquals("the purge runs by itself, the intake does not", 0.0, m.intakePower(), 0.0);
        run(m.purgeS + 0.1);
        assertTrue(s.countKnown);
        assertEquals("a quiet beam is no proof", 2, s.heldCount);
        run(1.0);
        assertTrue("tried again", s.ballStaged);
    }

    @Test
    public void thePurgeFirstTurnsTheLaneBackAndKeepsABallItSees() {
        known(2);
        run(0.5);
        feed(0.4);
        run(0.5);
        in.feeding = true;
        run(0.4);
        in.feeding = false;
        for (int i = 0; i < 100 && s.countKnown; i++) {
            step();
        }
        assertEquals(m.indexerReversePower, m.indexerPower(), 0.0);
        run(m.purgeBackS);
        assertEquals(m.indexerForwardPower, m.indexerPower(), 0.0);
        beam(true); // the ball's wall comes to the beam
        step();
        assertTrue("the old count, not 0", s.countKnown);
        assertEquals(2, s.heldCount);
    }

    @Test
    public void theLaneStopsPushingOnceTheBallIsTaken() {
        known(1);
        run(1.0);
        assertEquals(SuperState.Index.HOLDING, m.state());
        assertEquals(0.0, m.indexerPower(), 0.0);
        assertEquals(BallType.UNKNOWN, s.queue.head());
    }
}
