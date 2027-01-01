package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;
import org.junit.Test;

/**
 * Intake capture, the 1-D path and gate, S1 typing, and S2 edges exact to the step. Numbers are the sim's estimates
 * [est].
 */
public class BallWorldTest {
    private static final long STEP_NS = 2_000_000L;
    private static final double H = STEP_NS * 1e-9;

    static BallWorld world(RobotTruth.Simple r) {
        return new BallWorld(42L, r, SimWorld.hivesForTest(true, true), Alliance.RED, ShotTruthWorld.Kind.NOMINAL, false);
    }

    /** Steps the world {@code seconds} from its current time. */
    static void run(BallWorld w, double seconds) {
        long t = w.nowNs();
        int n = (int) Math.round(seconds / H);
        for (int i = 0; i < n; i++) {
            t += STEP_NS;
            w.step(H, t);
        }
    }

    /** A floor ball in the capture zone straight ahead of a robot at heading 0. */
    private static Ball ahead(BallWorld w, RobotTruth.Simple r) {
        double rad = 0.5 * org.firstinspires.ftc.teamcode.config.generated.FieldConfig.PIECE_POLLEN_DIAMETER_M;
        return w.spawn(Ball.POLLEN, Alliance.RED, r.x + IntakeCapture.HALF_LENGTH_M + 0.5 * rad, r.y);
    }

    @Test
    public void aBallAtTheOpenMouthWithTheRollerInIsCaptured() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        r.intakeMps = 1.0;
        BallWorld w = world(r);
        w.capture().pCapture = 1.0;
        Ball b = ahead(w, r);
        assertTrue(IntakeCapture.inZone(b, r));
        run(w, 0.004);
        assertEquals(Ball.Where.PATH, b.where);
        assertEquals(1, w.path().count());
        assertEquals(1, w.controlled());
        assertEquals(1, w.capture().captured);
    }

    @Test
    public void noCaptureWithTheRollerOffOrTheShovelAtGate() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = world(r);
        w.capture().pCapture = 1.0;
        Ball b = ahead(w, r);
        run(w, 0.1);
        assertEquals("roller off", Ball.Where.FLOOR, b.where);
        r.intakeMps = 1.0;
        r.shovelAlpha = 29.0;                       // GATE closes the mouth [VERIFY SHOVEL-v2]
        b.x = r.x + IntakeCapture.HALF_LENGTH_M + 0.03;
        b.y = r.y;
        run(w, 0.1);
        assertEquals("shovel at GATE", Ball.Where.FLOOR, b.where);
        assertEquals(0, w.path().count());
    }

    @Test
    public void aFailedDrawPushesTheBallAsideUntilItLeavesTheZone() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        r.intakeMps = 1.0;
        BallWorld w = world(r);
        w.capture().pCapture = 0.0;
        Ball b = ahead(w, r);
        run(w, 0.02);
        assertEquals(Ball.Where.FLOOR, b.where);
        assertTrue(b.missedCapture);
        assertEquals("one draw per contact", 1, w.capture().missed);
        assertTrue("pushed out of the footprint", b.x - r.x >= IntakeCapture.HALF_LENGTH_M + b.radius() - 1e-9);
    }

    @Test
    public void theCaptureRateIsTheEstimate() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        r.intakeMps = 1.0;
        BallWorld w = world(r);
        int trials = 1000;
        for (int i = 0; i < trials; i++) {
            Ball b = ahead(w, r);
            w.step(H, w.nowNs() + STEP_NS);
            if (b.where == Ball.Where.PATH) {
                w.path().remove(b);
            }
            b.where = Ball.Where.NONE;
        }
        double rate = w.capture().captured / (double) trials;
        assertEquals(trials, w.capture().captured + w.capture().missed);
        assertTrue("capture rate " + rate, Math.abs(rate - IntakeCapture.P_CAPTURE) < 0.04);
    }

    @Test
    public void preloadedBallsNeverOverlapAndTheFrontRestsAtP1WithS2Blocked() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = world(r);
        for (int i = 0; i < 4; i++) {
            assertNotNull(w.preload(Ball.POLLEN, Alliance.RED));
        }
        r.indexerMps = 2.0;
        r.intakeMps = 1.0;
        run(w, 1.0);
        IndexerPath p = w.path();
        assertEquals(4, p.count());
        Ball front = p.ball(0);
        assertEquals("front at P1 under the gate finger", IndexerPath.p1(front.radius()), front.s, 1e-12);
        for (int i = 1; i < p.count(); i++) {
            Ball a = p.ball(i - 1);
            Ball b = p.ball(i);
            assertTrue("no overlap", a.s - b.s >= a.radius() + b.radius() - 1e-12);
        }
        assertTrue("S2 sees the staged ball", p.s2());
        assertEquals(0, p.launched);
        assertTrue("the held balls load the indexer", r.indexerLoad > 0.0);
    }

    @Test
    public void oneGateTurnLetsExactlyOneBallByAndTheWheelDips() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = world(r);
        for (int i = 0; i < 4; i++) {
            w.preload(Ball.POLLEN, Alliance.RED);
        }
        r.indexerMps = 2.0;
        r.wheelMain = 300.0;
        run(w, 0.5);
        r.gate = 1.0;
        double turnS = 2.0 * StrictMath.PI / GateCrankTruth.FULL_RATE_RAD_PER_S;
        run(w, turnS + 0.01);                       // one turn at full command (no spread), just past closed
        r.gate = 0.0;
        run(w, 0.4);
        assertEquals(1, w.gate().turns);
        assertEquals("one ball per opening", 1, w.path().launched);
        assertEquals(3, w.path().count());
        assertEquals(1, r.launches);
        assertTrue("the wheel dips after a ball", r.wheelMain < 300.0);
        r.gate = 1.0;
        r.wheelMain = 300.0;
        run(w, 3.0 * turnS + 0.01);
        r.gate = 0.0;
        run(w, 0.5);
        assertEquals(4, w.path().launched);
        assertEquals(0, w.path().count());
        assertFalse(w.path().s2());
    }

    @Test
    public void s1TypesOnlyABallInsideItsWindowForHalfAnIntegrationPeriod() {
        // window time = 30 mm / v: 0.6 of the period at the slow speed, 0.4 at the fast one
        double window = 2.0 * IndexerPath.S1_HALF_WINDOW_M;
        double slow = window / (0.6 * S1Model.INTEGRATION_S);
        double fast = window / (0.4 * S1Model.INTEGRATION_S);
        int slowTypes = 0;
        for (long seed = 0; seed < 10; seed++) { // the chip's phase against the ball is random
            slowTypes += typedReads(slow, seed);
            assertEquals("fast speed never types", 0, typedReads(fast, seed));
        }
        assertTrue("slow speed types", slowTypes > 0);
    }

    /** Readings that typed the one ball driven through S1 at {@code v} m/s, reading every 2 ms. */
    private static int typedReads(double v, long seed) {
        IndexerPath p = new IndexerPath();
        S1Model s1 = new S1Model(seed);
        GateCrankTruth gate = new GateCrankTruth(1L, false);
        Ball b = new Ball(0);
        b.set(Ball.NECTAR, Alliance.BLUE, Ball.Where.NONE, 0.0, 0.0);
        p.enter(b, 0.0, 0L);
        long t = 0L;
        int typed = 0;
        int washed = 0;
        for (int i = 0; i < 200; i++) {
            t += STEP_NS;
            p.step(H, t, v, v, gate, NO_SINK);
            s1.read(p, t);
            if (s1.typed != null) {
                typed++;
            } else if (s1.distMm < S1Model.EMPTY_MIN_MM) {
                washed++;
            }
        }
        assertTrue("S1 saw the ball", typed + washed > 0);
        return typed;
    }

    @Test
    public void s2EdgesAreExactToThePhysicsStep() {
        long edge2 = s2EdgeNs(STEP_NS);
        long edgeHalf = s2EdgeNs(STEP_NS / 4);
        assertTrue("both steps bracket the same crossing", Math.abs(edge2 - edgeHalf) < STEP_NS);
    }

    /** Drives one ball up to S2 at {@code stepNs}; checks the edge is the flip step's end and returns it. */
    private static long s2EdgeNs(long stepNs) {
        IndexerPath p = new IndexerPath();
        GateCrankTruth gate = new GateCrankTruth(1L, false);
        Ball b = new Ball(0);
        b.set(Ball.POLLEN, Alliance.RED, Ball.Where.NONE, 0.0, 0.0);
        p.enter(b, 0.0, 0L);
        double h = stepNs * 1e-9;
        long t = 0L;
        long flip = Long.MIN_VALUE;
        for (int i = 0; i < 4000 && flip == Long.MIN_VALUE; i++) {
            boolean before = p.s2();
            t += stepNs;
            p.step(h, t, 0.5, 0.5, gate, NO_SINK);
            if (p.s2() != before) {
                flip = t;
            }
        }
        assertTrue("S2 blocked", flip != Long.MIN_VALUE);
        assertEquals("the edge is kept at its step's end", flip, p.lastEdgeNs());
        assertFalse("clear just before the edge", p.s2BlockedAt(flip - 1));
        assertTrue("blocked at the edge", p.s2BlockedAt(flip));
        assertTrue("blocked after", p.s2BlockedAt(flip + 10 * stepNs));
        return flip;
    }

    /** Lift up and a slow column: the ball falls back until the lift is down. */
    @Test
    public void aThrowTooSlowForTheLiftFallsBackAndIsThrownAgain() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = world(r);
        w.preload(Ball.POLLEN, Alliance.RED);
        r.lift = 0.148;
        r.indexerMps = 2.0;
        r.gate = 1.0;
        run(w, 1.5);
        assertEquals("nothing reached the wheels", 0, r.launches);
        assertTrue(w.shortFeeds > 0);
        r.lift = 0.0;
        run(w, 0.5);
        assertEquals(1, r.launches);
    }

    @Test
    public void anEjectedBallLeavesThroughTheMouth() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = world(r);
        w.preload(Ball.POLLEN, Alliance.RED);
        r.intakeMps = -1.0;
        r.indexerMps = -1.0;
        run(w, 1.0);
        assertEquals(0, w.path().count());
        assertEquals(1, w.path().ejected);
        assertEquals(1, w.floorCount());
    }

    @Test
    public void aWedgeHoldsTheLaneJamsTheIndexerAndAReverseBurstFreesIt() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = world(r);
        w.capture().pCapture = 1.0;
        r.intakeMps = 1.0;
        r.indexerMps = 1.0;
        Ball b = ahead(w, r);
        IndexerPath p = w.path();
        p.wedged = true;
        p.wedgeFreesAfter = 1;
        run(w, 0.5);
        assertEquals(Ball.Where.PATH, b.where);
        assertTrue("held in the lane", b.s < IndexerPath.LANE_END_S + 0.05);
        assertTrue("the indexer reads jammed", r.indexerJam);
        r.indexerMps = -1.0;                         // a reverse burst
        run(w, 0.1);
        r.indexerMps = 1.0;
        run(w, 0.5);
        assertFalse(p.wedged);
        assertFalse(r.indexerJam);
        assertEquals("it moves on to P1", IndexerPath.p1(b.radius()), b.s, 1e-9);
    }

    @Test
    public void theSameSeedRepeatsBitForBit() {
        assertEquals(scriptedHash(), scriptedHash());
    }

    private static long scriptedHash() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        r.intakeMps = 1.0;
        r.indexerMps = 2.0;
        BallWorld w = world(r);
        FieldBalls.matchStart(w, 2);
        FieldBalls.looseAfterAuto(w, 9L, 6);
        for (int i = 0; i < 10; i++) {
            ahead(w, r);
            run(w, 0.05);
        }
        r.gate = 1.0;
        r.wheelMain = 300.0;
        run(w, 1.0);
        return w.hash();
    }

    @Test
    public void slotsAreReusedAndAFullWorldRefusesASpawn() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = world(r);
        for (int i = 0; i < BallWorld.CAPACITY; i++) {
            assertNotNull(w.spawn(Ball.POLLEN, Alliance.RED, 1.0, 2.0));
        }
        assertNull(w.spawn(Ball.POLLEN, Alliance.RED, 1.0, 2.0));
    }

    private static final IndexerPath.Sink NO_SINK = new IndexerPath.Sink() {
        @Override
        public void launch(Ball b, long nowNs) {
        }

        @Override
        public void eject(Ball b, long nowNs) {
        }
    };
}
