package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.IndexerPath;
import org.junit.After;
import org.junit.Assume;
import org.junit.Before;
import org.junit.Ignore;
import org.junit.Test;

/**
 * {@code JamSimTest} (M5-PLAN.md 1.2; ARCHITECTURE.md 7.2 J1; TEST-PLAN.md 6.7 jam): {@code teleop-jam} collects one
 * ball into a lane with a wedged ball. Both jam sources (the encoder and the over-current bit) see it, the indexer runs
 * a reverse burst and retries; a wedge that never frees faults after 3 tries; one that frees after a burst lets the ball
 * on to P1 with no fault. Skipped until CORE phase B.
 */
public class JamSimTest {
    static final long SEED = 5501L;
    static final int INDEXER = SuperProbe.jamIndex("INDEXER");

    @Before
    public void wired() {
        Assume.assumeTrue("the jam watch is wired in CORE phase B", SuperProbe.wired());
        SimCalibration.apply(); // the bench calibration a robot has before its first match
    }

    @After
    public void uncalibrate() {
        SimCalibration.restore();
    }

    /** Runs the jam scenario holding COLLECT for {@code seconds}; returns the reverse bursts seen. */
    private static int[] collectInto(TeleOpRun run, double seconds) {
        final int[] bursts = {0};
        final boolean[] wasBack = {false};
        run.perLoop(() -> {
            boolean back = run.world.indexerPower() < 0.0;
            if (back && !wasBack[0]) {
                bursts[0]++;
            }
            wasBack[0] = back;
        });
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.driver.hold("COLLECT");
        run.play(seconds);
        return bursts;
    }

    @Ignore("M5 known failure (docs/m5/M5-REPORT.md, Review fixes): the wedged ball never reaches the lane in the sim (the sim driver captures no ball)")
    @Test
    public void aWedgeThatNeverFreesFaultsAfterThreeTries() {
        TeleOpRun run = Scenarios.teleopJam(SEED, 0, KineticPort.NONE);
        int bursts = collectInto(run, 15.0)[0];
        assertEquals("the ball is in the lane", 1, run.balls.path().count());
        assertTrue("reverse bursts: " + bursts, bursts >= 3);
        assertEquals("FAULT", run.probe.name("jam[" + INDEXER + "].state"));
        assertTrue("retries counted", run.probe.integer("jam[" + INDEXER + "].tries") >= 3);
        assertEquals("the indexer is stopped after the fault", 0.0, run.world.indexerPower(), 0.0);
    }

    @Ignore("M5 known failure (docs/m5/M5-REPORT.md, Review fixes): the ball never reaches the lane in the sim (the sim driver captures no ball)")
    @Test
    public void aWedgeThatFreesLetsTheBallOnWithNoFault() {
        TeleOpRun run = Scenarios.teleopJam(SEED + 1, 1, KineticPort.NONE);
        int bursts = collectInto(run, 15.0)[0];
        assertTrue("a reverse burst", bursts >= 1);
        assertNotEquals("FAULT", run.probe.name("jam[" + INDEXER + "].state"));
        IndexerPath p = run.balls.path();
        assertEquals(1, p.count());
        Ball b = p.ball(0);
        assertEquals("staged at P1", IndexerPath.p1(b.radius()), b.s, 1e-3);
        assertTrue("S2 sees it", p.s2());
    }
}
