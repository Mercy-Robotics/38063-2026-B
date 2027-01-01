package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.IndexerPath;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

/** One ball collected into a lane with a wedged ball. */
public class JamSimTest {
    static final long SEED = 5501L;
    static final int INDEXER = SuperState.JamMotor.INDEXER.ordinal();

    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    /** Runs the jam scenario holding COLLECT for {@code seconds}; returns the reverse bursts seen. */
    private static int[] collectInto(TeleOpRun run, double seconds) {
        final int[] bursts = {0};
        final boolean[] wasBack = {false};
        run.perLoop(() -> {
            boolean back = run.world.indexerPower() < 0.0;
            // a battery reading is up to 10 loops old
            assertTrue("indexer reverse limit", run.world.indexerPower()
                    * run.world.batteryVolts() >= -IndexerOutputs.MAX_REVERSE_V - 0.2);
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

    @Test
    public void aWedgeThatNeverFreesFaultsAfterThreeTries() {
        TeleOpRun run = Scenarios.teleopJam(SEED, 0, KineticPort.NONE);
        int bursts = collectInto(run, 15.0)[0];
        assertEquals("the ball is in the lane", 1, run.balls.path().count());
        assertTrue("reverse bursts: " + bursts, bursts >= 3);
        assertEquals(SuperState.JamState.FAULT, run.sup().jam[INDEXER].state);
        assertTrue("retries counted", run.sup().jam[INDEXER].tries >= 3);
        assertEquals("the indexer is stopped after the fault", 0.0, run.world.indexerPower(), 0.0);
    }

    @Test
    public void aWedgeThatFreesLetsTheBallOnWithNoFault() {
        TeleOpRun run = Scenarios.teleopJam(SEED + 1, 1, KineticPort.NONE);
        int bursts = collectInto(run, 15.0)[0];
        assertTrue("a reverse burst", bursts >= 1);
        assertNotEquals(SuperState.JamState.FAULT, run.sup().jam[INDEXER].state);
        IndexerPath p = run.balls.path();
        assertEquals(1, p.count());
        Ball b = p.ball(0);
        assertEquals("staged at P1", IndexerPath.p1(b.radius()), b.s, 1e-3);
        assertTrue("S2 sees it", p.s2());
    }
}
