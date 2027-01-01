package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.IndexerPath;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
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

    /** The lane holds the roller both ways: a held reverse stops soon, stays off, and runs on the next press. */
    @Test
    public void aHeldReverseThatCannotTurnStopsUntilTheNextPress() {
        TeleOpRun run = Scenarios.teleopJam(SEED + 2, 1, KineticPort.NONE);
        IndexerPath p = run.balls.path();
        p.wedged = false;
        p.wedgedBothWays = true;
        final double[] on = {0.0, Double.NaN};
        final double[] most = {0.0};
        run.perLoop(() -> {
            double now = run.nowNs() * 1e-9;
            if (run.world.indexerPower() != 0.0) {
                on[0] += now - on[1];
            }
            most[0] = Math.max(most[0], run.world.indexerPower());
            on[1] = now;
        });
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        for (int press = 1; press <= 2; press++) {
            on[0] = 0.0;
            run.driver.hold("INDEXER_BACK");
            run.play(2.0);
            assertTrue("press " + press + " ran " + on[0] + " s", on[0] > 0.0
                    && on[0] < Superstructure.INDEXER_REVERSE_STALL_S + 0.1);
            assertEquals("the driver sees it", SuperState.JamState.FAULT, run.sup().jam[INDEXER].state);
            run.driver.release("INDEXER_BACK");
            run.play(0.5);
        }
        assertEquals("never forward", 0.0, most[0], 0.0);
        p.wedgedBothWays = false;
        on[0] = 0.0;
        run.driver.hold("INDEXER_BACK");
        run.play(1.5);
        assertTrue("a free reverse runs on: " + on[0], on[0] > 1.0);
        assertNotEquals(SuperState.JamState.FAULT, run.sup().jam[INDEXER].state);
    }

    /** Three presses in a row that cannot turn: the next one waits out the pause. A reverse that turns starts over. */
    @Test
    public void repeatedStalledPressesMustPause() {
        TeleOpRun run = Scenarios.teleopJam(SEED + 3, 1, KineticPort.NONE);
        IndexerPath p = run.balls.path();
        p.wedged = false;
        p.wedgedBothWays = true;
        final boolean[] ran = {false};
        run.perLoop(() -> ran[0] |= run.world.indexerPower() < 0.0);
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        for (int press = 1; press <= 3; press++) {
            assertTrue("press " + press, press(run, ran));
        }
        assertFalse("the fourth press in a row", press(run, ran));
        run.play(Superstructure.INDEXER_REVERSE_PAUSE_S);
        assertTrue("after the pause", press(run, ran));
        run.play(Superstructure.INDEXER_REVERSE_PAUSE_S);
        p.wedgedBothWays = false;
        assertTrue("a free reverse", press(run, ran));
        p.wedgedBothWays = true;
        for (int press = 1; press <= 3; press++) {
            assertTrue("press " + press + " after one that turned", press(run, ran));
        }
        assertFalse("the fourth again", press(run, ran));
    }

    /** Holds the indexer's reverse 0.5 s, then lets go; returns whether the motor got power. */
    private static boolean press(TeleOpRun run, boolean[] ran) {
        ran[0] = false;
        run.driver.hold("INDEXER_BACK");
        run.play(0.5);
        run.driver.release("INDEXER_BACK");
        run.play(0.1);
        return ran[0];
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
