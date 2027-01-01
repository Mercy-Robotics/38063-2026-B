package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.GateCrankTruth;
import org.firstinspires.ftc.teamcode.superstructure.GateCrank;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

/** A stuck crank with 4 balls aboard: the recovery steps, then GATE_FAULT and no more feeding. */
public class GateFaultSimTest {
    static final long SEED = 5401L;

    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    @Test
    public void aStuckCrankWalksTheRecoveryStepsThenFaults() {
        TeleOpRun run = Scenarios.teleopGateStuck(SEED, KineticPort.NONE);
        final double[] maxGate = {0.0};
        final boolean[] slow = {false};
        final boolean[] indexerBack = {false};
        final long[] faultAt = {Long.MIN_VALUE};
        final double[] gateAfterFault = {0.0};
        run.perLoop(() -> {
            double g = Math.abs(run.world.gatePower());
            if (faultAt[0] == Long.MIN_VALUE) {
                maxGate[0] = Math.max(maxGate[0], g);
                slow[0] |= g > 0.0 && g < 0.9 * maxGate[0];
                indexerBack[0] |= run.world.indexerPower() < 0.0;
                // a battery reading is up to 10 loops old
                assertTrue("indexer reverse limit", run.world.indexerPower()
                        * run.world.batteryVolts() >= -IndexerOutputs.MAX_REVERSE_V - 0.2);
                if (run.sup().gateFault) {
                    faultAt[0] = run.nowNs();
                }
            } else if (run.nowNs() - faultAt[0] > 100_000_000L) {
                gateAfterFault[0] = Math.max(gateAfterFault[0], g);
            }
        });
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.play(20.0);
        assertTrue("the gate was never turned", maxGate[0] > 0.0);
        assertTrue("no slow finish of the turn", slow[0]);
        assertTrue("no brief indexer reverse", indexerBack[0]);
        assertTrue("no GATE_FAULT", faultAt[0] != Long.MIN_VALUE);
        assertEquals("a ball left a stuck gate", 0, run.balls.launcher().launches);
        assertEquals("the gate was fed after the fault", 0.0, gateAfterFault[0], 0.0);
    }

    /** S2 never clears, but each ball dips the wheel: all four go, one per turn, and the cap falls to 3. */
    @Test
    public void aStuckBeamKeepsShootingByCount() {
        for (long seed = SEED; seed < SEED + 3; seed++) {
            TeleOpRun run = Scenarios.teleopGateStuck(seed, KineticPort.NONE);
            run.balls.gate().stuck = false;
            // the set rate, as after step 15: the sim's own crank is 17% faster
            run.balls.gate().rateFactor = 2.0 * Math.PI * new GateCrank().rateTurnsPerS
                    / GateCrankTruth.FULL_RATE_RAD_PER_S;
            run.balls.s2StuckBlocked = true;
            final boolean[] retry = {false};
            run.perLoop(() -> retry[0] |= run.sup().gate == SuperState.Gate.RETRY);
            run.init(Scenarios.TELEOP_INIT_S);
            run.start();
            run.play(20.0);
            assertEquals("seed " + seed, 4, run.balls.launcher().launches);
            assertEquals("seed " + seed, 4, run.sup().launchCount);
            assertFalse("seed " + seed, run.sup().gateFault);
            assertFalse("a second turn for one ball, seed " + seed, retry[0]);
            assertTrue("seed " + seed, run.sup().s2Fault);
        }
    }

    /** AUTO_SCORE fires under HOLD: a disabled indexer must stop that shot too. */
    @Test
    public void aDisabledIndexerTurnsNoGateInAutoScore() {
        TeleOpRun run = Scenarios.teleopGateStuck(SEED, KineticPort.NONE);
        final double[] maxGate = {0.0};
        QbTuning.Pit.DISABLE_INDEXER = true;
        TuningShadow.bump();
        run.perLoop(() -> maxGate[0] = Math.max(maxGate[0], Math.abs(run.world.gatePower())));
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.play(20.0);
        assertEquals(0.0, maxGate[0], 0.0);
    }

    /** An indexer switched off or unplugged in a feed: the gate's recovery leaves it off. */
    @Test
    public void theRecoveryDoesNotReverseADisabledIndexer() {
        TeleOpRun run = Scenarios.teleopGateStuck(SEED, KineticPort.NONE);
        final double[] maxGate = {0.0};
        final int[] loopsOff = {-1};
        final double[] back = {0.0};
        run.perLoop(() -> {
            double g = Math.abs(run.world.gatePower());
            maxGate[0] = Math.max(maxGate[0], g);
            if (loopsOff[0] < 0 && g > 0.0 && g < 0.9 * maxGate[0]) {
                QbTuning.Pit.DISABLE_INDEXER = true;
                TuningShadow.bump();
                loopsOff[0] = 0;
            } else if (loopsOff[0] >= 0 && ++loopsOff[0] > 3) {
                back[0] = Math.min(back[0], run.world.indexerPower());
            }
        });
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.play(20.0);
        assertTrue("the gate never slowed down", loopsOff[0] > 3);
        assertEquals(0.0, back[0], 0.0);
    }
}
