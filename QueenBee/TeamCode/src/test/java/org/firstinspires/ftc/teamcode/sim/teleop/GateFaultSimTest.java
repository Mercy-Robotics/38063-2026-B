package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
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
}
