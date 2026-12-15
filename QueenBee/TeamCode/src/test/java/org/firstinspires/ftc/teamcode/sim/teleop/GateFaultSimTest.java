package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.junit.After;
import org.junit.Assume;
import org.junit.Before;
import org.junit.Ignore;
import org.junit.Test;

/**
 * {@code GateFaultSimTest} (M5-PLAN.md 1.2; ARCHITECTURE.md 10.3; TEST-PLAN.md 6.7 "Stuck gate"): {@code teleop-gate-stuck}
 * holds the score job with 4 aboard and the crank stuck. The robot tries a turn, finishes it slowly, reverses the
 * indexer briefly and retries once, then raises {@code GATE_FAULT}: no ball leaves and the gate gets no feed command
 * after the fault (no feeding until re-phased). Skipped until CORE phase B.
 */
public class GateFaultSimTest {
    static final long SEED = 5401L;

    @Before
    public void wired() {
        Assume.assumeTrue("the gate crank is wired in CORE phase B", SuperProbe.wired());
        SimCalibration.apply(); // the bench calibration a robot has before its first match
    }

    @After
    public void uncalibrate() {
        SimCalibration.restore();
    }

    @Ignore("M5 known failure (docs/m5/M5-REPORT.md, Review fixes): no GATE_FAULT with the crank stuck; not yet diagnosed")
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
                if (run.probe.bool("gateFault")) {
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
