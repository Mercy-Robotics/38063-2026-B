package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.junit.Test;

import java.io.File;
import java.io.IOException;

/**
 * The M5 TeleOp scenarios build, INIT, and run under the sim driver with the production TeleOp wiring
 * ({@code RobotFactory.teleopHooks}: the request source, the superstructure, and the TeleOp drive): no exception, the
 * clock runs to the referee's assessment, the report is written, two runs of one seed hash the same, and the wiring
 * itself is checked (M5 INTEGRATE). Ungated.
 */
public class TeleOpScenarioSmokeTest {
    @Test
    public void aWholeAutoScoreMatchRunsToTheAssessment() throws IOException {
        TeleOpRun run = Scenarios.teleopAutoScoreSolo(1L, KineticPort.NONE);
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.playToEnd();
        assertTrue(run.balls.referee().assessed);
        assertTrue("the driver pressed", run.driver.applied > 0);
        File f = run.writeReport();
        assertTrue(f.isFile());
    }

    @Test
    public void everyScenarioBuildsAndRuns() {
        TeleOpRun[] runs = {
                Scenarios.teleopManual(2L, KineticPort.NONE),
                Scenarios.teleopEndgamePark(Scenarios.ParkFrom.FAR_SPOT, 3L, KineticPort.NONE),
                Scenarios.teleopEndgamePark(Scenarios.ParkFrom.LIFT_UP, 3L, KineticPort.NONE),
                Scenarios.teleopEndgamePark(Scenarios.ParkFrom.PARTNER_ON_SPOT, 3L, KineticPort.NONE),
                Scenarios.teleopEndgamePark(Scenarios.ParkFrom.PULL_MID_DRAIN, 3L, KineticPort.NONE),
                Scenarios.teleopEhLoss(4L, 5.0, KineticPort.NONE),
                Scenarios.teleopGateStuck(5L, KineticPort.NONE),
                Scenarios.teleopJam(6L, 0, KineticPort.NONE),
                Scenarios.teleopFlowerPull(7L, 0, true, KineticPort.NONE),
                Scenarios.teleopFlowerPull(8L, 1, false, KineticPort.NONE),
        };
        for (TeleOpRun run : runs) {
            run.init(Scenarios.TELEOP_INIT_S);
            run.start();
            run.play(3.0);
            assertTrue(run.name, run.loops > 0);
        }
    }

    /** CORE phase B: the superstructure and the TeleOp program are in the loop, and INIT moves no wheel. */
    @Test
    public void theProductionWiringRunsInTheLoop() {
        TeleOpRun run = Scenarios.teleopManual(11L, KineticPort.NONE);
        Robot r = run.runner.robot;
        assertTrue("step 9 is the superstructure", r.superStep() instanceof Superstructure);
        assertNotNull("the TeleOp program is wired", r.teleop());
        final double[] maxInitDrive = {0.0};
        run.perLoop(() -> {
            if (r.state().matchPhase == org.firstinspires.ftc.teamcode.io.MatchInputs.Phase.INIT) {
                for (int i = 0; i < 4; i++) {
                    maxInitDrive[0] = Math.max(maxInitDrive[0], Math.abs(r.outputs().drive.power(i)));
                }
            }
        });
        run.init(Scenarios.TELEOP_INIT_S);
        SuperState s = r.state().sup;
        assertEquals("the driver's INIT pick reached SuperState", TeleOpMode.MANUAL, s.mode);
        assertEquals("the INIT confirm set the turret zero", SuperState.Zero.VALID, s.zero);
        assertEquals("the lift zero from its hard stop", SuperState.Lift.DOWN, s.lift);
        assertEquals("nothing drives in INIT", 0.0, maxInitDrive[0], 0.0);
        run.start();
        run.play(2.0);
        assertTrue("TeleOp requests reach the superstructure", s.goal != org.firstinspires.ftc.teamcode.superstructure.Goal.IDLE);
    }

    @Test
    public void oneSeedRunsTheSameTwice() {
        assertEquals(hashAfter(9L), hashAfter(9L));
    }

    private static long hashAfter(long seed) {
        TeleOpRun run = Scenarios.teleopAutoScoreSolo(seed, KineticPort.NONE);
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.play(10.0);
        return run.world.stateHash();
    }
}
