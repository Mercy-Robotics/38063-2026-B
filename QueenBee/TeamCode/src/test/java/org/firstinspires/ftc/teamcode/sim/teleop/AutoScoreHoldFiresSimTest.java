package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

/** In AUTO_SCORE the robot fires by itself under the default HOLD goal, with no fire button held. */
public class AutoScoreHoldFiresSimTest {
    private static final long SEED = 5101L;

    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    @Test
    public void autoScoreFiresUnderHold() {
        TeleOpRun run = Scenarios.teleopAutoScoreSolo(SEED, KineticPort.NONE);
        final int[] last = {0};
        final int[] underHold = {0};
        run.perLoop(() -> {
            int launches = run.balls.launcher().launches;
            if (launches > last[0] && run.sup().goal == Goal.HOLD) {
                underHold[0] += launches - last[0];
            }
            last[0] = launches;
        });
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.play(60.0);
        assertTrue("no AUTO_SCORE launch under HOLD (launches " + last[0] + ")", underHold[0] >= 1);
    }
}
