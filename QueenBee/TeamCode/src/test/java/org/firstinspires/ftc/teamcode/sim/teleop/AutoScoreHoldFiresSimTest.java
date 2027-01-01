package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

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
        // what held the shot back, for the failure message: loops, best P(make), and the last pose per first reason
        final Map<String, double[]> held = new TreeMap<>();
        run.perLoop(() -> {
            if (run.sup().goal == Goal.HOLD && run.sup().heldCount > 0) {
                FireReasons f = run.runner.robot.state().fire;
                double[] h = held.computeIfAbsent(f.first() + "/" + (f.first() == null ? 0 : f.subOf(f.first())),
                        k -> new double[6]);
                h[0]++;
                h[1] = Math.max(h[1], f.pMake);
                h[2] = run.x();
                h[3] = run.y();
                h[4] = run.speed();
                h[5] = run.leftS();
            }
            int launches = run.balls.launcher().launches;
            if (launches > last[0] && run.sup().goal == Goal.HOLD) {
                underHold[0] += launches - last[0];
            }
            last[0] = launches;
        });
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.play(60.0);
        StringBuilder why = new StringBuilder();
        held.forEach((reason, h) -> why.append(String.format(Locale.ROOT,
                "%n%s: %.0f loops, P %.3f, last at (%.3f, %.3f) m, %.3f m/s, %.1f s left", reason, h[0], h[1], h[2], h[3],
                h[4], h[5])));
        assertTrue("no AUTO_SCORE launch under HOLD (launches " + last[0] + ")" + why, underHold[0] >= 1);
    }
}
