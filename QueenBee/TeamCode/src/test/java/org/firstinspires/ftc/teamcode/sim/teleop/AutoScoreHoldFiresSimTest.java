package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.junit.After;
import org.junit.Assume;
import org.junit.Before;
import org.junit.Test;

/**
 * M5 review blocker 2 at the Robot level: in AUTO_SCORE (the default mode) the robot fires by itself under the default
 * HOLD goal, with no fire button held, once the fire gate passes. The sim TeleOp (CHARGED timing, the real Bindings,
 * the sim driver, {@link SimCalibration}) must launch at least one ball while the goal is HOLD.
 */
public class AutoScoreHoldFiresSimTest {
    private static final long SEED = 5101L;

    @Before
    public void wired() {
        Assume.assumeTrue("the superstructure and TeleOp are wired in CORE phase B", SuperProbe.wired());
        SimCalibration.apply();
    }

    @After
    public void uncalibrate() {
        SimCalibration.restore();
    }

    @Test
    public void autoScoreFiresUnderHold() {
        TeleOpRun run = Scenarios.teleopAutoScoreSolo(SEED, KineticPort.NONE);
        final int[] last = {0};
        final int[] underHold = {0};
        run.perLoop(() -> {
            int launches = run.balls.launcher().launches;
            if (launches > last[0] && "HOLD".equals(run.probe.name("goal"))) {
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
