package org.firstinspires.ftc.teamcode.sim.teleop;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

/** Diagnosis only, never merged: shots per seed at the preset, where the preset spot is, and each new G417. */
public class DiagPresetTmpTest {
    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    @Test
    public void presets() throws Exception {
        for (long seed = 5201; seed <= 5205; seed++) {
            TeleOpRun run = Scenarios.teleopManual(seed, KineticPort.NONE);
            StringBuilder tr = new StringBuilder();
            int[] n = {0, 0, 0};
            run.perLoop(() -> {
                double[] p = DriverPolicy.ManualPresets.presetSpot(run);
                int hit = run.balls.referee().fouls(Referee.Rule.G417);
                if (hit > n[0]) {
                    n[0] = hit;
                    tr.append(String.format(" G417@%.2fleft(%.2f,%.2f h%.0f v%.2f spot %.2f,%.2f)", run.leftS(), run.x(), run.y(),
                            Math.toDegrees(run.heading()), run.speed(), p[0], p[1]));
                }
                int fired = run.balls.launcher().launches;
                if (fired > n[1]) {
                    int made = run.balls.launcher().made;
                    tr.append(String.format(" shot%d@%.1f(%.2f,%.2f)", fired, run.leftS(), run.x(), run.y()));
                    n[1] = fired;
                    n[2] = made;
                }
            });
            run.init(Scenarios.TELEOP_INIT_S);
            run.start();
            run.playToEnd();
            System.out.println("DIAG PRESET " + seed + " fired " + run.balls.launcher().launches + " made "
                    + run.balls.launcher().made + " G417 " + n[0] + " G407 "
                    + run.balls.referee().fouls(Referee.Rule.G407) + tr);
        }
    }
}
