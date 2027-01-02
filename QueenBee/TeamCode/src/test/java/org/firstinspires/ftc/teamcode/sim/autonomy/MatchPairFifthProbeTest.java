package org.firstinspires.ftc.teamcode.sim.autonomy;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun;
import org.firstinspires.ftc.teamcode.superstructure.IndexMachine;
import org.junit.Test;

/**
 * Temporary probe, not for main: matches on unseen seeds with S1's window at 65 mm and at 30 mm. "full4" and "told":
 * seconds with 0, 1, 2, or 3 balls really aboard in which the robot's upper limit was 4 (the intake stays shut), and in
 * which the planner was told so. "unknownS": seconds with the count unknown.
 */
public class MatchPairFifthProbeTest {
    /** count + hidden() of the last loop where the code has it (the fix's probe branch), else the count's own limit. */
    private static int upper(int counted) {
        try {
            return IndexMachine.class.getField("probeUpper").getInt(null);
        } catch (ReflectiveOperationException e) {
            return counted;
        }
    }

    private static void play(String tag, TeleOpRun run, long seed, double half) {
        run.balls.path().s1HalfWindowM = half;
        final int[] most = {0};
        final double[] full = new double[4];
        final double[] told = new double[4];
        final double[] t = {Double.NaN, 0.0, 0.0, 0.0}; // last time, this episode, the longest, count unknown
        final int[] episodes = {0};
        run.perLoop(() -> {
            int aboard = run.balls.controlled();
            most[0] = Math.max(most[0], aboard);
            double now = run.sinceStartS();
            double dt = Double.isNaN(t[0]) ? 0.0 : now - t[0];
            t[0] = now;
            t[3] += run.sup().countKnown ? 0.0 : dt;
            if (aboard < 4 && upper(run.sup().limitCount()) >= 4) {
                full[aboard] += dt;
                episodes[0] += t[1] == 0.0 ? 1 : 0;
                t[1] += dt;
                t[2] = Math.max(t[2], t[1]);
            } else {
                t[1] = 0.0;
            }
            if (aboard < 4 && (run.sup().ledFlags & 1 << 10) != 0) {
                told[aboard] += dt;
            }
        });
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.playToEnd();
        System.out.printf("%s window %d seed %d pts %d g407 %d shot %d made %d most %d parked %b "
                        + "full4 %.1f %.1f %.1f %.1f told %.1f %.1f %.1f %.1f episodes %d longest %.1f unknownS %.1f%n",
                tag, Math.round(2000.0 * half), seed, run.balls.referee().points(),
                run.balls.referee().fouls(Referee.Rule.G407), run.balls.path().launched, run.balls.launcher().made,
                most[0], run.balls.referee().parked, full[0], full[1], full[2], full[3], told[0], told[1], told[2],
                told[3], episodes[0], t[2], t[3]);
    }

    @Test
    public void autonomousMatches() {
        SimCalibration.apply();
        for (double half : new double[] {0.0325, 0.015}) {
            for (long seed = 5151L; seed <= 5190L; seed++) {
                AutonomySim.Run a = AutonomySim.autonomous(seed, AutonomySim.Arena.NONE, KineticPort.NONE,
                        new StepMeter(null, 40_000), true, AutonomySim.Stack.RULES_WEBCAM);
                play("PAIR", a.run, seed, half);
                AutonomySim.restore();
            }
        }
        SimCalibration.restore();
    }

    @Test
    public void driverMatches() {
        SimCalibration.apply();
        for (double half : new double[] {0.0325, 0.015}) {
            for (long seed = 5151L; seed <= 5170L; seed++) {
                play("DRIVE-score", Scenarios.teleopAutoScoreSolo(seed, KineticPort.NONE), seed, half);
                play("DRIVE-manual", Scenarios.teleopManual(seed, KineticPort.NONE), seed, half);
            }
        }
        SimCalibration.restore();
    }
}
