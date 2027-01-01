package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.drive.LegEnd;
import org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun;
import org.junit.Assume;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

import java.util.Arrays;
import java.util.EnumSet;
import java.util.Locale;

/**
 * A report, not a check: one drawn value at a time over the TeleOp match and drive-square scenarios, 20 seeds each,
 * worst and middle seed. Runs only when the {@code TESTS} variable names it (the filter input of the Sims workflow).
 */
public class PowerRankingTest {
    private static final int SEEDS = 20;

    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    @Test
    public void rankTheDrawnValues() {
        Assume.assumeTrue("set TESTS to run the report", String.valueOf(System.getenv("TESTS")).contains("PowerRanking"));
        report("nominal", EnumSet.noneOf(SimDraw.class));
        for (SimDraw d : SimDraw.values()) {
            report(d.name(), EnumSet.of(d));
        }
        report("all", EnumSet.allOf(SimDraw.class));
    }

    private static void report(String what, EnumSet<SimDraw> draws) {
        match(what, "auto-score", draws, false);
        match(what, "manual", draws, true);
        square(what, draws);
    }

    private static void match(String what, String name, EnumSet<SimDraw> draws, boolean manual) {
        double[] points = new double[SEEDS];
        double[] made = new double[SEEDS];
        double[] minVolts = new double[SEEDS];
        int errors = 0;
        for (int i = 0; i < SEEDS; i++) {
            long seed = (manual ? 5201L : 5101L) + i;
            final double[] low = {99.0};
            try {
                SimWorld.Options o = Scenarios.teleopOptions(seed);
                o.draws = draws;
                TeleOpRun run = Scenarios.teleop("rank-" + what + "-" + name + "-" + seed, seed, o,
                        manual ? DriverPolicy.manualPresets(2)
                                : DriverPolicy.parkAt(DriverPolicy.collectThenScore("AUTO_SCORE", 2), 20.0),
                        false, 2, KineticPort.NONE);
                Scenarios.teleopLayout(run);
                run.perLoop(() -> low[0] = Math.min(low[0], run.world.batteryVolts()));
                run.init(Scenarios.TELEOP_INIT_S);
                run.start();
                run.playToEnd();
                points[i] = run.balls.referee().points();
                made[i] = run.balls.launcher().made;
            } catch (RuntimeException | AssertionError e) {
                errors++;
                System.out.println("RANK-ERROR " + what + " " + name + " seed " + seed + " " + e);
            }
            minVolts[i] = low[0];
            System.out.println(String.format(Locale.ROOT, "RANK-SEED %s %s %d points %.0f made %.0f minV %.2f", what,
                    name, seed, points[i], made[i], low[0]));
        }
        System.out.println(String.format(Locale.ROOT,
                "RANK %-13s %-10s points worst %.0f middle %.1f | made worst %.0f middle %.1f | min V worst %.2f middle %.2f"
                        + " | errors %d", what, name, worstLow(points), middle(points), worstLow(made), middle(made),
                worstLow(minVolts), middle(minVolts), errors));
    }

    private static void square(String what, EnumSet<SimDraw> draws) {
        double[] seconds = new double[SEEDS];
        double[] offM = new double[SEEDS];
        int timedOut = 0;
        for (int i = 0; i < SEEDS; i++) {
            SimWorld.Options o = new SimWorld.Options().seed(11L + i);
            o.draws = draws;
            LegEnd.State[] legs = new LegEnd.State[4];
            Scenarios.PedroRun run = Scenarios.driveSquare(o, SimTiming.Mode.CHARGED, new SimKineticPort(), legs);
            for (LegEnd.State s : legs) {
                timedOut += s == LegEnd.State.ARRIVED ? 0 : 1;
            }
            SimChassis c = run.runner.world.chassis;
            seconds[i] = run.runner.world.nowS();
            offM[i] = Math.hypot(c.xM - Scenarios.SQUARE_X0, c.yM - Scenarios.SQUARE_Y0);
        }
        System.out.println(String.format(Locale.ROOT,
                "RANK %-13s square     seconds worst %.2f middle %.2f | end error m worst %.3f middle %.3f"
                        + " | legs not arrived %d of %d", what, worstHigh(seconds), middle(seconds), worstHigh(offM),
                middle(offM), timedOut, 4 * SEEDS));
    }

    private static double middle(double[] v) {
        double[] s = v.clone();
        Arrays.sort(s);
        return (s[(s.length - 1) / 2] + s[s.length / 2]) / 2.0;
    }

    private static double worstLow(double[] v) {
        double[] s = v.clone();
        Arrays.sort(s);
        return s[0];
    }

    private static double worstHigh(double[] v) {
        double[] s = v.clone();
        Arrays.sort(s);
        return s[s.length - 1];
    }
}
