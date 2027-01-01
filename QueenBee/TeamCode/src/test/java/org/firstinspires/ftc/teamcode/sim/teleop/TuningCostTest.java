package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.junit.After;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * What one tuning error costs: balls made in our CELL over an AUTO_SCORE and a MANUAL match per seed, with that value
 * alone off by its full range, against PERFECT on the same seeds. The largest cost is measured first on the real robot.
 * Lines starting TUNECOST reach the CI log. The shovel feedback volts are left out: with them set the shovel faults
 * before the first shot, so no match can price them.
 */
public class TuningCostTest {
    static final int SEEDS = MatchRunner.seeds(1, 20);
    static final long SEED0 = 5101L;

    @After
    public void restore() {
        SimCalibration.restore();
    }

    /** Balls made per seed, both matches; {@code set} writes the tuning for a seed. */
    private static int[] made(java.util.function.LongConsumer set) {
        int[] out = new int[SEEDS];
        for (int i = 0; i < SEEDS; i++) {
            for (int manual = 0; manual < 2; manual++) {
                set.accept(SEED0 + i);
                SimCalibration.wallLasers();
                TeleOpRun run = manual == 0 ? Scenarios.teleopAutoScoreSolo(SEED0 + i, KineticPort.NONE)
                        : Scenarios.teleopManual(SEED0 + 100 + i, KineticPort.NONE);
                run.init(Scenarios.TELEOP_INIT_S);
                run.start();
                run.playToEnd();
                out[i] += run.balls.launcher().made;
                SimCalibration.restore();
            }
        }
        return out;
    }

    /** Mean loss against {@code base}, its standard error, and the worst and middle seed. */
    private static double[] cost(int[] base, int[] got) {
        double mean = 0.0;
        double sq = 0.0;
        for (int i = 0; i < base.length; i++) {
            double d = base[i] - got[i];
            mean += d / base.length;
            sq += d * d / base.length;
        }
        double se = base.length > 1 ? Math.sqrt(Math.max(0.0, sq - mean * mean) / (base.length - 1)) : Double.NaN;
        int[] s = got.clone();
        Arrays.sort(s);
        return new double[] {mean, se, s[0], s[s.length / 2]};
    }

    private static String row(String name, int[] base, int[] got) {
        double[] c = cost(base, got);
        return String.format(Locale.ROOT, "TUNECOST %-28s lost %+.2f (se %.2f) worst %.0f middle %.0f", name, c[0],
                c[1], c[2], c[3]);
    }

    @Test
    public void rankEachSingleTuningError() {
        int[] base = made(seed -> SimCalibration.apply(SimCalibration.Mode.PERFECT, seed));
        System.out.println(row("PERFECT", base, base) + " seeds " + SEEDS);
        System.out.println(row("BENCH", base, made(seed -> SimCalibration.apply(SimCalibration.Mode.BENCH, seed))));
        List<double[]> worst = new ArrayList<>();
        for (SimCalibration.Value v : SimCalibration.Value.values()) {
            if (v == SimCalibration.Value.SHOVEL_FB_V_STOW || v == SimCalibration.Value.SHOVEL_FB_V_INSERT) {
                continue;
            }
            double loss = -Double.MAX_VALUE;
            for (double share : new double[] {-1.0, 1.0}) {
                int[] got = made(seed -> SimCalibration.applyOneOff(v, share));
                System.out.println(row(v + (share < 0 ? " -" : " +") + v.range, base, got));
                loss = Math.max(loss, cost(base, got)[0]);
            }
            worst.add(new double[] {v.ordinal(), loss});
        }
        worst.sort(Comparator.comparingDouble((double[] w) -> -w[1]));
        for (int i = 0; i < worst.size(); i++) {
            System.out.println(String.format(Locale.ROOT, "TUNECOST RANK %2d %-20s %+.2f balls", i + 1,
                    SimCalibration.Value.values()[(int) worst.get(i)[0]], worst.get(i)[1]));
        }
        assertTrue("PERFECT scores nothing, so no cost can show", Arrays.stream(base).sum() > 0);
    }
}
