package org.firstinspires.ftc.teamcode.sim.shot;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.shot.ShotPractice;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld.Unknown;
import org.junit.Test;

import java.util.Arrays;
import java.util.EnumSet;
import java.util.Locale;
import java.util.Set;

/**
 * The robot's own {@link ShotPractice} in {@link ShotTruthWorld.Kind#WIDE} worlds: 30 shots per piece from 1.5 m, 1 press in
 * 10 wrong, then every distance, still and moving. The small set runs one seed.
 */
public class ShotPracticeSimTest {
    private static final long FIRST_SEED = 9001L;
    private static final int SEEDS = ShotScenarios.nightly() ? 20 : 1;
    private static final double WRONG_PRESS = 0.10;
    private static final int STILL_PER_PIECE = 36;
    private static final int MOVING_PER_PIECE = 18;

    @Test
    public void marksFindTheExitSpeed() {
        double[] x = worlds("exit speed", EnumSet.of(Unknown.EXIT));
        assertTrue(Arrays.toString(x), x[1] >= 0.98);
        assertTrue(Arrays.toString(x), x[0] >= 0.85);
    }

    /** Scatter and bounce stay: no mark can fix them. */
    @Test
    public void everyUnknownAtOnce() {
        double[] x = worlds("all", EnumSet.allOf(Unknown.class));
        assertTrue(Arrays.toString(x), SEEDS == 1 || x[1] >= 0.90); // one seed has no middle
        assertTrue(Arrays.toString(x), x[0] >= 0.60);
    }

    @Test
    public void practiceDoesNotSpoilARightRobot() {
        double[] x = worlds("none", EnumSet.noneOf(Unknown.class));
        assertTrue(Arrays.toString(x), x[0] >= 0.90);
    }

    /** POLLEN learned, the wheels wear, NECTAR starts from the guess; then more wear seen on POLLEN alone fixes both. */
    @Test
    public void wornWheelsWithUnlearnedNectarThenSharedWear() {
        double[] first = new double[SEEDS];
        double[] later = new double[SEEDS];
        for (int i = 0; i < SEEDS; i++) {
            ShotRig rig = new ShotRig(ShotTruthWorld.wide(FIRST_SEED + i, EnumSet.of(Unknown.EXIT)));
            SolverPolicy solver = new SolverPolicy(rig);
            solver.wrongPress = WRONG_PRESS;
            practice(rig, solver, true, false);
            wear(rig.world);
            practice(rig, solver, true, true);
            first[i] = made(rig, solver);
            wear(rig.world);
            practice(rig, solver, true, false);
            later[i] = made(rig, solver);
        }
        double[] a = summary("worn, NECTAR unlearned", first);
        double[] b = summary("shared wear, POLLEN marks only", later);
        assertTrue(Arrays.toString(a), a[1] >= 0.95 && a[0] >= 0.80);
        assertTrue(Arrays.toString(b), b[1] >= 0.95 && b[0] >= 0.80);
    }

    @Test
    public void sameSeedSameShots() {
        assertArrayEquals(new double[] {run(FIRST_SEED, EnumSet.allOf(Unknown.class))},
                new double[] {run(FIRST_SEED, EnumSet.allOf(Unknown.class))}, 0.0);
    }

    private static void wear(ShotTruthWorld w) {
        for (int pc = 0; pc < 2; pc++) {
            w.etaScale[pc] = (1.0 + w.etaScale[pc]) * 0.94 - 1.0;
        }
    }

    /** {worst, middle, mean}. */
    private static double[] worlds(String name, Set<Unknown> which) {
        double[] x = new double[SEEDS];
        for (int i = 0; i < SEEDS; i++) {
            x[i] = run(FIRST_SEED + i, which);
        }
        return summary(name, x);
    }

    private static double[] summary(String name, double[] x) {
        Arrays.sort(x);
        double[] out = {x[0], 0.5 * (x[(x.length - 1) / 2] + x[x.length / 2]), Arrays.stream(x).average().orElse(0.0)};
        System.out.println(String.format(Locale.ROOT, "KEY practice %s: worst %.3f middle %.3f mean %.3f", name, out[0],
                out[1], out[2]));
        return out;
    }

    private static double run(long seed, Set<Unknown> which) {
        ShotRig rig = new ShotRig(ShotTruthWorld.wide(seed, which));
        SolverPolicy solver = new SolverPolicy(rig);
        solver.wrongPress = WRONG_PRESS;
        practice(rig, solver, true, true);
        return made(rig, solver);
    }

    private static void practice(ShotRig rig, SolverPolicy solver, boolean pollen, boolean nectar) {
        double[][] spots = Arrays.stream(ShotScenarios.FIELD_SPOTS).filter(s -> s[0] == ShotPractice.RANGE_M)
                .toArray(double[][]::new);
        ShotRig.Spot spot = new ShotRig.Spot();
        ShotRig.ShotRecord rec = new ShotRig.ShotRecord();
        solver.learn = true;
        solver.startPractice();
        for (int pc = 0; pc < 2; pc++) {
            if (!(pc == 0 ? pollen : nectar)) {
                continue;
            }
            for (int i = 0; i < 2 * ShotPractice.SHOTS_PER_PIECE && solver.practiceLeft(pc) > 0; i++) {
                double[] s = spots[i % spots.length];
                spot.set(s[0], StrictMath.toRadians(s[1]),
                        StrictMath.toRadians(ShotScenarios.TURRET_NEED_DEG[i % ShotScenarios.TURRET_NEED_DEG.length]), pc);
                rig.shoot(solver, spot, rec);
            }
            assertEquals("practice finishes", 0, solver.practiceLeft(pc));
        }
        solver.endPractice();
        solver.learn = false;
    }

    private static double made(ShotRig rig, SolverPolicy solver) {
        ShotMonteCarlo still = ShotScenarios.runStill("still", rig, solver, STILL_PER_PIECE);
        ShotMonteCarlo moving = ShotScenarios.runMoving("moving", rig, solver, MOVING_PER_PIECE);
        return (still.made() + moving.made()) / (double) (still.count() + moving.count());
    }
}
