package org.firstinspires.ftc.teamcode.sim.shot;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld.Unknown;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.Locale;
import java.util.Set;

/**
 * What each unmeasured value costs: the shipped robot in {@link ShotTruthWorld.Kind#WIDE} worlds, straight from the box
 * and after shot practice. The ranking is the measuring list for the real robot, in {@code
 * build/reports/shot-sim/shots-unknowns.md}. The small set runs one seed.
 */
public class ShotUnknownsReportTest {
    private static final long FIRST_SEED = 9001L;
    private static final int SEEDS = ShotScenarios.nightly() ? 20 : 1;
    private static final int PRACTICE_PER_PIECE = 60;
    private static final int STILL_PER_PIECE = 36;
    /** One round of the moving grid's six motions. */
    private static final int MOVING_PER_PIECE = 18;

    @Test
    public void everyUnknownAloneAndTogether() throws IOException {
        StringBuilder sb = new StringBuilder(String.format(Locale.ROOT, "# Shots lost to unmeasured values%n%n%d seeds, made of "
                + "all tries, still and moving. Practice: %d shots per piece with the trims learning, then frozen.%n%n"
                + "| wrong value | box mean | box middle | box worst | practiced mean | practiced middle | practiced worst |%n"
                + "|---|---|---|---|---|---|---|%n", SEEDS, PRACTICE_PER_PIECE));
        double[] nominal = row(sb, "none", EnumSet.noneOf(Unknown.class));
        for (Unknown u : Unknown.values()) {
            row(sb, u.name(), EnumSet.of(u));
        }
        double[] all = row(sb, "all", EnumSet.allOf(Unknown.class));
        File dir = new File(ShotMonteCarlo.REPORT_DIR);
        assertTrue(dir.isDirectory() || dir.mkdirs());
        Files.write(new File(dir, "shots-unknowns.md").toPath(), sb.toString().getBytes(StandardCharsets.UTF_8));
        assertTrue(sb.toString(), nominal[2] >= 0.90);
        assertTrue(sb.toString(), all[4] >= 0.90); // the middle world once practiced
        assertTrue(sb.toString(), all[5] >= 0.60); // and the worst
    }

    @Test
    public void sameSeedSameShots() {
        assertArrayEquals(run(FIRST_SEED, EnumSet.allOf(Unknown.class)), run(FIRST_SEED, EnumSet.allOf(Unknown.class)), 0.0);
    }

    /** The robot's tuning must not reach the truth. */
    @Test
    public void tuningTheRobotLeavesTheTruth() {
        double eta = QbTuning.Shot.ETA0_POLLEN;
        double alpha = QbTuning.Shot.DALPHA_POLLEN_DEG;
        double release = QbTuning.Shot.CMD_TO_RELEASE_POLLEN_S;
        try {
            double[] before = truth();
            QbTuning.Shot.ETA0_POLLEN = 0.9;
            QbTuning.Shot.DALPHA_POLLEN_DEG = 3.0;
            QbTuning.Shot.CMD_TO_RELEASE_POLLEN_S = 0.3;
            assertArrayEquals(before, truth(), 0.0);
        } finally {
            QbTuning.Shot.ETA0_POLLEN = eta;
            QbTuning.Shot.DALPHA_POLLEN_DEG = alpha;
            QbTuning.Shot.CMD_TO_RELEASE_POLLEN_S = release;
        }
    }

    private static double[] truth() {
        ShotRig rig = new ShotRig(ShotTruthWorld.wide(FIRST_SEED, EnumSet.allOf(Unknown.class)));
        ShotTruthWorld w = rig.world;
        return new double[] {w.robot.eta(0, 7.0, 3.9), w.dAlphaRad[0], rig.nominalTauS(0), w.feedMps(0.0),
                rig.launch.slipFactor(w, 0)};
    }

    /** One line: {mean, middle, worst} from the box, then after practice. */
    private static double[] row(StringBuilder sb, String name, Set<Unknown> which) {
        double[][] x = new double[2][SEEDS];
        for (int i = 0; i < SEEDS; i++) {
            double[] r = run(FIRST_SEED + i, which);
            x[0][i] = r[0];
            x[1][i] = r[1];
        }
        double[] out = new double[6];
        for (int k = 0; k < 2; k++) {
            Arrays.sort(x[k]);
            out[3 * k] = Arrays.stream(x[k]).average().orElse(Double.NaN);
            out[3 * k + 1] = 0.5 * (x[k][(SEEDS - 1) / 2] + x[k][SEEDS / 2]);
            out[3 * k + 2] = x[k][0];
        }
        String line = String.format(Locale.ROOT, "| %s | %.3f | %.3f | %.3f | %.3f | %.3f | %.3f |", name, out[0], out[1],
                out[2], out[3], out[4], out[5]);
        sb.append(line).append('\n');
        System.out.println("KEY unknown " + line);
        return out;
    }

    /** Made of all tries: {from the box, after practice}. */
    private static double[] run(long seed, Set<Unknown> which) {
        double[] out = new double[2];
        for (int k = 0; k < 2; k++) {
            ShotRig rig = new ShotRig(ShotTruthWorld.wide(seed, which));
            SolverPolicy solver = new SolverPolicy(rig);
            if (k == 1) {
                solver.calibrating = true;
                ShotScenarios.runStill("practice", rig, solver, PRACTICE_PER_PIECE);
            }
            solver.learn = false;
            ShotMonteCarlo still = ShotScenarios.runStill("still", rig, solver, STILL_PER_PIECE);
            ShotMonteCarlo moving = ShotScenarios.runMoving("moving", rig, solver, MOVING_PER_PIECE);
            assertEquals(2 * (STILL_PER_PIECE + MOVING_PER_PIECE), still.count() + moving.count());
            out[k] = (still.made() + moving.made()) / (double) (still.count() + moving.count());
        }
        return out;
    }
}
