package org.firstinspires.ftc.teamcode.sim.shot;

import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Locale;

import org.junit.Test;

/**
 * A report, not a gate: the still grid in the {@link ShotTruthWorld.Kind#MISMATCH} world with the oracle and the
 * robot's solver, plus the oracle's make rate over CELL restitution. Written to {@code
 * build/reports/shot-sim/shots-mismatch.md}. The small set runs a few shots so the report code stays working.
 */
public class ShotMismatchReportTest {
    @Test
    public void mismatchReport() throws IOException {
        boolean nightly = ShotScenarios.nightly();
        int perPiece = nightly ? 200 : 6;
        StringBuilder sb = new StringBuilder();
        sb.append("Set: ").append(nightly ? "nightly" : "pr").append(".\n\n");

        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.MISMATCH, 7001L,
                ShotTruthWorld.RobotValues.fromRobot());
        ShotRig rig = new ShotRig(w);
        ShotMonteCarlo oracle = ShotScenarios.runStill("shots-mismatch-oracle", rig, new OraclePolicy(rig), perPiece);
        oracle.write("shots-mismatch: oracle in the mismatch world, seed 7001.");
        sb.append(line("oracle, mismatch world", oracle));

        ShotTruthWorld w2 = new ShotTruthWorld(ShotTruthWorld.Kind.MISMATCH, 7001L,
                ShotTruthWorld.RobotValues.fromRobot());
        ShotRig rig2 = new ShotRig(w2);
        SolverPolicy solver = new SolverPolicy(rig2);
        ShotMonteCarlo s = ShotScenarios.runStill("shots-mismatch-solver", rig2, solver, perPiece);
        s.write("shots-mismatch: solver policy in the mismatch world, seed 7001.");
        sb.append(line("solver, mismatch world", s));
        sb.append("\nSolver P(make) calibration:\n\n").append(s.calibrationMarkdown()).append('\n');

        sb.append("\n## CELL restitution sweep (oracle, nominal world)\n\n| e | attempts | made | make rate |\n"
                + "|---|---|---|---|\n");
        for (double e : new double[] {0.20, 0.30, 0.40, 0.50, 0.60, 0.65, 0.70, 0.75}) {
            ShotTruthWorld we = new ShotTruthWorld(ShotTruthWorld.Kind.NOMINAL, 7002L,
                    ShotTruthWorld.RobotValues.fromRobot());
            we.corCell = e;
            ShotRig re = new ShotRig(we);
            ShotMonteCarlo m = ShotScenarios.runStill("cor-sweep", re, new OraclePolicy(re), nightly ? 36 : 6);
            sb.append(String.format(Locale.ROOT, "| %.2f | %d | %d | %.3f |%n", e, m.count(), m.made(),
                    m.makeRateOfAll()));
            System.out.printf(Locale.ROOT, "KEY CELL bounce %.2f: oracle makes %.3f%n", e, m.makeRateOfAll());
        }

        File dir = new File(ShotMonteCarlo.REPORT_DIR);
        if (!dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("cannot create " + dir);
        }
        File out = new File(dir, "shots-mismatch.md");
        try (Writer wr = new OutputStreamWriter(Files.newOutputStream(out.toPath()), StandardCharsets.UTF_8)) {
            wr.write("# Shot sim: shots-mismatch (report, no gate)\n\n" + sb);
        }
        System.out.println(sb);
        assertTrue(out.isFile());
    }

    private static String line(String what, ShotMonteCarlo mc) {
        return String.format(Locale.ROOT, "- %s: %d attempts, %d fired, %d made, %.3f of fired, %.3f of all.%n", what,
                mc.count(), mc.fired(), mc.made(), mc.makeRateOfFired(), mc.makeRateOfAll());
    }
}
