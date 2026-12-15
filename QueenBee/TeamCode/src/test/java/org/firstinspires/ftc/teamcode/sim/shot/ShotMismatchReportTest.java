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
 * The nightly mismatch report (TEST-PLAN.md 6.10 {@code shots-mismatch}; M4-PLAN.md 6): no gate. The still grid in the
 * {@link ShotTruthWorld.Kind#MISMATCH} world (Cd 0.60, CL -0.05, eta -3%, mass +4%, air +3%, with drift), with the
 * oracle (what perfect knowledge can do there) and, once {@code ShotSimGate.WIRED}, the robot's solver (what the robot
 * does with its wrong model: its make rate, refusals, and P(make) calibration), plus the CELL restitution sweep (the
 * oracle's make rate at e 0.20 to 0.60, the capture sensitivity of {@link ShotTruthWorld#COR_CELL}). Written to
 * {@code build/reports/shot-sim/shots-mismatch.md}. The PR set runs a few shots so the report code stays working.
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

        if (ShotSimGate.WIRED) {
            ShotTruthWorld w2 = new ShotTruthWorld(ShotTruthWorld.Kind.MISMATCH, 7001L,
                    ShotTruthWorld.RobotValues.fromRobot());
            ShotRig rig2 = new ShotRig(w2);
            ShotPolicy solver = ShotScenarios.solverPolicy(rig2);
            if (solver != null) {
                ShotMonteCarlo s = ShotScenarios.runStill("shots-mismatch-solver", rig2, solver, perPiece);
                s.write("shots-mismatch: solver policy in the mismatch world, seed 7001.");
                sb.append(line("solver, mismatch world", s));
                sb.append("\nSolver P(make) calibration:\n\n").append(s.calibrationMarkdown()).append('\n');
            }
        } else {
            sb.append("Solver: not wired yet (ShotSimGate.WIRED false).\n");
        }

        sb.append("\n## CELL restitution sweep (oracle, nominal world)\n\n| e | attempts | made | make rate |\n"
                + "|---|---|---|---|\n");
        for (double e : new double[] {0.20, 0.30, 0.40, 0.50, 0.60}) {
            ShotTruthWorld we = new ShotTruthWorld(ShotTruthWorld.Kind.NOMINAL, 7002L,
                    ShotTruthWorld.RobotValues.fromRobot());
            we.corCell = e;
            ShotRig re = new ShotRig(we);
            ShotMonteCarlo m = ShotScenarios.runStill("cor-sweep", re, new OraclePolicy(re), nightly ? 36 : 6);
            sb.append(String.format(Locale.ROOT, "| %.2f | %d | %d | %.3f |%n", e, m.count(), m.made(),
                    m.makeRateOfAll()));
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
