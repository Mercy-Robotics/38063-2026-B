package org.firstinspires.ftc.teamcode.replay;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.security.MessageDigest;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.logging.LogTestFiles;
import org.firstinspires.ftc.teamcode.sim.GoldenRuns;
import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.junit.Test;

/**
 * The M1 replay gate (TEST-PLAN.md 5.2, M1-PLAN.md 1 and 6.2, G1): the golden log {@code replay/g00-m1-square.wpilog},
 * replayed through today's {@code Robot} on {@code ReplayParts}, gives every output bit for bit
 * ({@code doubleToRawLongBits}-equal), the same {@code LoopContext}, and the same {@code /Shot/Solution} and
 * {@code /Shot/Fire} records in every loop. A difference means the code's
 * behavior changed: either a bug, or an intended change that regenerates the golden with
 * {@code -PupdateGolden=replay -PgoldenReason="why"} (the reason, size, loops, and hash go in
 * {@code replay/g00-m1-square.json}). The file stays 2 MB or less.
 */
public class ReplayParityTest {
    static final String GOLDEN = "replay/g00-m1-square.wpilog";
    static final String SIDECAR = "replay/g00-m1-square.json";
    static final int MAX_BYTES = 2 * 1024 * 1024;

    /** The golden bytes (regenerated first when {@code qb.updateGolden} is {@code replay}). */
    static synchronized byte[] golden() throws Exception {
        if (cached == null) {
            cached = loadOrMake();
        }
        return cached.clone();
    }

    private static byte[] cached;

    private static byte[] loadOrMake() throws Exception {
        File f = new File(SimFiles.testResources(), GOLDEN);
        if (LogTestFiles.updateGolden("replay")) {
            String reason = System.getProperty("qb.goldenReason", "");
            if (reason.isEmpty()) {
                fail("regenerating " + GOLDEN + " needs a reason: -PgoldenReason=\"why\"");
            }
            GoldenRuns.Run run = GoldenRuns.g00();
            f.getParentFile().mkdirs();
            Files.write(f.toPath(), run.wpilog);
            writeSidecar(new File(SimFiles.testResources(), SIDECAR), reason, run);
            return run.wpilog;
        }
        if (!f.isFile()) {
            fail("no " + GOLDEN + "; make it with -PupdateGolden=replay -PgoldenReason=\"why\"");
        }
        return Files.readAllBytes(f.toPath());
    }

    private static void writeSidecar(File f, String reason, GoldenRuns.Run run) throws Exception {
        String json = "{\n"
                + "  \"reason\": \"" + reason.replace("\\", "\\\\").replace("\"", "\\\"") + "\",\n"
                + "  \"mode\": \"" + GoldenRuns.MODE + "\",\n"
                + "  \"seed\": " + GoldenRuns.G00_SEED + ",\n"
                + "  \"timing\": \"CHARGED\",\n"
                + "  \"loops\": " + run.loops + ",\n"
                + "  \"bytes\": " + run.wpilog.length + ",\n"
                + "  \"sha256\": \"" + sha256(run.wpilog) + "\",\n"
                + "  \"squareDone\": " + run.squareDone + ",\n"
                + "  \"legEnds\": [\"" + String.join("\", \"", run.legEnds) + "\"],\n"
                + "  \"endTruthM\": [" + String.format(Locale.ROOT, "%.4f, %.4f, %.4f", run.endTruth[0],
                run.endTruth[1], run.endTruth[2]) + "]\n"
                + "}\n";
        Files.write(f.toPath(), json.getBytes(StandardCharsets.UTF_8));
    }

    static String sha256(byte[] b) throws Exception {
        return ReplayHarness.hex(MessageDigest.getInstance("SHA-256").digest(b));
    }

    static String sidecar() throws IOException {
        return new String(Files.readAllBytes(new File(SimFiles.testResources(), SIDECAR).toPath()),
                StandardCharsets.UTF_8);
    }

    @Test
    public void aSeedCallDuringReplayIsIgnored() throws Exception {
        // The seed is a logged input: a replay takes it from the log, so a stray seedPose in the wiring changes nothing.
        byte[] g = golden();
        ReplayHarness.Result r = ReplayHarness.replay(g, org.firstinspires.ftc.teamcode.logging.LogMetadata.World.SIM,
                GoldenRuns.hooks(org.firstinspires.ftc.teamcode.core.KineticPort.NONE, null),
                robot -> robot.seedPose(0.95, 0.9, 0.0), ReplayHarness.NONE);
        assertEquals("first difference", "", r.difference);
    }

    @Test
    public void theGoldenLogReplaysBitForBit() throws Exception {
        byte[] g = golden();
        ReplayHarness.Result r = ReplayHarness.replayG00(g, ReplayHarness.NONE);
        System.out.println("REPLAY-PARITY g00: " + r.loops + " loops, outputs sha256 " + r.outputHash);
        assertEquals("first difference", "", r.difference);
        assertEquals("the whole golden is valid", "", r.validity);
        assertEquals(r.validLoops, r.loops);
        assertTrue("the golden has INIT, the square, and STOP", r.loops > GoldenRuns.INIT_LOOPS + 200);
    }

    @Test
    public void theGoldenIsSmallAndMatchesItsRecord() throws Exception {
        byte[] g = golden();
        assertTrue(GOLDEN + " is " + g.length + " bytes (2 MB at most)", g.length <= MAX_BYTES);
        String side = sidecar();
        assertTrue(SIDECAR + " names the golden's hash (regenerate both together)",
                side.contains("\"sha256\": \"" + sha256(g) + "\""));
        assertTrue(SIDECAR + " carries a reason", side.matches("(?s).*\"reason\": \"[^\"]+\".*"));
        assertTrue("the golden drove the whole square", side.contains("\"squareDone\": true"));
    }

    @Test
    public void theShotRecordsAreCompared() throws Exception {
        byte[] g = golden();
        org.firstinspires.ftc.teamcode.io.replay.ReplayLog log = org.firstinspires.ftc.teamcode.io.replay.ReplayLog
                .parse(g, org.firstinspires.ftc.teamcode.logging.LogSchema.standard(
                        org.firstinspires.ftc.teamcode.logging.LogMetadata.World.SIM));
        int last = log.loops() - 1;
        assertTrue("the golden logs /Shot/Solution", log.shot(last, 0) != null);
        assertTrue("the golden logs /Shot/Fire", log.shot(last, 1) != null);
        // The fire-gate record changed after the shot step (an unused high bit, so no output moves): replay names it.
        org.firstinspires.ftc.teamcode.drive.DriveStep square =
                GoldenRuns.hooks(org.firstinspires.ftc.teamcode.core.KineticPort.NONE, null).drive;
        org.firstinspires.ftc.teamcode.drive.DriveStep changed = (in, state, ctx, out) -> {
            square.step(in, state, ctx, out);
            state.fire.blocking ^= 1L << 62;
        };
        ReplayHarness.Result r = ReplayHarness.replay(g, org.firstinspires.ftc.teamcode.logging.LogMetadata.World.SIM,
                new org.firstinspires.ftc.teamcode.RobotHooks().withDrive(changed), null, ReplayHarness.NONE);
        assertFalse("a changed fire-gate record must be reported", r.matched());
        assertTrue(r.difference, r.difference.contains("/Shot/Fire"));
    }

    @Test
    public void aChangedOutputIsFoundAndNamed() throws Exception {
        byte[] g = golden();
        // Replay with a changed decision: the square's drive step, then a tiny extra power on one wheel once it drives.
        org.firstinspires.ftc.teamcode.drive.DriveStep square =
                GoldenRuns.hooks(org.firstinspires.ftc.teamcode.core.KineticPort.NONE, null).drive;
        org.firstinspires.ftc.teamcode.drive.DriveStep changed = (in, state, ctx, out) -> {
            square.step(in, state, ctx, out);
            if (out.source == org.firstinspires.ftc.teamcode.io.DriveOutputs.Source.PEDRO) {
                out.set(org.firstinspires.ftc.teamcode.io.DriveOutputs.FL,
                        out.power(org.firstinspires.ftc.teamcode.io.DriveOutputs.FL) + 1e-6, out.source);
            }
        };
        ReplayHarness.Result r = ReplayHarness.replay(g, org.firstinspires.ftc.teamcode.logging.LogMetadata.World.SIM,
                new org.firstinspires.ftc.teamcode.RobotHooks().withDrive(changed), null, ReplayHarness.NONE);
        assertFalse("a changed decision must be reported", r.matched());
        assertTrue(r.difference, r.difference.contains("Outputs/Drive"));
        assertTrue(r.difference, r.difference.contains("replayed") && r.difference.contains("logged"));
        assertTrue(r.difference, r.difference.contains("last input changes"));
    }
}
