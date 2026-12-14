package org.firstinspires.ftc.teamcode.replay;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.io.BufferedReader;
import java.io.File;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

import org.firstinspires.ftc.teamcode.sim.GoldenRuns;
import org.firstinspires.ftc.teamcode.sim.SquareRoute;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.1 {@code DeterminismTest} (M1-PLAN.md 6.2, G20): the same seed gives the same log bytes twice in one
 * JVM and once in a freshly started JVM, and replaying {@code g00} with the real pacing changed (test-only wall-clock
 * sleeps between loops, 10x and 0.1x wall speed) gives the same decisions. The 0.1x pass covers the 30 loops around
 * the first path start (where Pedro's own timers start), so it costs 6 s instead of the whole log's 2 minutes.
 */
public class DeterminismTest {
    /** The loop period the golden runs at (s): 10x = 2 ms of wall time per loop, 0.1x = 200 ms. */
    static final double LOOP_S = 0.02;

    @Test
    public void sameSeedTwiceInOneJvmGivesTheSameBytes() throws Exception {
        String a = ReplayParityTest.sha256(GoldenRuns.g00().wpilog);
        String b = ReplayParityTest.sha256(GoldenRuns.g00().wpilog);
        assertEquals(a, b);
    }

    @Test
    public void aFreshJvmGivesTheSameBytes() throws Exception {
        String here = ReplayParityTest.sha256(GoldenRuns.g00().wpilog);
        String there = forkedHash();
        assertEquals("the same seed in a new JVM", here, there);
    }

    @Test
    public void replaySpeedChangesNoDecision() throws Exception {
        byte[] g = ReplayParityTest.golden();
        // The golden's first RUNNING loop is its INIT_LOOPS-th (0-based); the first leg starts START_LOOP loops later.
        int start = GoldenRuns.INIT_LOOPS + (int) SquareRoute.START_LOOP - 5;
        ReplayHarness.Result plain = ReplayHarness.replayG00(g, ReplayHarness.NONE);
        ReplayHarness.Result fast = ReplayHarness.replayG00(g, loop -> sleepS(LOOP_S / 10.0));
        ReplayHarness.Result slow = ReplayHarness.replayG00(g,
                loop -> sleepS(loop >= start && loop < start + 30 ? LOOP_S * 10.0 : 0.0));
        assertEquals(plain.difference, "", plain.difference);
        assertEquals(fast.difference, "", fast.difference);
        assertEquals(slow.difference, "", slow.difference);
        assertEquals("10x", plain.outputHash, fast.outputHash);
        assertEquals("0.1x", plain.outputHash, slow.outputHash);
    }

    private static void sleepS(double s) {
        if (s <= 0) {
            return;
        }
        try {
            long ms = (long) (s * 1000.0);
            int ns = (int) Math.round((s * 1000.0 - ms) * 1e6);
            Thread.sleep(ms, ns);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** Runs {@link Fork#main} in a new JVM on this test's classpath and returns the hash it prints. */
    private static String forkedHash() throws Exception {
        String java = System.getProperty("java.home") + File.separator + "bin" + File.separator + "java";
        File args = File.createTempFile("qb-determinism", ".args");
        args.deleteOnExit();
        String cp = System.getProperty("java.class.path");
        Files.write(args.toPath(), ("-cp\n\"" + cp.replace("\\", "\\\\") + "\"\n").getBytes(StandardCharsets.UTF_8));
        List<String> cmd = new ArrayList<>();
        cmd.add(java);
        cmd.add("@" + args.getAbsolutePath());
        cmd.add(Fork.class.getName());
        Process p = new ProcessBuilder(cmd).redirectErrorStream(true).start();
        StringBuilder out = new StringBuilder();
        String hash = null;
        try (BufferedReader r = new BufferedReader(new InputStreamReader(p.getInputStream(), StandardCharsets.UTF_8))) {
            String line;
            while ((line = r.readLine()) != null) {
                out.append(line).append('\n');
                if (line.startsWith(Fork.PREFIX)) {
                    hash = line.substring(Fork.PREFIX.length()).trim();
                }
            }
        }
        assertTrue("the fork finished", p.waitFor(120, TimeUnit.SECONDS));
        assertEquals("fork exit code; output:\n" + out, 0, p.exitValue());
        assertTrue("the fork printed a hash; output:\n" + out, hash != null);
        return hash;
    }

    /** The forked JVM's entry: makes {@code g00} and prints its hash. */
    public static final class Fork {
        static final String PREFIX = "G00-SHA256 ";

        public static void main(String[] args) throws Exception {
            System.out.println(PREFIX + ReplayParityTest.sha256(GoldenRuns.g00().wpilog));
        }
    }
}
