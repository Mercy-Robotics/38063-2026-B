package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Exact transactions per state (TEST-PLAN.md 3.4, ARCHITECTURE.md 5.4; M1 cases INIT, IDLE, DRIVING_QUIET). Each case
 * runs the real {@code Robot} on {@code SimParts} (the robot's own {@code OutputCache}, {@code I2cSchedule},
 * {@code LinkWatch}, and {@code SlowWriteQueue}), 150 warm-up loops, then counts one 150-loop window (the paced reads
 * repeat every 150 loops) per {@link TxKind}. The counts must equal {@code budget/tx-golden.json} exactly, and the
 * average per loop must stay under the case's ceiling. Updating the golden file needs {@code -PupdateTxGolden="reason"}
 * (passed to the test JVM as {@code qb.updateTxGolden}); the reason is written into the file.
 *
 * <p>M1 note: no turret or flywheel controller exists yet (M5), so DRIVING_QUIET is Pedro driving with every
 * mechanism at its safe output.
 */
public class TxBudgetTest {
    static final int WARM_UP = 150;
    static final int WINDOW = 150;
    static final String GOLDEN = "budget/tx-golden.json";
    static final Map<String, Double> CEILING = new LinkedHashMap<>();

    static {
        CEILING.put("INIT", 3.5);
        CEILING.put("IDLE", 5.5);
        CEILING.put("DRIVING_QUIET", 10.5);
    }

    @Test
    public void initIdleAndDrivingQuietMatchTheGoldenCounts() throws IOException {
        Map<String, long[]> counts = new LinkedHashMap<>();
        counts.put("INIT", run("INIT"));
        counts.put("IDLE", run("IDLE"));
        counts.put("DRIVING_QUIET", run("DRIVING_QUIET"));

        StringBuilder report = new StringBuilder();
        for (Map.Entry<String, long[]> e : counts.entrySet()) {
            long total = 0;
            for (long n : e.getValue()) {
                total += n;
            }
            double avg = total / (double) WINDOW;
            report.append(e.getKey()).append(' ').append(String.format(java.util.Locale.ROOT, "%.3f", avg))
                    .append(" per loop ").append(json(e.getValue())).append('\n');
            assertTrue(e.getKey() + " averages " + avg + " transactions per loop, over the ceiling "
                    + CEILING.get(e.getKey()), avg <= CEILING.get(e.getKey()));
        }
        System.out.print("TX-BUDGET\n" + report);

        File golden = new File(SimFiles.testResources(), GOLDEN);
        String reason = System.getProperty("qb.updateTxGolden", "");
        if (!reason.isEmpty()) {
            write(golden, reason, counts);
            return;
        }
        if (!golden.isFile()) {
            fail("no " + GOLDEN + "; run with -PupdateTxGolden=\"reason\". Counts:\n" + report);
        }
        Map<String, Map<String, Long>> want = parse(SimFiles.read(golden));
        StringBuilder diff = new StringBuilder();
        for (Map.Entry<String, long[]> e : counts.entrySet()) {
            Map<String, Long> w = want.get(e.getKey());
            if (w == null) {
                diff.append(e.getKey()).append(": missing from the golden file\n");
                continue;
            }
            for (TxKind k : TxKind.values()) {
                long got = e.getValue()[k.ordinal()];
                long exp = w.containsKey(k.name()) ? w.get(k.name()) : 0L;
                if (got != exp) {
                    diff.append(e.getKey()).append(' ').append(k).append(": golden ").append(exp).append(", now ")
                            .append(got).append('\n');
                }
            }
        }
        assertEquals("transaction counts changed (update with -PupdateTxGolden=\"reason\")", "", diff.toString());
    }

    /** Runs one case and returns the window's count per kind, checking the per-loop rules on the way. */
    static long[] run(String which) {
        SimKineticPort kinetic = new SimKineticPort();
        SimWorld.Options o = new SimWorld.Options().seed(38063);
        MatchRunner r;
        switch (which) {
            case "INIT":
                r = Scenarios.initStill(o, SimTiming.Mode.IDEAL, kinetic);
                break;
            case "IDLE":
                r = Scenarios.idle(o, SimTiming.Mode.IDEAL, kinetic);
                break;
            default:
                r = Scenarios.driveQuiet(o, SimTiming.Mode.IDEAL, kinetic).runner;
                break;
        }
        TxCounter tx = r.parts.tx();
        for (int i = 0; i < WARM_UP; i++) {
            r.loop();
        }
        if (!"INIT".equals(which)) {
            assertEquals(which + " runs", MatchInputs.Phase.RUNNING, r.robot.inputs().match.phase);
        }
        long[] before = cumulative(tx);
        for (int i = 0; i < WINDOW; i++) {
            r.loop();
            assertEquals(which + ": no motor-current read in a match case", 0, tx.txOf(TxKind.CURRENT_READ));
            assertTrue(which + ": at most one slow write per loop", tx.txOf(TxKind.SLOW_WRITE) <= 1);
            // Minus the Pinpoint, and minus one for an IMU read (two transactions: the quaternion, then the rate).
            int paced = tx.txOf(TxKind.I2C_STATUS_POLL) + tx.txOf(TxKind.I2C_READ) - 1
                    - (r.robot.inputs().imu.fresh ? 1 : 0);
            assertTrue(which + ": at most one paced I2C read per loop (" + paced + ")", paced <= 1);
            assertEquals(which + ": two bulk reads per loop", 2, tx.txOf(TxKind.BULK));
        }
        if ("DRIVING_QUIET".equals(which)) {
            assertTrue("still driving through the window: v " + r.world.chassis.vForwardMps() + " at ("
                    + r.world.chassis.xM + ", " + r.world.chassis.yM + ")", r.world.chassis.vForwardMps() > 0.2);
        }
        long[] after = cumulative(tx);
        long[] d = new long[after.length];
        for (int i = 0; i < d.length; i++) {
            d[i] = after[i] - before[i];
        }
        return d;
    }

    private static long[] cumulative(TxCounter tx) {
        TxKind[] kinds = TxKind.values();
        long[] c = new long[kinds.length];
        for (TxKind k : kinds) {
            c[k.ordinal()] = tx.txCumulative(k);
        }
        return c;
    }

    private static String json(long[] c) {
        StringBuilder sb = new StringBuilder("{");
        TxKind[] kinds = TxKind.values();
        for (int i = 0; i < kinds.length; i++) {
            sb.append(i == 0 ? "" : ", ").append('"').append(kinds[i].name()).append("\": ").append(c[i]);
        }
        return sb.append('}').toString();
    }

    private static void write(File f, String reason, Map<String, long[]> counts) throws IOException {
        StringBuilder sb = new StringBuilder("{\n");
        sb.append("  \"reason\": \"").append(reason.replace("\\", "/").replace("\"", "'")).append("\",\n");
        sb.append("  \"window\": ").append(WINDOW).append(",\n");
        sb.append("  \"warmUp\": ").append(WARM_UP).append(",\n");
        sb.append("  \"cases\": {\n");
        int n = 0;
        for (Map.Entry<String, long[]> e : counts.entrySet()) {
            sb.append("    \"").append(e.getKey()).append("\": ").append(json(e.getValue()))
                    .append(++n < counts.size() ? ",\n" : "\n");
        }
        sb.append("  }\n}\n");
        f.getParentFile().mkdirs();
        Files.write(f.toPath(), sb.toString().getBytes(StandardCharsets.UTF_8));
    }

    /** Reads {@code "CASE": {"KIND": n, ...}} entries from the golden file's {@code cases} block. */
    static Map<String, Map<String, Long>> parse(String text) {
        Map<String, Map<String, Long>> out = new LinkedHashMap<>();
        int at = text.indexOf("\"cases\"");
        if (at < 0) {
            return out;
        }
        Matcher c = Pattern.compile("\"(\\w+)\"\\s*:\\s*\\{([^{}]*)}").matcher(text.substring(at));
        while (c.find()) {
            Map<String, Long> kinds = new LinkedHashMap<>();
            Matcher k = Pattern.compile("\"(\\w+)\"\\s*:\\s*(\\d+)").matcher(c.group(2));
            while (k.find()) {
                kinds.put(k.group(1), Long.parseLong(k.group(2)));
            }
            out.put(c.group(1), kinds);
        }
        return out;
    }
}
