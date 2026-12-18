package org.firstinspires.ftc.teamcode.sim.autonomy;

import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import java.util.Arrays;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.budget.HubFactor;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.junit.AfterClass;
import org.junit.BeforeClass;
import org.junit.Test;

/**
 * AUTONOMY.md 12 (lane C acceptance): the autonomous TeleOp adds under 0.3 ms on the hub to steps 7 (the request
 * source: {@code DriverIntent}, the override, the planner hand-off, the task runner) and 10 (the drive: the
 * {@code NavDriveStep} follower, the path request copy, the rule avoider), and allocates nothing there once warm.
 * <ul>
 *   <li><b>Time:</b> the p95 of steps 7 plus 10 over a full 120 s autonomous match, minus the same p95 with
 *   {@code Autonomy.ENABLED} off (the plain TeleOp program, the same wiring, the sticks idle), times
 *   {@link HubFactor} (family OTHER), under 0.3 ms. The path jobs run on the worker (inline at step 12 in the sim),
 *   not in these steps. {@code qb.timing}: {@code strict}, {@code ci} (3x), {@code report} (never fails), as
 *   {@code CpuBudgetTest}; the best of {@link #PASSES} matches counts.</li>
 *   <li><b>Allocation:</b> after a warm match in the same JVM, the loops whose steps 7 and 10 allocated anything over a
 *   second full match: at most {@link #MAX_ALLOC_LOOPS} (the desktop JIT can allocate once while it recompiles; a
 *   per-loop allocation shows in thousands of loops).</li>
 * </ul>
 */
public class AutonomyLoopBudgetTest {
    static final double HUB_MS = 0.3;
    static final int PASSES = 2;
    static final int MAX_ALLOC_LOOPS = 3;
    static final long SEED = 5101L;
    static final int MAX_LOOPS = 40_000;

    @BeforeClass
    public static void calibrate() {
        SimCalibration.apply();
    }

    @AfterClass
    public static void restore() {
        AutonomySim.restore();
        SimCalibration.restore();
    }

    private static StepMeter match(boolean enabled, AllocMeter alloc) {
        StepMeter m = new StepMeter(alloc, MAX_LOOPS);
        AutonomySim.Run r = AutonomySim.autonomous(SEED, AutonomySim.Arena.PARTNER_AND_DEFENDER, KineticPort.NONE, m,
                enabled);
        r.run.init(Scenarios.TELEOP_INIT_S);
        m.arm();
        r.run.start();
        r.run.playToEnd();
        AutonomySim.restore();
        return m;
    }

    private static long p95(StepMeter m) {
        long[] s = Arrays.copyOf(m.ns, m.loops);
        Arrays.sort(s);
        return s.length == 0 ? 0L : s[Math.min(s.length - 1, (int) (s.length * 0.95))];
    }

    @Test
    public void stepsSevenAndTenStayInsideTheAddedBudget() {
        String mode = System.getProperty("qb.timing", "strict");
        double margin = "ci".equals(mode) ? 3.0 : 1.0;
        HubFactor f = HubFactor.load();
        double factor = f.f(HubFactor.Family.OTHER);
        match(true, null);
        match(false, null);
        long best = Long.MAX_VALUE;
        long onP95 = 0L;
        long offP95 = 0L;
        for (int pass = 0; pass < PASSES; pass++) {
            long on = p95(match(true, null));
            long off = p95(match(false, null));
            if (on - off < best) {
                best = on - off;
                onP95 = on;
                offP95 = off;
            }
        }
        double addedHubMs = Math.max(0L, best) * factor / 1e6;
        System.out.println(String.format(Locale.ROOT, "AUTONOMY-CPU steps 7+10 p95: autonomous %.1f us, plain %.1f us,"
                + " added %.1f us laptop, %.3f ms hub est (x%.1f, %s), limit %.3f ms (%s)", onP95 / 1e3, offP95 / 1e3,
                best / 1e3, addedHubMs, factor, f.source, HUB_MS * margin, mode));
        if (!"report".equals(mode)) {
            assertTrue("added steps 7+10 time " + addedHubMs + " ms on the hub", addedHubMs < HUB_MS * margin);
        }
    }

    @Test
    public void stepsSevenAndTenAllocateNothingOnceWarm() {
        AllocMeter alloc = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", alloc != null);
        match(true, null);
        StepMeter m = match(true, alloc);
        int allocating = 0;
        long total = 0L;
        StringBuilder first = new StringBuilder();
        for (int i = 0; i < m.loops; i++) {
            if (m.bytes[i] > 0) {
                allocating++;
                total += m.bytes[i];
                if (allocating <= 5) {
                    first.append(String.format(Locale.ROOT, " loop %d: %d B;", i, m.bytes[i]));
                }
            }
        }
        System.out.println(String.format(Locale.ROOT, "AUTONOMY-ZERO-ALLOC steps 7+10: %d of %d loops allocated, %d B"
                + " in all%s", allocating, m.loops, total, first));
        assertTrue(allocating + " allocating loops:" + first, allocating <= MAX_ALLOC_LOOPS);
    }
}
