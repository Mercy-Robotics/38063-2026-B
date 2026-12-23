package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import java.util.Arrays;
import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.AScopeView;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.firstinspires.ftc.teamcode.logging.WpilogWriter;
import org.firstinspires.ftc.teamcode.shot.ShotArc;

/**
 * The viewer entries' worst loop (both poses, a full arc, a phase change, and both booleans in every call) stays inside its
 * compute budget, allocates nothing, and fits the bytes {@link LogSchema} adds for it.
 */
public class HubViewBudgetTest {
    /** Budget per loop on the hub [est]. */
    static final double HUB_US = 20.0;
    private static final int WARM_UP = 20_000;
    private static final int LOOPS = 5_000;
    private static final int PASSES = 3;
    /** One {@code /Field/Robot} record. */
    static final int POSE_RECORD_BYTES = 3 * 8 + LogSchema.RECORD_OVERHEAD;

    /** The arc is due in every call, and the phase flips between two strings. */
    static final class Worst {
        final AScopeView view = new AScopeView(true);
        final WpilogWriter w = new WpilogWriter(AScopeView.worstFrameBytes() + POSE_RECORD_BYTES, false);
        final MatchInputs auto = new MatchInputs();
        final MatchInputs stopped = new MatchInputs();
        long us;
        int k;

        Worst() {
            ShotArc arc = new ShotArc();
            for (int j = 0; j < ShotArc.POINTS; j++) {
                arc.xyz[3 * j] = 0.01f * j;
                arc.xyz[3 * j + 1] = 1.0f + 0.01f * j;
                arc.xyz[3 * j + 2] = 0.3f + 0.02f * j;
            }
            arc.count = ShotArc.POINTS;
            view.setArc(arc);
            auto.phase = MatchInputs.Phase.RUNNING;
            auto.opModeKind = MatchInputs.Kind.AUTO;
            stopped.phase = MatchInputs.Phase.STOPPED;
            stopped.opModeKind = MatchInputs.Kind.AUTO;
        }

        void run() {
            us += AScopeView.ARC_PERIOD_US;
            view.match((k++ & 1) == 0 ? auto : stopped, us);
            w.clear();
            double x = 1.0 + 1e-6 * k;
            w.appendPose(LogSchema.ID_FIELD_ROBOT, us, x, 2.0, 0.5); // as InputLog.commit
            view.write(w, us, true, x, 2.0, 0.5, true, 1.1, 2.1, 0.6);
        }
    }

    @Test
    public void theViewerEntriesStayInsideTheirBudget() {
        String mode = CpuBudgetTest.mode();
        double margin = CpuBudgetTest.margin(mode);
        HubFactor f = HubFactor.load();
        double limitNs = HUB_US * 1e3 / f.f(HubFactor.Family.OTHER);
        Worst b = new Worst();
        for (int i = 0; i < WARM_UP; i++) {
            b.run();
        }
        long[] best = BudgetHarness.bestPass(() -> { }, b::run, LOOPS, PASSES);
        String line = String.format(Locale.ROOT, "HUB-VIEW worst loop (%d bytes), best of 3: p50 %.2f us, p95 %.2f us,"
                        + " limit %.2f us (%s, %s)", b.w.size(), best[0] / 1e3, best[1] / 1e3, limitNs * margin / 1e3, mode, f.source);
        System.out.println(line);
        assertFalse("the worst loop fits its share of the frame buffer", b.w.overflowed());
        if (!"report".equals(mode)) {
            assertTrue(line, best[1] <= limitNs * margin);
        }
    }

    @Test
    public void theWorstLoopAllocatesNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        Worst b = new Worst();
        long[] windows = new long[4];
        long best = meter.steadyState(() -> {
            for (int i = 0; i < 10_000; i++) {
                b.run();
            }
        }, 4, windows);
        System.out.println("HUB-VIEW alloc: windows " + Arrays.toString(windows) + " bytes per 10000 worst loops");
        assertEquals(0, best);
    }

    @Test
    public void theFrameAndTheRingGrowByTheView() {
        LogSchema on = LogSchema.standard(LogMetadata.World.ROBOT, true);
        LogSchema off = LogSchema.standard(LogMetadata.World.ROBOT, false);
        int grow = on.worstFrameBytes() - off.worstFrameBytes();
        assertEquals(AScopeView.worstFrameBytes(), grow);
        System.out.println(String.format(Locale.ROOT, "HUB-VIEW size: worst frame +%d bytes (%d to %d), ring +%d bytes"
                        + " (%d to %d)", grow, off.worstFrameBytes(), on.worstFrameBytes(),
                on.ringBytes() - off.ringBytes(), off.ringBytes(), on.ringBytes()));
        assertTrue(on.ringBytes() >= on.worstFrameBytes() * LogSchema.DESIGN_LOOP_HZ);
    }
}
