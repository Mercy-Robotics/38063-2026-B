package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import java.util.Arrays;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.AScopeView;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.firstinspires.ftc.teamcode.logging.PoseSource;
import org.firstinspires.ftc.teamcode.logging.WpilogWriter;
import org.firstinspires.ftc.teamcode.shot.ShotArc;
import org.junit.Test;

/**
 * The hub writer's loop budget (docs/SIM-VIEW.md 6; the pattern of {@link LocCpuBudgetTest}): the viewer entries cost
 * under {@link #HUB_US} us per loop on the hub [est], so the laptop limit is that over {@link HubFactor} (family OTHER;
 * F = 8 [est] until FL-03). The timed call is everything this change adds to the robot's loop, worst case every call:
 * the {@link PoseSource} read (the wiring's adapter over {@code RobotState}, new on the robot) and its
 * {@code /Field/Robot} record, then the view's pose, truth, a full 60-point arc (normally 10 Hz), a phase change, and
 * both booleans. It allocates nothing, and the view's bytes are within {@link AScopeView#worstFrameBytes()}, which
 * {@link LogSchema} adds to the frame buffer and the ring ({@code /Field/Robot} was already in the frame budget). {@code qb.timing}:
 * {@code strict} (the limit), {@code ci} (3x), {@code report} (never fails), as {@link CpuBudgetTest}; best of
 * {@link #PASSES} passes.
 */
public class HubViewBudgetTest {
    /** The hub writer's share of a loop on the hub [est] (docs/SIM-VIEW.md 6). */
    static final double HUB_US = 20.0;
    private static final int WARM_UP = 20_000;
    private static final int LOOPS = 5_000;
    private static final int PASSES = 3;
    /** One {@code /Field/Robot} record: three doubles plus the record header. */
    static final int POSE_RECORD_BYTES = 3 * 8 + LogSchema.RECORD_OVERHEAD;

    /** The robot state the wiring's pose adapter reads (as {@code TeleOpRunner.poseOf}). */
    static final class State {
        boolean poseValid = true;
        double xM = 1.0;
        double yM = 2.0;
        double headingRad = 0.5;
    }

    /** The pose and the view over and over: the arc due every call, the phase flipping between two strings. */
    static final class Worst {
        final AScopeView view = new AScopeView(true);
        final WpilogWriter w = new WpilogWriter(AScopeView.worstFrameBytes() + POSE_RECORD_BYTES, false);
        final State state = new State();
        final PoseSource pose = new PoseSource() {
            @Override
            public boolean poseValid() {
                return state.poseValid;
            }

            @Override
            public double poseXM() {
                return state.xM;
            }

            @Override
            public double poseYM() {
                return state.yM;
            }

            @Override
            public double poseHeadingRad() {
                return state.headingRad;
            }
        };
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
            state.xM = 1.0 + 1e-6 * k;
            boolean valid = pose.poseValid();
            double x = pose.poseXM();
            double y = pose.poseYM();
            double h = pose.poseHeadingRad();
            if (valid) {
                w.appendPose(LogSchema.ID_FIELD_ROBOT, us, x, y, h); // /Field/Robot, as InputLog.commit
            }
            view.write(w, us, valid, x, y, h, true, 1.1, 2.1, 0.6);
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
        long[] ns = new long[LOOPS];
        long p50 = Long.MAX_VALUE;
        long p95 = Long.MAX_VALUE;
        for (int pass = 0; pass < PASSES; pass++) {
            for (int k = 0; k < LOOPS; k++) {
                long t0 = System.nanoTime();
                b.run();
                ns[k] = System.nanoTime() - t0;
            }
            Arrays.sort(ns);
            if (ns[(int) (LOOPS * 0.95)] < p95) {
                p50 = ns[LOOPS / 2];
                p95 = ns[(int) (LOOPS * 0.95)];
            }
        }
        String line = String.format(Locale.ROOT, "HUB-VIEW worst loop (pose source, /Field/Robot, view pose, truth, 60-point arc, phase, booleans: %d"
                        + " bytes), best of 3: p50 %.2f us, p95 %.2f us, limit %.2f us (%s, %s)", b.w.size(), p50 / 1e3,
                p95 / 1e3, limitNs * margin / 1e3, mode, f.source);
        System.out.println(line);
        assertFalse("the worst loop fits its share of the frame buffer", b.w.overflowed());
        if (!"report".equals(mode)) {
            assertTrue(line, p95 <= limitNs * margin);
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
