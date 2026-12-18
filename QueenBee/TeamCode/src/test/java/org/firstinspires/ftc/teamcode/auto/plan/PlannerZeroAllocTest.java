package org.firstinspires.ftc.teamcode.auto.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.NanoSource;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

import java.util.Arrays;

/**
 * The planner allocates nothing once built (AUTONOMY.md 10; AUTO-PLANNER.md 15): the main thread's side (the director's
 * update with its post and poll, the projection, the rule fallback, the park guard) over a changing world, and one full
 * search on a pre-warmed pool, measured with {@link AllocMeter} (the first window that allocates nothing counts, as in
 * {@code ZeroAllocTest}).
 */
public class PlannerZeroAllocTest {
    static final int WINDOWS = 6;

    static WorldSnapshot start(PlannerConfig c) {
        WorldSnapshot s = new WorldSnapshot();
        s.clearToStart();
        s.partnerPreset = PartnerPreset.P6_DONOR.ordinal();
        for (int i = 0; i < 4; i++) {
            s.addBall(0.15 + 0.1 * i, 0.05, WorldSnapshot.KIND_POLLEN, 1.0, WorldView.SOURCE_PRIOR_GARDEN);
            s.addBall(c.p6RowXM + Lanes.SPACING_M * i, c.p6RowYM, WorldSnapshot.KIND_POLLEN, 1.0,
                    WorldView.SOURCE_PRIOR_PARTNER_DROP);
        }
        s.summarize();
        return s;
    }

    /** A synthetic AUTO: the director over a world whose held count, up side, and pose change, with the worker run. */
    static final class Loop implements Runnable {
        final PlannerConfig cfg = PlannerConfig.defaults();
        final ComputeWorker worker;
        final PlannerService planner;
        final AutoDirector director;
        final WorldSnapshot base;
        final WorldSnapshot snap = new WorldSnapshot();
        final Task next = new Task();
        final Task running = new Task();
        boolean isRunning;
        double runUntil;
        double t;
        int step;

        Loop() {
            NanoSource fixed = () -> 0L;
            worker = ComputeWorker.inline(fixed);
            LegTimes legs = new DetourLegTimes(LegTimes.STRAIGHT);
            planner = new PlannerService(worker, fixed, cfg, legs);
            director = new AutoDirector(planner, legs, cfg);
            base = start(cfg);
        }

        void restart() {
            director.reset();
            director.select(AutoDirector.MODE_PLANNER, null);
            t = 0.0;
            isRunning = false;
            step = 0;
        }

        @Override
        public void run() {
            for (int i = 0; i < 200; i++) {
                if (t >= 30.0) {
                    restart();
                }
                snap.copyFrom(base);
                snap.tS = t;
                snap.xM = base.xM + 0.01 * (step % 50);
                snap.heldCount = (step / 40) % 5;
                snap.heldPollen = snap.heldCount;
                snap.ourUpIsAudience = (step / 90) % 2 == 0;
                int d = director.update(snap, t, isRunning, running, isRunning ? 1.0 : Double.NaN, next);
                if (d == AutoDirector.START) {
                    running.copyFrom(next);
                    isRunning = true;
                    runUntil = t + 0.6;
                }
                if (isRunning && t >= runUntil) {
                    isRunning = false;
                    director.taskEnded(running, true);
                }
                worker.runInline(8);
                t += 0.02;
                step++;
            }
        }
    }

    @Test
    public void directorPostPollAndFallbackAllocateNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        Loop loop = new Loop();
        loop.restart();
        for (int i = 0; i < 50; i++) {
            loop.run();
        }
        long[] windows = new long[WINDOWS];
        long best = meter.steadyState(loop, WINDOWS, windows);
        System.out.println("ZERO-ALLOC planner loop: windows " + Arrays.toString(windows) + " bytes per 200 loops, plans "
                + loop.director.plansReceived + ", fallbacks " + loop.director.fallbacksUsed);
        assertTrue("plans arrived", loop.director.plansReceived > 10);
        assertEquals("director, post, poll, and worker bytes (windows " + Arrays.toString(windows) + ")", 0, best);
    }

    @Test
    public void aFullSearchOnAWarmPoolAllocatesNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        PlannerConfig cfg = PlannerConfig.defaults();
        WorldSnapshot s = start(cfg);
        TimingModel tm = new TimingModel(new DetourLegTimes(LegTimes.STRAIGHT));
        HorizonSearch hs = new HorizonSearch();
        PlanResult out = new PlanResult();
        Runnable search = () -> hs.search(s, cfg, tm, out);
        for (int i = 0; i < 200; i++) {
            search.run();
        }
        long[] windows = new long[WINDOWS];
        long best = meter.steadyState(search, WINDOWS, windows);
        System.out.println("ZERO-ALLOC full search: windows " + Arrays.toString(windows) + " bytes, nodes " + hs.nodes);
        assertTrue(out.valid);
        assertEquals("search bytes (windows " + Arrays.toString(windows) + ")", 0, best);
    }
}
