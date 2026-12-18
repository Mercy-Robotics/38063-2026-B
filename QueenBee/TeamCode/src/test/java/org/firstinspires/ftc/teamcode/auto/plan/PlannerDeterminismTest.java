package org.firstinspires.ftc.teamcode.auto.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.NanoSource;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

/**
 * The same snapshot gives the same plan (AUTO-PLANNER.md 15): three runs on fresh planners, chunked and straight, per
 * state. Plus the director's rule fallback: with a planner that never answers, the director holds and then starts a
 * fallback task once {@code planTimeoutMs} of match time has passed.
 */
public class PlannerDeterminismTest {
    /** AUTO at the start, AUTO mid-way with a tip banked and FLOWERs left, TELEOP, and ENDGAME. */
    static WorldSnapshot[] states(PlannerConfig c) {
        WorldSnapshot a = PlannerZeroAllocTest.start(c);
        WorldSnapshot b = new WorldSnapshot();
        b.copyFrom(a);
        b.tS = 12.0;
        b.xM = 1.0;
        b.yM = 1.5;
        b.heldCount = 0;
        b.heldPollen = 0;
        b.gardenTaken = true;
        b.ourUpIsAudience = false;
        b.pullsDone = 1;
        b.ballCount = 0;
        for (int i = 0; i < 4; i++) {
            b.addBall(c.p6RowXM + Lanes.SPACING_M * i, c.p6RowYM, WorldSnapshot.KIND_POLLEN, 1.0,
                    WorldView.SOURCE_PRIOR_PARTNER_DROP);
        }
        b.summarize();
        WorldSnapshot t = new WorldSnapshot();
        t.copyFrom(b);
        t.horizon = Horizon.TELEOP;
        t.tS = 60.0;
        t.heldCount = 2;
        t.heldPollen = 2;
        for (int i = 0; i < 5; i++) {
            t.addBall(1.0 + 0.2 * i, 0.9 + 0.1 * i, WorldSnapshot.KIND_POLLEN, 0.8, WorldView.SOURCE_SEEN);
        }
        t.summarize();
        WorldSnapshot e = new WorldSnapshot();
        e.copyFrom(t);
        e.horizon = Horizon.ENDGAME;
        e.tS = 105.0; // TELEOP and ENDGAME time runs from the start of TELEOP (0 to 120 s)
        return new WorldSnapshot[]{a, b, t, e};
    }

    static String describe(PlanResult r) {
        StringBuilder b = new StringBuilder();
        b.append(r.valid).append(' ').append(r.fallback).append(' ').append(r.objective);
        for (int i = 0; i < r.sequenceLength; i++) {
            Task t = r.sequence(i);
            b.append(" | ").append(t.kind).append(' ').append(t.targetId).append(' ').append(t.count).append(' ')
                    .append(t.xM).append(' ').append(t.yM);
        }
        return b.toString();
    }

    @Test
    public void sameSnapshotSamePlanThreeRuns() {
        PlannerConfig cfg = PlannerConfig.defaults();
        for (WorldSnapshot s : states(cfg)) {
            String first = null;
            for (int run = 0; run < 3; run++) {
                NanoSource fixed = () -> 0L;
                ComputeWorker w = ComputeWorker.inline(fixed);
                PlannerService p = new PlannerService(w, fixed, cfg, new DetourLegTimes(LegTimes.STRAIGHT));
                p.post(s, s.horizon);
                w.runInline(Integer.MAX_VALUE);
                PlanResult r = new PlanResult();
                assertTrue(p.poll(r));
                PlanResult straight = new PlanResult();
                new HorizonSearch().search(s, cfg, new TimingModel(new DetourLegTimes(LegTimes.STRAIGHT)), straight);
                String d = describe(r);
                assertEquals("chunked and straight agree", describe(straight), d);
                assertTrue(s.horizon + " plan is valid", r.valid);
                if (first == null) {
                    first = d;
                } else {
                    assertEquals(s.horizon + " run " + run, first, d);
                }
            }
        }
    }

    @Test
    public void theRuleFallbackAnswersWithinThePlanTimeout() {
        PlannerConfig cfg = PlannerConfig.defaults();
        TaskPlanner silent = new TaskPlanner() {
            @Override
            public void post(WorldSnapshot snapshot, Horizon horizon) {
            }

            @Override
            public boolean poll(PlanResult out) {
                return false;
            }

            @Override
            public boolean busy() {
                return true;
            }
        };
        AutoDirector d = new AutoDirector(silent, new DetourLegTimes(LegTimes.STRAIGHT), cfg);
        d.reset();
        d.select(AutoDirector.MODE_PLANNER, null);
        WorldSnapshot s = PlannerZeroAllocTest.start(cfg);
        s.partnerPreset = PartnerPreset.P6_DONOR.ordinal();
        Task out = new Task();
        double t = 0.0;
        double dt = 0.01;
        int r = AutoDirector.HOLD;
        double startedS = Double.NaN;
        while (r == AutoDirector.HOLD && t < 5.0) {
            s.tS = t;
            r = d.update(s, t, false, null, Double.NaN, out);
            startedS = t;
            t += dt;
        }
        assertEquals(AutoDirector.START, r);
        assertTrue("fallback at " + startedS + " s", startedS <= cfg.planTimeoutMs / 1000.0 + dt + 1e-9);
        assertTrue(d.lastFallback);
        assertEquals(1, d.fallbacksUsed);
        assertTrue("the rules start with the pre-loads", out.kind == TaskKind.SHOOT);
    }
}
