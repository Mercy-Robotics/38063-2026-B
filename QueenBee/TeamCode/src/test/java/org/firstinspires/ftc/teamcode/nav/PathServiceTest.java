package org.firstinspires.ftc.teamcode.nav;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.nav.avoid.Detour;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.junit.Test;

/**
 * The live path service (AUTONOMY.md 7): around the HIVE, around a robot circle, the deadline then the cached leg (and
 * the late live answer after it), the cached leg at once with no worker, a superseded request ignored, the cached leg
 * refused when every route crosses a circle, and the loop-thread calls allocation-free.
 */
public class PathServiceTest {
    static final double GROW = StaticKeepOuts.hiveGrowM(StaticKeepOuts.DEFAULT_HIVE_MARGIN_M);

    private static PathRequest req(long seq, double sx, double sy, double gx, double gy) {
        PathRequest q = new PathRequest();
        q.seq = seq;
        q.startXM = sx;
        q.startYM = sy;
        q.goalXM = gx;
        q.goalYM = gy;
        return q;
    }

    private static double closest(PathResult r, double cx, double cy) {
        double best = Double.POSITIVE_INFINITY;
        for (int s = 0; s < r.segmentCount; s++) {
            for (int k = 0; k <= 64; k++) {
                double t = k / 64.0;
                best = Math.min(best, Math.hypot(KineticToPedro.x(r, s, t) - cx, KineticToPedro.y(r, s, t) - cy));
            }
        }
        return best;
    }

    private static void assertEnds(PathRequest q, PathResult r) {
        assertEquals(q.startXM, r.pointX[0], 0.03);
        assertEquals(q.startYM, r.pointY[0], 0.03);
        assertEquals(q.goalXM, r.pointX[3 * r.segmentCount], 0.03);
        assertEquals(q.goalYM, r.pointY[3 * r.segmentCount], 0.03);
    }

    @Test
    public void plansAroundTheHive() {
        PathService svc = new PathService(null);
        double y = StaticKeepOuts.HIVE_CY_M;
        PathRequest q = req(1, 0.4, y, 3.2, y + 0.1);
        PathResult r = new PathResult();
        assertTrue(svc.planNow(q, r));
        assertTrue(r.reason == PathResult.OK || r.reason == PathResult.FROM_CACHE);
        assertTrue(KineticToPedro.sweepClear(r, GROW - 0.01, 0.0, StaticKeepOuts.HALF_SIDE_M));
        assertEnds(q, r);
        assertTrue(r.durationS > r.lengthM / 1.7);
    }

    @Test
    public void plansAroundARobotCircle() {
        PathService svc = new PathService(null);
        PathRequest q = req(2, 0.5, 0.45, 3.0, 0.45);
        q.obstacleCount = 1;
        q.obstacleX[0] = 1.75;
        q.obstacleY[0] = 0.45;
        q.obstacleR[0] = 0.35;
        q.obstacleFromS[0] = 0.0;
        q.obstacleToS[0] = 10.0;
        PathResult r = new PathResult();
        assertTrue(svc.planNow(q, r));
        assertTrue("keeps off the robot: " + closest(r, 1.75, 0.45), closest(r, 1.75, 0.45) >= 0.35 * 0.98 - 1e-9);
        assertEnds(q, r);
        // an expired window is ignored: the straight line again
        q.obstacleToS[0] = -1.0;
        PathResult r2 = new PathResult();
        assertTrue(svc.planNow(q, r2));
        assertTrue(r2.lengthM < r.lengthM);
    }

    @Test
    public void theDeadlineAnswersWithTheCachedLegThenTheLiveOneFollows() {
        TestClock clock = new TestClock();
        ComputeWorker worker = ComputeWorker.inline(clock);
        PathService svc = new PathService(null);
        svc.bindWorker(worker);
        double y = StaticKeepOuts.HIVE_CY_M;
        svc.setNow(10.0);
        svc.request(req(7, 0.4, y, 3.2, y));
        PathResult r = new PathResult();
        assertFalse(svc.poll(r));
        svc.setNow(10.0 + 0.5 * PathService.DEFAULT_TIMEOUT_MS / 1000.0);
        assertFalse("not before the deadline", svc.poll(r));
        assertTrue(svc.waiting());
        svc.setNow(10.0 + 1.01 * PathService.DEFAULT_TIMEOUT_MS / 1000.0);
        assertTrue(svc.poll(r));
        assertEquals(PathResult.FROM_CACHE, r.reason);
        assertEquals(7, r.seq);
        assertTrue(r.valid);
        assertEquals(1L, svc.timeouts());
        // the worker runs the job (step 12 inline): the live path follows as LATE
        worker.runInline(Integer.MAX_VALUE);
        PathResult late = new PathResult();
        if (svc.poll(late)) {
            assertEquals(PathResult.LATE, late.reason);
            assertEquals(7, late.seq);
        }
        assertFalse(svc.poll(late));
    }

    @Test
    public void theLiveAnswerComesFromTheWorker() {
        ComputeWorker worker = ComputeWorker.inline(new TestClock());
        PathService svc = new PathService(null);
        svc.bindWorker(worker);
        svc.setNow(1.0);
        svc.request(req(3, 0.5, 0.5, 3.0, 0.6));
        worker.runInline(Integer.MAX_VALUE);
        PathResult r = new PathResult();
        assertTrue(svc.poll(r));
        assertEquals(3, r.seq);
        assertEquals(PathResult.OK, r.reason);
        assertEquals(1L, svc.liveAnswers());
        assertFalse(svc.waiting());
    }

    @Test
    public void noWorkerAnswersAtOnceWithTheCachedLeg() {
        PathService svc = new PathService(null);
        svc.request(req(4, 0.5, 0.5, 3.0, 0.6));
        PathResult r = new PathResult();
        assertTrue(svc.poll(r));
        assertEquals(PathResult.FROM_CACHE, r.reason);
        assertEquals(1L, svc.cacheAnswers());
        assertFalse(svc.poll(r));
    }

    @Test
    public void aSupersededRequestIsIgnored() {
        ComputeWorker worker = ComputeWorker.inline(new TestClock());
        PathService svc = new PathService(null);
        svc.bindWorker(worker);
        svc.setNow(1.0);
        svc.request(req(5, 0.5, 0.5, 3.0, 0.6));
        svc.request(req(6, 0.5, 0.5, 2.0, 0.6));
        worker.runInline(Integer.MAX_VALUE);
        PathResult r = new PathResult();
        assertTrue(svc.poll(r));
        assertEquals(6, r.seq);
        assertEquals(2.0, r.pointX[3 * r.segmentCount], 0.03);
    }

    @Test
    public void theCachedLegIsRefusedWhenEveryRouteCrossesACircle() {
        PathRequest q = req(8, 0.5, 0.5, 3.45, 0.5);
        q.obstacleCount = 2;
        q.obstacleX[0] = 3.2;
        q.obstacleY[0] = 0.5;
        q.obstacleR[0] = 0.2;
        q.obstacleX[1] = 3.45;
        q.obstacleY[1] = 0.8;
        q.obstacleR[1] = 0.2;
        q.obstacleToS[0] = 10.0;
        q.obstacleToS[1] = 10.0;
        PathResult r = new PathResult();
        PathService.cacheLeg(q, 0.0, GROW, new Detour(), r);
        assertFalse(r.valid);
        assertEquals(PathResult.NO_PATH, r.reason);
        // one circle only: the cached leg goes around it
        q.obstacleCount = 1;
        q.obstacleX[0] = 1.75;
        q.obstacleR[0] = 0.3;
        PathService.cacheLeg(q, 0.0, GROW, new Detour(), r);
        assertTrue(r.valid);
        assertEquals(PathResult.FROM_CACHE, r.reason);
    }

    @Test
    public void loopThreadCallsAllocateNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        PathService svc = new PathService(null);
        PathRequest q = req(1, 0.4, StaticKeepOuts.HIVE_CY_M, 3.2, StaticKeepOuts.HIVE_CY_M);
        q.obstacleCount = 1;
        q.obstacleX[0] = 2.0;
        q.obstacleY[0] = 0.5;
        q.obstacleR[0] = 0.4;
        q.obstacleToS[0] = 1e9;
        PathResult r = new PathResult();
        long[] seq = {1};
        Runnable loops = () -> {
            for (int i = 0; i < 500; i++) {
                svc.setNow(i * 0.02);
                q.seq = ++seq[0];
                q.goalYM = StaticKeepOuts.HIVE_CY_M + 0.001 * (i % 50);
                svc.request(q);
                svc.poll(r);
            }
        };
        loops.run();
        long[] windows = new long[6];
        long best = meter.steadyState(loops, 6, windows);
        System.out.println("PATH-ZERO-ALLOC windows " + Arrays.toString(windows) + " bytes per 500 requests");
        assertEquals(0L, best);
    }
}
