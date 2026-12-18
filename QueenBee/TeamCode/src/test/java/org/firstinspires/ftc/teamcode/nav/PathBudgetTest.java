package org.firstinspires.ftc.teamcode.nav;

import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.budget.HubFactor;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.junit.Test;

/**
 * The live path job's time (AUTONOMY.md 7, in the {@code WorkerBudgetTest} style): the PATH job runs the way the robot
 * runs it, one {@link PathService} request per chunk on a {@link ComputeWorker} (inline here), over a mix of TeleOp
 * requests (around the HIVE, along the walls, with zero to three robot circles). The hub estimate is the laptop p95
 * times {@link HubFactor} (family PLANNER); the gate is 30 ms (the TeleOp re-path deadline is
 * {@code Nav.PATH_TIMEOUT_MS}, and a late path is replaced by the cached leg, so the gate is about freshness, not
 * safety). {@code qb.timing}: {@code strict}, {@code ci} (3x), {@code report} (never fails).
 */
public class PathBudgetTest {
    static final double HUB_MS = 30.0;
    static final int REQUESTS = 120;

    @Test
    public void pathJobsStayInsideTheBudget() {
        String mode = System.getProperty("qb.timing", "strict");
        double margin = "ci".equals(mode) ? 3.0 : 1.0;
        HubFactor f = HubFactor.load();
        double factor = f.f(HubFactor.Family.PLANNER);
        ComputeWorker worker = ComputeWorker.inline(new TestClock());
        PathService svc = new PathService(null);
        svc.bindWorker(worker);
        PathResult r = new PathResult();
        long[] ns = new long[REQUESTS];
        int ok = 0;
        int openOk = 0;
        int open = 0;
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i < REQUESTS; i++) {
                PathRequest q = request(i);
                svc.setNow(i);
                svc.request(q);
                long t0 = System.nanoTime();
                worker.runInline(Integer.MAX_VALUE);
                ns[i] = System.nanoTime() - t0;
                boolean answered = svc.poll(r) && r.valid;
                if (pass == 1) {
                    ok += answered ? 1 : 0;
                    open += q.obstacleCount == 0 ? 1 : 0;
                    openOk += q.obstacleCount == 0 && answered ? 1 : 0;
                }
            }
        }
        long[] s = ns.clone();
        Arrays.sort(s);
        long p50 = s[REQUESTS / 2];
        long p95 = s[(int) (REQUESTS * 0.95)];
        double hubMs = p95 * factor / 1e6;
        System.out.println(String.format(Locale.ROOT, "PATH-JOB %d requests: p50 %.2f ms, p95 %.2f ms, max %.2f ms laptop;"
                + " hub est p95 %.1f ms (x%.1f, %s), limit %.0f ms (%s); %d answered with a path (the rest: a robot circle"
                + " closes every route, NO_PATH)", REQUESTS, p50 / 1e6, p95 / 1e6, s[REQUESTS - 1] / 1e6, hubMs, factor,
                f.source, HUB_MS * margin, mode, ok));
        assertTrue("every request with no robot answered with a path", openOk == open);
        if (!"report".equals(mode)) {
            assertTrue("PATH job p95 " + hubMs + " ms on the hub", hubMs <= HUB_MS * margin);
        }
    }

    /** A deterministic mix: start and goal on a ring around the HIVE, 0 to 3 circles between. */
    static PathRequest request(int i) {
        PathRequest q = new PathRequest();
        q.seq = i + 1;
        double a = i * 0.71;
        double b = a + 1.3 + 0.4 * (i % 5);
        double cx = StaticKeepOuts.HIVE_CX_M;
        double cy = StaticKeepOuts.HIVE_CY_M;
        q.startXM = cx + 1.45 * Math.cos(a);
        q.startYM = cy + 1.4 * Math.sin(a);
        q.goalXM = cx + 1.45 * Math.cos(b);
        q.goalYM = cy + 1.4 * Math.sin(b);
        q.startHeadingRad = a;
        q.goalHeadingRad = b;
        q.red = i % 2 == 0;
        q.obstacleCount = i % 4;
        for (int k = 0; k < q.obstacleCount; k++) {
            double c = a + (k + 1) * 0.9;
            q.obstacleX[k] = cx + 1.5 * Math.cos(c);
            q.obstacleY[k] = cy + 1.45 * Math.sin(c);
            q.obstacleR[k] = 0.35 + 0.05 * k;
            q.obstacleToS[k] = 1e9;
        }
        return q;
    }
}
