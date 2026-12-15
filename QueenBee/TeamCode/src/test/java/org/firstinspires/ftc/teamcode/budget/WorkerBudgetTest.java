package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.shot.ShotFixtures;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.shot.ShotSurface;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceBuilder;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.shot.SurfaceGrid;
import org.junit.Test;

/**
 * TEST-PLAN.md 3.7 (the shot-surface rebuild row): the practice rebuild of both HIVE pieces and the lob is measured and
 * reported, never gated (15 to 30 s on the hub [est]; FieldLab measures it). It runs the way the robot runs it: on a
 * {@link ComputeWorker} (inline here), one elevation row per chunk, so the report also gives the longest chunk, which is
 * how long a cancel (START) or a plan job can wait. The hub estimate multiplies by {@link HubFactor} (SHOT family) at the
 * desktop step and halves for the hub's 4 ms step (SHOT-PHYSICS.md 8.2). The only assertions are that the chunked build
 * finishes and gives the same bytes as a straight build.
 */
public class WorkerBudgetTest {
    @Test
    public void surfaceRebuildTimeIsMeasuredAndReported() {
        HubFactor f = HubFactor.load();
        double factor = f.f(HubFactor.Family.SHOT);
        double totalS = 0.0;
        StringBuilder report = new StringBuilder("WORKER shot-surface rebuild (reported, not gated; " + f.source + ")");
        for (int slot = 0; slot < ShotSurfaceRebuild.SLOTS; slot++) {
            int piece = ShotSurfaceRebuild.slotPiece(slot);
            SurfaceGrid grid = ShotSurfaceRebuild.slotGrid(slot);
            final ShotSurfaceBuilder b = new ShotSurfaceBuilder(piece, ShotFixtures.ball(piece), ShotFixtures.air(),
                    ShotFixtures.spinRatio(piece), grid, ShotFixtures.BUILD_STEP_S);
            final long[] rowNs = new long[grid.thetaCount];
            ComputeWorker worker = ComputeWorker.inline(new TestClock());
            worker.post(ComputeWorker.Priority.REBUILD, () -> {
                int row = b.rowsDone();
                long t0 = System.nanoTime();
                b.runRows(1);
                rowNs[row] = System.nanoTime() - t0;
                return b.done();
            }, 0L);
            long t0 = System.nanoTime();
            int chunks = worker.runInline(Integer.MAX_VALUE);
            ShotSurface s = b.finish();
            double slotS = (System.nanoTime() - t0) / 1e9;
            totalS += slotS;
            assertEquals("one chunk per elevation row", grid.thetaCount, chunks);
            assertEquals(ComputeWorker.Outcome.DONE, worker.lastOutcome(ComputeWorker.Priority.REBUILD));
            assertEquals("the chunked build is the straight build", committedCrc(slot), s.contentCrc());
            long[] sorted = rowNs.clone();
            Arrays.sort(sorted);
            report.append(String.format(Locale.ROOT,
                    "%n  %s: %d rows, %.2f s laptop, row p50 %.1f ms, max %.1f ms; hub est %.0f s at 2 ms, %.0f s at 4 ms",
                    slot == ShotSurfaceRebuild.SLOT_LOB ? "lob" : piece == ShotParams.POLLEN ? "POLLEN" : "NECTAR",
                    grid.thetaCount, slotS, sorted[sorted.length / 2] / 1e6, sorted[sorted.length - 1] / 1e6,
                    slotS * factor, slotS * factor / 2.0));
        }
        report.append(String.format(Locale.ROOT, "%n  all three: %.2f s laptop; hub est %.0f s at 2 ms, %.0f s at 4 ms",
                totalS, totalS * factor, totalS * factor / 2.0));
        System.out.println(report);
        assertTrue(totalS > 0.0);
    }

    private static int committedCrc(int slot) {
        switch (slot) {
            case ShotSurfaceRebuild.SLOT_POLLEN:
                return ShotFixtures.hive(ShotParams.POLLEN).contentCrc();
            case ShotSurfaceRebuild.SLOT_NECTAR:
                return ShotFixtures.hive(ShotParams.NECTAR).contentCrc();
            default:
                return ShotFixtures.lob().contentCrc();
        }
    }
}
