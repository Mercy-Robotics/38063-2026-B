package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assume.assumeTrue;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.junit.Test;

/**
 * Zero allocation (SHOT-PHYSICS.md 14; M4-PLAN.md 1.1): after construction the solve-and-check, the gate, the rules,
 * and the camera aim allocate nothing, over scripted loops that include cold starts, the UNKNOWN head, the feed window,
 * the lift advice, camera aim, and the cross-check. Measured as {@code LocZeroAllocTest}: warm up, then windows; the
 * first window that allocates nothing counts.
 */
public class ShotZeroAllocTest {
    private static final int WARM_UP = 1_000;
    private static final int WINDOW = 500;
    private static final int MAX_WINDOWS = 6;

    /** One rig run through the determinism script, with the gate, the rules, and the camera every loop. */
    static final class Bench {
        final MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(2.0, 0.2, 0.4);
        final FireGate gate = new FireGate(r.p);
        final FireReasons reasons = new FireReasons();
        final ShotRules rules = new ShotRules(r.p);
        final double x0 = r.in.xM;
        final double y0 = r.in.yM;
        final double th0 = r.in.thetaRad;
        private final Vec3 s0 = new Vec3();
        private final Vec3 s1 = new Vec3();
        private final Vec3 s2 = new Vec3();
        private final Vec3 s3 = new Vec3();
        int i;

        /** The inputs of the next scripted loop (the script restarts every 500 loops). */
        void prepare() {
            int j = i % 500;
            if (j == 0) {
                r.in.xM = x0;
                r.in.yM = y0;
                r.in.thetaRad = th0;
                r.healthy(BallType.POLLEN);
            }
            ShotDeterminismTest.script(r, j);
            r.in.tNowS = r.t;
            if (j % 3 == 0) {
                CameraRelativeAimTest.seeTags(r.cam, r.hive, r.in, 0.03, s0, s1, s2, s3);
            } else {
                r.in.cellTagsVisible = false;
            }
            r.in.poseTrusted = j % 7 != 0;
        }

        /** The solve and check. */
        void run() {
            r.solver.step(r.in, r.sol);
        }

        /** The rules and the gate, then the mechanisms settle. */
        void finish() {
            gate.ctx.ruleLockSub = rules.check(r.in, Alliance.RED, r.in.target, r.in.piece, r.solver.arc.xyz,
                    r.solver.arc.count);
            gate.ctx.cameraAim = r.solver.usedCameraAim;
            gate.ctx.aimCrossCheckOk = r.solver.crossCheckAgree;
            gate.evaluate(r.in, r.sol, FireMode.AIM_ASSIST, Double.NaN, reasons);
            r.t += 0.02;
            r.settle();
            i++;
        }

        void loops(int n) {
            for (int k = 0; k < n; k++) {
                prepare();
                run();
                finish();
            }
        }
    }

    @Test
    public void solveCheckAndGateAllocateNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        Bench b = new Bench();
        b.loops(WARM_UP);
        long[] windows = new long[MAX_WINDOWS];
        long best = meter.steadyState(() -> b.loops(WINDOW), MAX_WINDOWS, windows);
        System.out.println("SHOT-ZERO-ALLOC windows " + Arrays.toString(windows) + " bytes per " + WINDOW + " loops");
        assertEquals("bytes per " + WINDOW + " loops", 0L, best);
    }
}
