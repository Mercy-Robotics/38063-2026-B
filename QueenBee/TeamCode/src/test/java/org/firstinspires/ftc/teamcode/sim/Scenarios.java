package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.drive.LegEnd;
import org.firstinspires.ftc.teamcode.drive.PedroBridge;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * The M1 scenarios (M1-PLAN.md 5.3): {@code init-still}, {@code idle}, {@code drive-quiet}, and {@code drive-square}.
 * Each builds a {@link MatchRunner} with the real {@code Robot}; the driving ones plug {@link PedroBridge} in as the
 * drive step (the M1 default is {@code SticksDrive}).
 */
public final class Scenarios {
    /** The square's corner (F, m) and side. */
    public static final double SQUARE_X0 = 0.9;
    public static final double SQUARE_Y0 = 0.9;
    public static final double SQUARE_SIDE_M = 1.2;
    /** Each leg's time budget on the loop clock (s). */
    public static final double LEG_BUDGET_S = 6.0;

    private Scenarios() {
    }

    /** A runner with sticks drive (zero sticks), ready in INIT. */
    public static MatchRunner sticks(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        return new MatchRunner(o, mode, kinetic, new RobotHooks());
    }

    /** {@code init-still}: INIT, robot still, nothing moves. */
    public static MatchRunner initStill(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        MatchRunner r = sticks(o, mode, kinetic);
        r.phase(MatchInputs.Phase.INIT);
        return r;
    }

    /** {@code idle}: TeleOp RUNNING, still, sticks at zero, far from walls. */
    public static MatchRunner idle(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        MatchRunner r = sticks(o, mode, kinetic);
        r.loops(20);                                          // INIT until the Pinpoint is READY
        r.phase(MatchInputs.Phase.RUNNING);
        return r;
    }

    /** A runner whose drive step is a {@link PedroBridge}; returned with its bridge. */
    public static final class PedroRun {
        public final MatchRunner runner;
        public final PedroBridge bridge;

        PedroRun(MatchRunner runner, PedroBridge bridge) {
            this.runner = runner;
            this.bridge = bridge;
        }

        /**
         * Requests a straight leg to (x, y, heading) and runs loops until {@link LegEnd} ends it (ARRIVED or TIMED_OUT);
         * returns the final leg state.
         */
        public LegEnd.State leg(double x0, double y0, double h0, double x1, double y1, double h1) {
            Path p = PedroRig.line(x0, y0, h0, x1, y1, h1);
            bridge.follow(p, x1, y1, h1, LEG_BUDGET_S);
            int guard = (int) ((LEG_BUDGET_S + 2.0) / 0.01);
            for (int i = 0; i < guard; i++) {
                runner.loop();
                if (!bridge.pending()) {
                    LegEnd.State s = bridge.legState();
                    if (s == LegEnd.State.ARRIVED || s == LegEnd.State.TIMED_OUT) {
                        return s;
                    }
                }
            }
            return bridge.legState();
        }
    }

    /** A Pedro-driven runner in INIT (the caller starts it). */
    public static PedroRun pedro(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        PedroBridge bridge = new PedroBridge(kinetic);
        MatchRunner r = new MatchRunner(o, mode, kinetic, new RobotHooks().withDrive(bridge));
        return new PedroRun(r, bridge);
    }

    /**
     * {@code drive-quiet}: RUNNING, a smooth serpentine under Pedro (four 2.4 m rows 0.6 m apart, x 0.6 to 3.0 m, y 0.6
     * to 2.4 m, facing along the path), about 11 m of continuous driving; no mechanisms (M1). The rows never cross, so
     * Pedro's closest-point search cannot jump ahead.
     */
    public static PedroRun driveQuiet(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        o.start(0.6, 0.6, 0.0);
        PedroRun run = pedro(o, mode, kinetic);
        run.runner.loops(20);
        run.runner.phase(MatchInputs.Phase.RUNNING);
        run.runner.loops(3);                                  // staggered enables
        double lo = 0.6;
        double hi = 3.0;
        Path rows = Paths.through(PedroRig.pose(lo, 0.6, 0.0), PedroRig.pose(hi, 0.6, 0.0),
                PedroRig.pose(hi, 1.2, 0.0), PedroRig.pose(lo, 1.2, 0.0), PedroRig.pose(lo, 1.8, 0.0),
                PedroRig.pose(hi, 1.8, 0.0), PedroRig.pose(hi, 2.4, 0.0), PedroRig.pose(lo, 2.4, 0.0)).tangent();
        run.bridge.follow(rows, lo, 2.4, StrictMath.PI, 30.0);
        return run;
    }

    /**
     * {@code drive-square}: a 1.2 m square from (0.9, 0.9) at heading 0, four legs ended by {@link LegEnd}. Returns
     * the run after the last leg (the caller reads the truth).
     */
    public static PedroRun driveSquare(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic,
                                       LegEnd.State[] legStates) {
        o.start(SQUARE_X0, SQUARE_Y0, 0.0);
        PedroRun run = pedro(o, mode, kinetic);
        run.runner.loops(20);
        run.runner.phase(MatchInputs.Phase.RUNNING);
        run.runner.loops(3);
        double s = SQUARE_SIDE_M;
        double[][] c = {{SQUARE_X0, SQUARE_Y0}, {SQUARE_X0 + s, SQUARE_Y0}, {SQUARE_X0 + s, SQUARE_Y0 + s},
                {SQUARE_X0, SQUARE_Y0 + s}, {SQUARE_X0, SQUARE_Y0}};
        for (int i = 0; i < 4; i++) {
            legStates[i] = run.leg(c[i][0], c[i][1], 0.0, c[i + 1][0], c[i + 1][1], 0.0);
        }
        return run;
    }
}
