package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * When a drive leg is over: every leg ends on a Queen Bee condition computed
 * from logged inputs (the distance to the leg's end, the logged velocity, the loop clock), <b>never</b> on Pedro's
 * {@code isBusy()} or a Pedro timeout. Pedro's path-end flag rests on its own wall-clock {@code Timer},
 * so a decision on it would not replay; this class reads only what the log holds.
 *
 * <p>A leg has ARRIVED once the pose has stayed within the position and heading windows, slower than the speed and
 * turn-rate windows, for {@code QbTuning.DrivePath.LEG_SETTLE_S} on the loop clock. It has TIMED_OUT once the loop
 * clock passes the leg's time budget, ABORTED when the caller stopped it (the pose was not trusted for too long), and
 * HELD when the AUTO hold that lasts for the rest of AUTO stopped it; the caller's fallback
 * decides what happens next. Frame F, SI units. Pure; no allocation on the loop path.
 */
public final class LegEnd {
    /** A drive leg ends within this distance of its end point. */
    private static final double LEG_POSITION_TOL_M = 0.0127;
    /** A drive leg ends within this heading error. */
    private static final double LEG_HEADING_TOL_DEG = 1.0;
    /** A drive leg ends below this speed. */
    private static final double LEG_SPEED_TOL_MPS = 0.03;
    /** A drive leg ends below this turn rate. */
    private static final double LEG_TURN_RATE_TOL_RAD_PER_S = 0.05;

    /** Where a leg stands. */
    public enum State { IDLE, RUNNING, ARRIVED, TIMED_OUT, ABORTED, HELD }

    // The windows and the settle time are QbTuning.DrivePath.LEG_* [TUNE], read every loop from the step-3 tuning view
    // (RobotState.tuning), never from the live statics: a Kinetic edit reaches a leg on the loop that logs it, so replay
    // sees the same values at the same loops.
    private TuningView view;
    private int slotSettle = -1;

    private State state = State.IDLE;
    private double endXM;
    private double endYM;
    private double endHeadingRad;
    private double startS;
    private double budgetS;
    private double insideSinceS = Double.NaN;
    private double distanceM = Double.NaN;

    /**
     * Starts a leg that ends at (x, y, heading) with a time budget on the loop clock.
     *
     * @param tS      the loop clock now (logged {@code LoopContext.tS})
     * @param budgetS how long the leg may take before it times out (positive; infinity for no budget)
     */
    public void start(double endXM, double endYM, double endHeadingRad, double tS, double budgetS) {
        this.endXM = endXM;
        this.endYM = endYM;
        this.endHeadingRad = endHeadingRad;
        this.startS = tS;
        this.budgetS = budgetS;
        insideSinceS = Double.NaN;
        distanceM = Double.NaN;
        state = State.RUNNING;
    }

    /** Stops tracking (no leg). */
    public void clear() {
        state = State.IDLE;
        insideSinceS = Double.NaN;
    }

    /** Ends a running leg as ABORTED (the caller stopped the path); latches until the next {@link #start}. */
    public void abort() {
        if (state == State.RUNNING) {
            state = State.ABORTED;
        }
        insideSinceS = Double.NaN;
    }

    /** Ends a running leg as HELD (a latched AUTO hold stopped the path); latches until the next {@link #start}. */
    public void held() {
        if (state == State.RUNNING) {
            state = State.HELD;
        }
        insideSinceS = Double.NaN;
    }

    /**
     * The tuning view to read the windows from ({@code RobotState.tuning}); the slots are looked up once per new view. A
     * leg used with no view (a bare unit test) reads a private snapshot taken at its first update.
     */
    public void useTuning(TuningView v) {
        if (v == null || v == view) {
            return;
        }
        view = v;
        slotSettle = v.slotOf("DrivePath.LEG_SETTLE_S", 0);
        if (slotSettle < 0) {
            throw new IllegalStateException("LegEnd: DrivePath.LEG_SETTLE_S is missing from the tuning view");
        }
    }

    /**
     * Checks the leg against this loop's logged pose and velocity (frame F). Returns the state; ARRIVED and TIMED_OUT
     * latch until the next {@link #start}.
     */
    public State update(double xM, double yM, double headingRad, double vxMps, double vyMps, double omegaRadPerS,
                        double tS) {
        if (state != State.RUNNING) {
            return state;
        }
        if (view == null) {
            useTuning(new TuningShadow()); // a bare unit test: one snapshot, taken once
        }
        double dx = endXM - xM;
        double dy = endYM - yM;
        distanceM = Math.sqrt(dx * dx + dy * dy);
        double speed = Math.sqrt(vxMps * vxMps + vyMps * vyMps);
        boolean inside = distanceM <= LEG_POSITION_TOL_M
                && Angles.distance(headingRad, endHeadingRad) <= Math.toRadians(LEG_HEADING_TOL_DEG)
                && speed <= LEG_SPEED_TOL_MPS
                && Math.abs(omegaRadPerS) <= LEG_TURN_RATE_TOL_RAD_PER_S;
        if (inside) {
            if (Double.isNaN(insideSinceS)) {
                insideSinceS = tS;
            }
            if (tS - insideSinceS >= view.getDouble(slotSettle) - 1e-9) {
                state = State.ARRIVED;
                return state;
            }
        } else {
            insideSinceS = Double.NaN;
        }
        if (tS - startS > budgetS) {
            state = State.TIMED_OUT;
        }
        return state;
    }

    public State state() {
        return state;
    }

    /** Distance to the leg's end at the last {@link #update}, m (NaN before the first). */
    public double distanceM() {
        return distanceM;
    }

    /** Seconds since the leg started, on the loop clock. */
    public double elapsedS(double tS) {
        return tS - startS;
    }
}
