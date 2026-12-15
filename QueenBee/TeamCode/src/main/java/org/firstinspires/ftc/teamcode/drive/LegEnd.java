package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * When a drive leg is over (ARCHITECTURE.md 6.4, M1-PLAN.md 5.2): every leg ends on a Queen Bee condition computed
 * from logged inputs (the distance to the leg's end, the logged velocity, the loop clock), <b>never</b> on Pedro's
 * {@code isBusy()} or a Pedro timeout. Pedro's path-end flag rests on its own wall-clock {@code Timer}
 * ({@code docs/m1/PEDRO-SPIKE.md}), so a decision on it would not replay; this class reads only what the log holds.
 *
 * <p>A leg has ARRIVED once the pose has stayed within the position and heading windows, slower than the speed and
 * turn-rate windows, for {@code QbTuning.DrivePath.LEG_SETTLE_S} on the loop clock. It has TIMED_OUT once the loop
 * clock passes the leg's time budget, ABORTED when the caller stopped it (the pose was not trusted for too long), and
 * HELD when the AUTO hold that lasts for the rest of AUTO stopped it (LOCALIZATION.md 6.6.5); the caller's fallback
 * decides what happens next. Frame F, SI units. Pure; no allocation on the loop path.
 */
public final class LegEnd {
    /** Where a leg stands. */
    public enum State { IDLE, RUNNING, ARRIVED, TIMED_OUT, ABORTED, HELD }

    // The windows and the settle time are QbTuning.DrivePath.LEG_* [TUNE], read every loop from the step-3 tuning view
    // (RobotState.tuning), never from the live statics: a Kinetic edit reaches a leg on the loop that logs it, so replay
    // sees the same values at the same loops (KINETIC-PLAN.md 3 rule 3).
    private TuningView view;
    private int slotPosition = -1;
    private int slotHeading = -1;
    private int slotSpeed = -1;
    private int slotTurnRate = -1;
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
        slotPosition = v.slotOf("DrivePath.LEG_POSITION_TOL_M", 0);
        slotHeading = v.slotOf("DrivePath.LEG_HEADING_TOL_DEG", 0);
        slotSpeed = v.slotOf("DrivePath.LEG_SPEED_TOL_MPS", 0);
        slotTurnRate = v.slotOf("DrivePath.LEG_TURN_RATE_TOL_RAD_PER_S", 0);
        slotSettle = v.slotOf("DrivePath.LEG_SETTLE_S", 0);
        if (slotPosition < 0 || slotHeading < 0 || slotSpeed < 0 || slotTurnRate < 0 || slotSettle < 0) {
            throw new IllegalStateException("LegEnd: a DrivePath.LEG_* tunable is missing from the tuning view");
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
        boolean inside = distanceM <= view.getDouble(slotPosition)
                && Angles.distance(headingRad, endHeadingRad) <= Math.toRadians(view.getDouble(slotHeading))
                && speed <= view.getDouble(slotSpeed)
                && Math.abs(omegaRadPerS) <= view.getDouble(slotTurnRate);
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
