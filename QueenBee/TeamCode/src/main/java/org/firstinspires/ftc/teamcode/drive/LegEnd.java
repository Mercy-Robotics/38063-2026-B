package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * When a drive leg is over, from logged inputs only. Pedro's {@code isBusy()} and timeouts read the wall clock, so a
 * decision on them would not replay. ARRIVED needs the pose inside the windows, and slow, for
 * {@code DrivePath.LEG_SETTLE_S}. Frame F, SI.
 */
public final class LegEnd {
    private static final double LEG_POSITION_TOL_M = 0.0127;
    private static final double LEG_HEADING_TOL_DEG = 1.0;
    private static final double LEG_SPEED_TOL_MPS = 0.03;
    private static final double LEG_TURN_RATE_TOL_RAD_PER_S = 0.05;

    /** HELD: an AUTO hold that lasts for the rest of AUTO stopped the leg. */
    public enum State { IDLE, RUNNING, ARRIVED, TIMED_OUT, ABORTED, HELD }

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
     * @param tS the loop clock
     * @param budgetS time before TIMED_OUT (infinity for none)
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

    public void clear() {
        state = State.IDLE;
        insideSinceS = Double.NaN;
    }

    /** The caller stopped the path. */
    public void abort() {
        if (state == State.RUNNING) {
            state = State.ABORTED;
        }
        insideSinceS = Double.NaN;
    }

    /** A latched AUTO hold stopped the path. */
    public void held() {
        if (state == State.RUNNING) {
            state = State.HELD;
        }
        insideSinceS = Double.NaN;
    }

    /** The step-3 view, so replay sees a tuning edit on the same loop. */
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

    public State update(double xM, double yM, double headingRad, double vxMps, double vyMps, double omegaRadPerS,
                        double tS) {
        if (state != State.RUNNING) {
            return state;
        }
        if (view == null) {
            useTuning(new TuningShadow()); // a bare unit test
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
}
