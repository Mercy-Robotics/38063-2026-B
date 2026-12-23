package org.firstinspires.ftc.teamcode.drive;

/**
 * The TeleOp speed limit: the lowest limit asked this loop wins, slewed so that it never snaps the robot. Each loop:
 * {@link #begin}, {@link #ask} each limit that applies, then {@link #update}.
 */
public final class SpeedBudget {
    /** Code order is the log order: append only. */
    public enum Limit {
        NONE,
        SLOW_HOLD,
        LIFT_BAND,
        SHOT_ARMED,
        WALL_NEAR,
        ASSIST,
        FORCED_PARK
    }

    private double target = 1.0;
    private Limit targetReason = Limit.NONE;
    private double value = 1.0;
    private Limit reason = Limit.NONE;
    private boolean seeded;

    public void begin() {
        target = 1.0;
        targetReason = Limit.NONE;
    }

    /** A scale of 0 to 1; NaN is ignored. */
    public void ask(Limit l, double scale) {
        if (Double.isNaN(scale)) {
            return;
        }
        double s = Math.max(0.0, Math.min(1.0, scale));
        if (s < target) {
            target = s;
            targetReason = l;
        }
    }

    /**
     * Slews toward the lowest ask at {@code slewPerS} (scale per second) and returns the limit. The first call takes
     * the target at once.
     */
    public double update(double dtS, double slewPerS) {
        if (!seeded || slewPerS <= 0.0 || Double.isNaN(dtS)) {
            value = target;
            seeded = true;
        } else {
            double step = slewPerS * Math.max(0.0, dtS);
            value += Math.max(-step, Math.min(step, target - value));
        }
        // while slewing back up after a release, the reason stays the released name until full speed
        reason = targetReason != Limit.NONE ? targetReason : value < 1.0 ? reason : Limit.NONE;
        return value;
    }

    public double value() {
        return value;
    }

    public double target() {
        return target;
    }

    /** {@link Limit#NONE} at full speed. */
    public Limit reason() {
        return reason;
    }

    public void reset() {
        target = 1.0;
        targetReason = Limit.NONE;
        value = 1.0;
        reason = Limit.NONE;
        seeded = false;
    }
}
