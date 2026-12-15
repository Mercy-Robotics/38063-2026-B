package org.firstinspires.ftc.teamcode.drive;

/**
 * The TeleOp speed limit (ARCHITECTURE.md 12, championship takeaway D1): the lowest of the named limits asked this loop
 * wins, slewed up and down at a fixed rate so a limit never snaps the robot, and applied to the shaped stick before the
 * mixer. The winning name is {@link #reason()} (published as {@code Drive/LimitReason}). Each loop: {@link #begin},
 * {@link #ask} each limit that applies, then {@link #update}. Pure, allocation-free.
 */
public final class SpeedBudget {
    /** The named limits. Code order is the log order: append only. */
    public enum Limit {
        /** Nothing asked: full speed. */
        NONE,
        /** LB held (slow drive). */
        SLOW_HOLD,
        /** The lift is up (the lift band). */
        LIFT_BAND,
        /** Auto-fire is armed (off by default until the drivers try it). */
        SHOT_ARMED,
        /** A wall sensor reads a wall close ahead. */
        WALL_NEAR,
        /** An assist's own speed cap. */
        ASSIST,
        /** The forced park's cap. */
        FORCED_PARK
    }

    private double target = 1.0;
    private Limit targetReason = Limit.NONE;
    private double value = 1.0;
    private Limit reason = Limit.NONE;
    private boolean seeded;

    /** Starts a loop: no limit asked yet (full speed). */
    public void begin() {
        target = 1.0;
        targetReason = Limit.NONE;
    }

    /** Asks for a speed scale of at most {@code scale} (0 to 1; NaN is ignored) for reason {@code l}. */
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
     * Slews the limit toward the lowest ask at {@code slewPerS} (scale per second; 0 or less: no slew) over {@code dtS}
     * and returns it. The first call takes the target at once.
     */
    public double update(double dtS, double slewPerS) {
        if (!seeded || slewPerS <= 0.0 || Double.isNaN(dtS)) {
            value = target;
            seeded = true;
        } else {
            double step = slewPerS * Math.max(0.0, dtS);
            value += Math.max(-step, Math.min(step, target - value));
        }
        // the reason is the limit asked now; while slewing back up after a release it is the released name until full
        reason = targetReason != Limit.NONE ? targetReason : value < 1.0 ? reason : Limit.NONE;
        return value;
    }

    /** The limit (0 to 1) after the last {@link #update}. */
    public double value() {
        return value;
    }

    /** The lowest ask of this loop (before the slew). */
    public double target() {
        return target;
    }

    /** The name that sets the limit now ({@link Limit#NONE} at full speed). */
    public Limit reason() {
        return reason;
    }

    /** A new OpMode: full speed, no slew history. */
    public void reset() {
        target = 1.0;
        targetReason = Limit.NONE;
        value = 1.0;
        reason = Limit.NONE;
        seeded = false;
    }
}
