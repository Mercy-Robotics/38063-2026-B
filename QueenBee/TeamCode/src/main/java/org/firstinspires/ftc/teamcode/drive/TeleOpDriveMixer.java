package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * TeleOp stick shaping: a radial deadband, squared translation and turn, the speed scale, and the field-centric
 * rotation with skew compensation. Outputs are robot-frame powers.
 */
public final class TeleOpDriveMixer {
    /** Stick magnitude that takes over from an assist, held for {@link #HARD_PUSH_S}. */
    public static final double HARD_PUSH = 0.6;
    public static final double HARD_PUSH_S = 0.15;

    /** Used when the tuning view lacks the field. */
    public static final double DEADBAND = 0.05;
    /** Used when the tuning view lacks the field. */
    public static final double TURN_SCALE = 0.9;
    /** While COLLECT is held. */
    public static final double COLLECT_TURN_SCALE = 0.5;
    /** Skew compensation: the drive vector turns back by the turn rate times this (s). */
    public static final double SKEW_TAU_S = 0.03;

    private final TuningView view;
    private final int slotDeadband;
    private final int slotTurnScale;

    private double fwd;
    private double left;
    private double turn;

    public TeleOpDriveMixer(TuningView view) {
        this.view = view;
        slotDeadband = slot(view, "TeleOp.STICK_DEADBAND");
        slotTurnScale = slot(view, "TeleOp.TURN_SCALE");
    }

    private static int slot(TuningView v, String name) {
        return v == null ? -1 : v.slotOf(name, 0);
    }

    private double tuned(int slot, double fallback) {
        return slot >= 0 ? view.getDouble(slot) : fallback;
    }

    private static double clean(double v) {
        return Double.isNaN(v) || Double.isInfinite(v) ? 0.0 : Math.max(-1.0, Math.min(1.0, v));
    }

    public static double shapeMagnitude(double m, double deadband) {
        if (!(m > deadband)) {
            return 0.0;
        }
        double r = Math.min(1.0, (m - deadband) / (1.0 - deadband));
        return r * r;
    }

    public static double shapeTurn(double t, double scale) {
        double v = clean(t);
        return Math.signum(v) * v * v * scale;
    }

    /**
     * One loop; sticks are -1 to 1, up, left, and counterclockwise positive.
     * @param headingRad the heading in the driver's frame (NaN: robot-centric)
     * @param turnRateRadPerS NaN: no skew compensation
     */
    public void mix(double stickFwd, double stickLeft, double stickTurn, boolean collecting, boolean fieldCentric,
                    double headingRad, double turnRateRadPerS, double speedScale) {
        double x = clean(stickFwd);
        double y = clean(stickLeft);
        double m = StrictMath.hypot(x, y);
        double shaped = shapeMagnitude(Math.min(1.0, m), tuned(slotDeadband, DEADBAND));
        double scale = Double.isNaN(speedScale) ? 0.0 : Math.max(0.0, Math.min(1.0, speedScale));
        double ux = m > 1e-12 ? x / m : 0.0;
        double uy = m > 1e-12 ? y / m : 0.0;
        double f = ux * shaped * scale;
        double l = uy * shaped * scale;
        double t = shapeTurn(stickTurn, tuned(slotTurnScale, TURN_SCALE));
        if (collecting) {
            t *= COLLECT_TURN_SCALE;
        }
        t *= scale;
        if (fieldCentric && Double.isFinite(headingRad)) {
            double rot = -headingRad;
            if (Double.isFinite(turnRateRadPerS)) {
                rot -= turnRateRadPerS * SKEW_TAU_S;
            }
            double c = StrictMath.cos(rot);
            double s = StrictMath.sin(rot);
            double rf = f * c - l * s;
            double rl = f * s + l * c;
            f = rf;
            l = rl;
        }
        fwd = f;
        left = l;
        turn = t;
    }

    public double forward() {
        return fwd;
    }

    public double left() {
        return left;
    }

    public double turn() {
        return turn;
    }

    /** The stick takeover: a hard push takes the drive from an assist until the assist's button is released. */
    public static final class HardPush {
        private double overS;
        private boolean takenOver;

        /** Call each loop with the raw stick magnitude; true while the driver has taken over. */
        public boolean update(double stickMagnitude, boolean assistHeld, double dtS) {
            if (!assistHeld) {
                overS = 0.0;
                takenOver = false;
                return false;
            }
            double dt = Double.isNaN(dtS) || dtS < 0.0 ? 0.0 : dtS;
            if (stickMagnitude > HARD_PUSH) {
                overS += dt;
            } else {
                overS = 0.0;
            }
            if (overS >= HARD_PUSH_S - 1e-9) {
                takenOver = true;
            }
            return takenOver;
        }

        public boolean takenOver() {
            return takenOver;
        }

        public void reset() {
            overS = 0.0;
            takenOver = false;
        }
    }
}
