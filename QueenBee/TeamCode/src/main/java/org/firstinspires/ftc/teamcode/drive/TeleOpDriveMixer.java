package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * TeleOp stick shaping and frame (PORT-MAP.md 6.1; ARCHITECTURE.md 12; championship D4), the same in every mode:
 * <ul>
 *   <li>translation: a radial deadband ({@link #DEADBAND}, on the magnitude, not each axis), rescaled to 0..1 past it,
 *   then squared with the direction kept, so a full diagonal has magnitude 1;</li>
 *   <li>turn: sign x squared x {@link #TURN_SCALE}, halved ({@link #COLLECT_TURN_SCALE}) while COLLECT is held;</li>
 *   <li>field-centric (default) or robot-centric; field-centric rotates by minus the heading, and skew compensation
 *   rotates the drive vector by minus (turn rate x tau), tau {@link #SKEW_TAU_S} [TUNE by the spin-and-translate run];</li>
 *   <li>the {@code SpeedBudget} scale applies to the shaped translation and turn, before the mixer.</li>
 * </ul>
 * Tunables come from the step-3 view ({@code TeleOp.STICK_DEADBAND}, {@code TURN_SCALE}, {@code COLLECT_TURN_FACTOR},
 * {@code SKEW_TAU_S}); the class defaults below stand in when a view lacks them (a bare test). Results are read with
 * {@link #forward()}, {@link #left()}, {@link #turn()} (robot frame, power units). {@link HardPush} is the stick
 * takeover of PORT-MAP.md 6.6 row 6. Pure, allocation-free.
 */
public final class TeleOpDriveMixer {
    /** Radial deadband on the left stick magnitude [TUNE]. */
    public static final double DEADBAND = 0.05;
    /** Turn scale after squaring [TUNE]. */
    public static final double TURN_SCALE = 0.9;
    /** Turn multiplier while COLLECT is held [TUNE]. */
    public static final double COLLECT_TURN_SCALE = 0.5;
    /** Skew compensation time constant (s) [TUNE]. */
    public static final double SKEW_TAU_S = 0.03;

    private final TuningView view;
    private final int slotDeadband;
    private final int slotTurnScale;
    private final int slotCollectTurn;
    private final int slotTau;

    private double fwd;
    private double left;
    private double turn;

    public TeleOpDriveMixer(TuningView view) {
        this.view = view;
        slotDeadband = slot(view, "TeleOp.STICK_DEADBAND");
        slotTurnScale = slot(view, "TeleOp.TURN_SCALE");
        slotCollectTurn = slot(view, "TeleOp.COLLECT_TURN_FACTOR");
        slotTau = slot(view, "TeleOp.SKEW_TAU_S");
    }

    private static int slot(TuningView v, String name) {
        return v == null ? -1 : v.slotOf(name, 0);
    }

    private double tuned(int slot, double fallback) {
        return slot >= 0 ? view.getDouble(slot) : fallback;
    }

    private static double finite(double v) {
        return Double.isNaN(v) || Double.isInfinite(v) ? 0.0 : Math.max(-1.0, Math.min(1.0, v));
    }

    /** The shaped magnitude of a stick push of magnitude {@code m} (0..1). */
    public static double shapeMagnitude(double m, double deadband) {
        if (!(m > deadband)) {
            return 0.0;
        }
        double r = Math.min(1.0, (m - deadband) / (1.0 - deadband));
        return r * r;
    }

    /** The shaped turn of a stick value {@code t} (-1..1). */
    public static double shapeTurn(double t, double scale) {
        double v = finite(t);
        return Math.signum(v) * v * v * scale;
    }

    /**
     * One loop.
     *
     * @param stickFwd     the driver's forward push (up positive), -1..1
     * @param stickLeft    the driver's left push, -1..1
     * @param stickTurn    the driver's counterclockwise turn push, -1..1
     * @param collecting   COLLECT held (the turn is halved)
     * @param fieldCentric true for field-centric drive
     * @param headingRad   the field heading used for field-centric drive (the driver's frame; NaN: robot-centric)
     * @param turnRateRadPerS the measured turn rate (skew compensation; NaN: none)
     * @param speedScale   the {@code SpeedBudget} limit 0..1
     */
    public void mix(double stickFwd, double stickLeft, double stickTurn, boolean collecting, boolean fieldCentric,
                    double headingRad, double turnRateRadPerS, double speedScale) {
        double x = finite(stickFwd);
        double y = finite(stickLeft);
        double m = StrictMath.hypot(x, y);
        double shaped = shapeMagnitude(Math.min(1.0, m), tuned(slotDeadband, DEADBAND));
        double scale = Double.isNaN(speedScale) ? 0.0 : Math.max(0.0, Math.min(1.0, speedScale));
        double ux = m > 1e-12 ? x / m : 0.0;
        double uy = m > 1e-12 ? y / m : 0.0;
        double f = ux * shaped * scale;
        double l = uy * shaped * scale;
        double t = shapeTurn(stickTurn, tuned(slotTurnScale, TURN_SCALE));
        if (collecting) {
            t *= tuned(slotCollectTurn, COLLECT_TURN_SCALE);
        }
        t *= scale;
        if (fieldCentric && !Double.isNaN(headingRad) && !Double.isInfinite(headingRad)) {
            double rot = -headingRad;
            if (!Double.isNaN(turnRateRadPerS) && !Double.isInfinite(turnRateRadPerS)) {
                rot -= turnRateRadPerS * tuned(slotTau, SKEW_TAU_S);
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

    /**
     * The stick takeover (PORT-MAP.md 6.2 and 6.6 row 6; StarterBot rule): a left-stick push over {@code HARD_PUSH} (0.6)
     * for {@code HARD_PUSH_S} (0.15 s) takes the drive back from any assist but the forced park; the driver then drives
     * robot-centric until the assist's button is released. {@link #update} each loop with the raw stick magnitude and
     * whether an assist button is held; {@link #takenOver} stays true until that button is released. Tunables
     * {@code TeleOp.HARD_PUSH} and {@code TeleOp.HARD_PUSH_S} through the step-3 view (defaults when a view lacks
     * them). Pure, allocation-free.
     */
    public static final class HardPush {
        /** Default push magnitude (PORT-MAP.md 6.2). */
        public static final double PUSH = 0.6;
        /** Default push time (s). */
        public static final double PUSH_S = 0.15;

        private final TuningView view;
        private final int slotPush;
        private final int slotPushS;
        private double overS;
        private boolean takenOver;

        public HardPush(TuningView view) {
            this.view = view;
            slotPush = slot(view, "TeleOp.HARD_PUSH");
            slotPushS = slot(view, "TeleOp.HARD_PUSH_S");
        }

        /**
         * One loop.
         *
         * @param stickMagnitude the raw left-stick magnitude (0..1; NaN reads as 0)
         * @param assistHeld     an assist button is held this loop
         * @param dtS            loop time (s)
         * @return true while the driver has taken over
         */
        public boolean update(double stickMagnitude, boolean assistHeld, double dtS) {
            if (!assistHeld) {
                overS = 0.0;
                takenOver = false;
                return false;
            }
            double push = slotPush >= 0 ? view.getDouble(slotPush) : PUSH;
            double need = slotPushS >= 0 ? view.getDouble(slotPushS) : PUSH_S;
            double dt = Double.isNaN(dtS) || dtS < 0.0 ? 0.0 : dtS;
            if (stickMagnitude > push) {
                overS += dt;
            } else {
                overS = 0.0;
            }
            if (overS >= need - 1e-9) {
                takenOver = true;
            }
            return takenOver;
        }

        /** The driver took over (until the assist button is released). */
        public boolean takenOver() {
            return takenOver;
        }

        public void reset() {
            overS = 0.0;
            takenOver = false;
        }
    }
}
