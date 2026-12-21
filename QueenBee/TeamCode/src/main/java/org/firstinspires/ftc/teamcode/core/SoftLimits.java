package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.teamcode.config.QbTuning.Escapement;
import org.firstinspires.ftc.teamcode.config.QbTuning.Flower;
import org.firstinspires.ftc.teamcode.config.QbTuning.Hood;
import org.firstinspires.ftc.teamcode.config.QbTuning.Indexer;

/**
 * Software soft limits for the servo mechanisms (rule 20). The limits are final constants, so a Kinetic tune of a position can
 * never drive a linkage into its printed stops. Every subsystem writes its servo through these. The turret limits are in
 * {@code subsystems.TurretWrap} and the lift limits in {@code superstructure.LiftLogic}. Pure Java.
 * <p>
 * Documented hard-stop seating exceptions: the hood's stow pose rests on its 80 deg stop (R103), and the FLOWER swing may preload
 * up to {@link Flower#MAX_PRELOAD_DEG} into its far stop and seats on its stow stop.
 */
@PortedFrom("skeleton:logic/control/SoftLimits.java")
public final class SoftLimits {
    private SoftLimits() {
    }

    /** Clamps v to lo..hi; a NaN command becomes {@code stowed} (the mechanism's stowed pose), never an extreme. */
    static double clamp(double v, double lo, double hi, double stowed) {
        double x = Double.isNaN(v) ? stowed : v;
        return Math.max(lo, Math.min(hi, x));
    }

    /** A hood shot angle, kept inside the stops ({@link Hood#SOFT_MIN_DEG} to {@link Hood#SOFT_MAX_DEG}). */
    public static double hoodShotDeg(double deg) {
        return clamp(deg, Hood.SOFT_MIN_DEG, Hood.SOFT_MAX_DEG, Hood.SOFT_MAX_DEG);
    }

    /** A hood command: a stow request ({@link Hood#STOW_DEG} or more) seats on the 80 deg stop; anything else is a shot angle. */
    public static double hoodCommandDeg(double deg) {
        if (Double.isNaN(deg) || deg >= Hood.STOW_DEG) {
            return Hood.STOW_DEG;
        }
        return hoodShotDeg(deg);
    }

    /**
     * An escapement pad angle (deg from the open stop), {@link Escapement#STOP_MARGIN_DEG} inside both stops; a NaN
     * command becomes the open command (the rest), never a stop.
     */
    public static double escapementDeg(double deg) {
        double lo = Escapement.OPEN_STOP_DEG + Escapement.STOP_MARGIN_DEG;
        double hi = Escapement.CLAMPED_STOP_DEG - Escapement.STOP_MARGIN_DEG;
        return clamp(deg, lo, hi, lo);
    }

    /** {@link #escapementDeg} in radians (the superstructure is SI). */
    public static double escapementRad(double rad) {
        return Math.toRadians(escapementDeg(Math.toDegrees(rad)));
    }

    /** A FLOWER swing angle b (deg): from the far stop less the largest preload, up to the stow stop. */
    public static double flowerSwingDeg(double b) {
        return clamp(b, Flower.FAR_STOP_DEG - Flower.MAX_PRELOAD_DEG, Flower.STOW_DEG, Flower.STOW_DEG);
    }

    /** A FLOWER bolt and post drum position, inside the line travel. */
    public static double boltPos(double pos) {
        return clamp(pos, Flower.BOLT_MIN_POS, Flower.BOLT_MAX_POS, Flower.POST_UP_POS);
    }

    /** A gate servo position, inside the finger slide's ends. */
    public static double gatePos(double pos) {
        return clamp(pos, Indexer.GATE_MIN_POS, Indexer.GATE_MAX_POS, Indexer.GATE_CLOSED_POS);
    }
}
