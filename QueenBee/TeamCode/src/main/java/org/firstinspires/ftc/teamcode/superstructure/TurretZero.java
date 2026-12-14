package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * The turret's encoder zero: the offset (deg) added to the raw Through Bore angle. Rule 20: there is no zero switch and
 * (decision 16) no potentiometer. The zero comes only from the hard stop:
 * <ul>
 *   <li>{@link #setByHandAtStop}: INIT, with no motion. Before the match the team turns the turret by hand against ONE hard
 *       stop, the left stop ({@code Turret.HOME_STOP_DEG}, -200 deg), and the code zeros there. This is the normal source.</li>
 *   <li>{@link #setZero}: the driver's fallback stall homing found the stop ({@link TurretHoming}, TeleOp MANUAL only).</li>
 *   <li>{@link #carry}: an offset carried from an earlier zero in this app process (AUTO STOP into TeleOp).</li>
 * </ul>
 * Every source is a zero at the hard stop, so each one lets the turret track and fire. Pure Java.
 */
@PortedFrom("skeleton:logic/turret/TurretZero.java")
public final class TurretZero {
    /** Where the zero came from. */
    public enum Source { NONE, HAND_AT_STOP, STALL_AT_STOP, CARRIED }

    private double offsetDeg;
    private Source source = Source.NONE;

    /** The stall homing found the stop: the raw reading {@code rawDeg} is the true angle {@code trueDeg}. */
    public void setZero(double rawDeg, double trueDeg) {
        offsetDeg = trueDeg - rawDeg;
        source = Source.STALL_AT_STOP;
    }

    /**
     * INIT (AUTO or TeleOp), no motion: the team has turned the turret by hand against the stop at {@code stopDeg}, so the raw
     * reading now is that angle. The pre-match checklist asks for it ({@code Turret.PREMATCH_CHECK}).
     */
    public void setByHandAtStop(double rawDeg, double stopDeg) {
        offsetDeg = stopDeg - rawDeg;
        source = Source.HAND_AT_STOP;
    }

    /** TeleOp INIT: the offset carried from a zero earlier in this app process. */
    public void carry(double offset) {
        offsetDeg = offset;
        source = Source.CARRIED;
    }

    /** Forgets the zero (before a re-home). */
    public void clear() {
        offsetDeg = 0.0;
        source = Source.NONE;
    }

    /** Turret angle (deg) from a raw encoder angle. */
    public double angle(double rawDeg) {
        return rawDeg + offsetDeg;
    }

    /** The current offset (deg): true angle = raw + offset. Carried from AUTO STOP into TeleOp. */
    public double offsetDeg() {
        return offsetDeg;
    }

    /** True once any zero is set. */
    public boolean homed() {
        return source != Source.NONE;
    }

    /** True once the zero came from the hard stop (by hand, by a stall, or carried from either). The turret may then track and fire. */
    public boolean zeroedAtStop() {
        return source != Source.NONE;
    }

    public Source source() {
        return source;
    }
}
