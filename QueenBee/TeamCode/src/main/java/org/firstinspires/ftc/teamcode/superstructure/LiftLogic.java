package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.QbTuning.Lift;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * The 150 mm lift (concept-H.md 2.4 and 5; spec-shooter.md 8). Hard-stop homing with no switches (rule 20):
 * <ul>
 *   <li>AUTO INIT: the deck rests on its lower stop, so the encoder is zeroed there with no motion (R103); at PLAY a short
 *       down-stall confirms it ({@link #startHoming}).</li>
 *   <li>TeleOp INIT: a zero carried from the last OpMode is kept only if it puts the lift within {@link Lift#CARRY_TOLERANCE_MM}
 *       of its lower stop ({@link #acceptCarriedZero}); otherwise (Expansion Hub encoder reset, lift left raised) PLAY
 *       re-homes.</li>
 *   <li>Homing: drive down at {@link Lift#HOME_POWER}; after {@link Lift#HOME_SPINUP_SEC}, a stall held
 *       {@link Lift#HOME_STALL_SEC} is the lower stop. No stall within {@link Lift#HOME_TIMEOUT_SEC} is a FAULT (power 0, every
 *       request ignored, status error) until a re-home succeeds.</li>
 *   <li>Soft limits: every target is clamped to {@link Lift#SOFT_MIN_MM} to {@link Lift#SOFT_MAX_MM}; no upward power at or
 *       above SOFT_MAX_MM and no downward power at or below SOFT_MIN_MM. Power held with no encoder motion is a FAULT.</li>
 * </ul>
 * Moves (policy, {@link #request}):
 * <ul>
 *   <li>Raise only while the robot is slower than {@link QbTuning.Drive#STILL_SPEED_MPS}.</li>
 *   <li>Lower on a hard brake, a hard stick push, or before PARK, and only when the webcam sees nothing on the side sheds
 *       (review R2). If the webcam is not healthy the sheds are unknown: the lower goes ahead (a raised robot at speed risks a tip,
 *       0.50 g limit) and {@link #loweredBlind()} turns on a driver warning. The TeleOp does not raise the lift by itself while
 *       the webcam is not healthy, so a blind lower happens only after a MANUAL or AUTO raise.</li>
 *   <li>Flywheel spin-up waits {@link Lift#SPINUP_STAGGER_SEC} after a move (brownout stagger).</li>
 * </ul>
 * Pure Java: feed ticks and time, read {@link #power()}.
 */
@PortedFrom("skeleton:logic/lift/LiftLogic.java")
public final class LiftLogic {
    public enum State { UNHOMED, HOMING, READY, FAULT }

    public enum Request { NONE, RAISE, LOWER, LOWER_FORCED }

    private State state = State.UNHOMED;
    private double zeroTicks;
    private double targetMm = Lift.DOWN_MM;
    private double positionMm;
    private double power;
    private double lastMoveSec = -99.0;
    private double homeStartSec;
    private double stalledSinceSec = Double.NaN;
    private double lastTicks = Double.NaN;
    private double lastSec;
    private boolean loweredBlind;
    private String fault = "";
    private double motionSinceSec = Double.NaN;
    private double motionStartTicks;

    /** A target clamped to the soft limits. */
    public static double clampTarget(double mm) {
        return Math.max(Lift.SOFT_MIN_MM, Math.min(Lift.SOFT_MAX_MM, mm));
    }

    /** AUTO INIT (or the end of a stall home): the deck is on its lower stop, zero here (no motion). */
    public void zeroHere(double ticks) {
        zeroTicks = ticks;
        state = State.READY;
        targetMm = clampTarget(Lift.DOWN_MM);
        positionMm = 0.0;
        fault = "";
        motionSinceSec = Double.NaN;
    }

    /**
     * TeleOp INIT: keeps the zero carried from the last OpMode only if the encoder now reads the lift within
     * {@link Lift#CARRY_TOLERANCE_MM} of its lower stop. Otherwise the lift stays UNHOMED and PLAY homes it.
     *
     * @return true if the carried zero was kept
     */
    public boolean acceptCarriedZero(double carriedZeroTicks, double ticksNow) {
        double mm = (ticksNow - carriedZeroTicks) / Lift.TICKS_PER_MM;
        if (Math.abs(mm - Lift.SOFT_MIN_MM) <= Lift.CARRY_TOLERANCE_MM) {
            zeroHere(carriedZeroTicks);
            positionMm = mm;
            return true;
        }
        state = State.UNHOMED;
        return false;
    }

    /** Starts the slow downward stall home (also the PLAY confirm after an AUTO INIT zero, and the MANUAL re-home). */
    public void startHoming(double nowSec) {
        state = State.HOMING;
        homeStartSec = nowSec;
        stalledSinceSec = Double.NaN;
        fault = "";
    }

    /** A move request with the webcam known healthy (see {@link #request(Request, double, boolean, boolean, double)}). */
    public void request(Request r, double robotSpeedMps, boolean shedsClear, double nowSec) {
        request(r, robotSpeedMps, true, shedsClear, nowSec);
    }

    /**
     * A move request with its conditions.
     *
     * @param robotSpeedMps chassis speed
     * @param shedsKnown    the webcam is healthy, so {@code shedsClear} means something
     * @param shedsClear    webcam sees nothing on the side sheds
     */
    public void request(Request r, double robotSpeedMps, boolean shedsKnown, boolean shedsClear, double nowSec) {
        if (state != State.READY) {
            return;
        }
        double old = targetMm;
        switch (r) {
            case RAISE:
                if (robotSpeedMps < QbTuning.Drive.STILL_SPEED_MPS) {
                    targetMm = clampTarget(Lift.UP_MM);
                }
                break;
            case LOWER:
                if (shedsClear || !shedsKnown) {
                    if (!shedsKnown && targetMm > clampTarget(Lift.DOWN_MM)) {
                        loweredBlind = true;
                    }
                    targetMm = clampTarget(Lift.DOWN_MM);
                }
                break;
            case LOWER_FORCED:
                targetMm = clampTarget(Lift.DOWN_MM);
                break;
            default:
                break;
        }
        if (old != targetMm) {
            lastMoveSec = nowSec;
        }
    }

    public void update(double ticks, double nowSec) {
        double dt = Double.isNaN(lastTicks) ? 0.0 : nowSec - lastSec;
        double speed = (dt > 1e-3) ? Math.abs(ticks - lastTicks) / dt : Double.NaN;
        lastTicks = ticks;
        lastSec = nowSec;
        switch (state) {
            case UNHOMED:
            case FAULT:
                power = 0.0;
                return;
            case HOMING:
                if (nowSec - homeStartSec > Lift.HOME_TIMEOUT_SEC) {
                    fail("Lift did not find its lower stop (timeout)");
                    return;
                }
                power = Lift.HOME_POWER;
                if (!Double.isNaN(speed) && speed < Lift.HOME_STALL_TICKS_PER_SEC
                        && nowSec - homeStartSec >= Lift.HOME_SPINUP_SEC) {
                    if (Double.isNaN(stalledSinceSec)) {
                        stalledSinceSec = nowSec;
                    }
                    if (nowSec - stalledSinceSec >= Lift.HOME_STALL_SEC) {
                        zeroHere(ticks);
                        power = 0.0;
                        lastMoveSec = nowSec;
                    }
                } else {
                    stalledSinceSec = Double.NaN;
                }
                return;
            default:
                positionMm = (ticks - zeroTicks) / Lift.TICKS_PER_MM;
                targetMm = clampTarget(targetMm);
                double err = targetMm - positionMm;
                double out = Lift.KP_PER_MM * err + Lift.KG;
                if (targetMm <= Lift.SOFT_MIN_MM + 0.5 && positionMm <= Lift.TOLERANCE_MM) {
                    out = 0.0;  // on the lower stop at zero power
                }
                out = Math.max(-Lift.MAX_POWER, Math.min(Lift.MAX_POWER, out));
                power = limit(out, positionMm);
                if (Math.abs(err) > Lift.TOLERANCE_MM) {
                    lastMoveSec = Math.max(lastMoveSec, nowSec);
                }
                checkMotion(ticks, nowSec);
        }
    }

    /** Soft limits: no upward power at or above SOFT_MAX_MM, no downward power at or below SOFT_MIN_MM. */
    public static double limit(double power, double positionMm) {
        if (positionMm >= Lift.SOFT_MAX_MM && power > 0) {
            return 0.0;
        }
        if (positionMm <= Lift.SOFT_MIN_MM && power < 0) {
            return 0.0;
        }
        return power;
    }

    /** Power held with no encoder travel: the encoder lead is off or the lift is jammed. FAULT (power 0). */
    private void checkMotion(double ticks, double nowSec) {
        if (Math.abs(power) < Lift.MOTION_CHECK_POWER) {
            motionSinceSec = Double.NaN;
            return;
        }
        if (Double.isNaN(motionSinceSec)) {
            motionSinceSec = nowSec;
            motionStartTicks = ticks;
        } else if (Math.abs(ticks - motionStartTicks) >= Lift.MOTION_MIN_TICKS) {
            motionSinceSec = nowSec;
            motionStartTicks = ticks;
        } else if (nowSec - motionSinceSec >= Lift.MOTION_CHECK_SEC) {
            fail("Lift does not move under power: check the lift (enc) lead or a jam");
        }
    }

    private void fail(String why) {
        state = State.FAULT;
        fault = why;
        power = 0.0;
        stalledSinceSec = Double.NaN;
        motionSinceSec = Double.NaN;
    }

    /** Why the lift is in FAULT ("" if it is not). */
    public String faultReason() {
        return fault;
    }

    /** Homing in progress. */
    public boolean busy() {
        return state == State.HOMING;
    }

    /** The encoder reading at the lower stop (carried from STOP into the next OpMode). */
    public double zeroTicks() {
        return zeroTicks;
    }

    public State state() {
        return state;
    }

    public double power() {
        return power;
    }

    public double positionMm() {
        return positionMm;
    }

    public double targetMm() {
        return targetMm;
    }

    public boolean atTarget() {
        return state == State.READY && Math.abs(targetMm - positionMm) <= Lift.TOLERANCE_MM;
    }

    /** The raised shot tables apply (lift up and at target). */
    public boolean raised() {
        return atTarget() && targetMm >= clampTarget(Lift.UP_MM) - Lift.TOLERANCE_MM;
    }

    /** Lift on its lower stop. */
    public boolean down() {
        return state == State.READY && positionMm <= Lift.TOLERANCE_MM;
    }

    /** True once a lower went ahead without a healthy webcam (sheds unchecked): show a driver warning. */
    public boolean loweredBlind() {
        return loweredBlind;
    }

    /** Seconds since the lift last moved or was told to move (flywheel stagger). */
    public double sinceMove(double nowSec) {
        return nowSec - lastMoveSec;
    }
}
