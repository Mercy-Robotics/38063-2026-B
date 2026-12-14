package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.QbTuning.Turret;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.TurretWrap;

/**
 * Hard-stop homing for the turret (rule 20: no zero switch). Pure Java: call {@link #start} once, then {@link #update} every loop
 * with the raw Through Bore angle, and send {@link #power()} to both servos.
 * <ol>
 *   <li>PROBE: drive away from the negative stop at +{@link Turret#HOME_POWER} until the Through Bore has moved
 *       {@link Turret#HOME_PROBE_DEG}. If it does not move within {@link Turret#HOME_SPINUP_SEC} +
 *       {@link Turret#HOME_MOVE_MARGIN_SEC}, try the other way once (the turret may sit on its positive stop). No motion either
 *       way is a FAULT: the Through Bore is unplugged or the servos have no power. The probe is what tells "already on the stop"
 *       from "encoder unplugged". Motion of {@link Turret#HOME_PROBE_DEG} against the probe's power is also a FAULT
 *       ({@link Turret#ENCODER_SIGN} is wrong), so the seek can never zero on the positive stop.</li>
 *   <li>SEEK_STOP: drive at -{@link Turret#HOME_POWER} toward the negative stop ring. Once {@link Turret#HOME_SPINUP_SEC} has
 *       passed, a Through Bore speed under {@link Turret#HOME_STALL_DEG_PER_SEC} held for {@link Turret#HOME_STALL_SEC} is the
 *       stop: the zero is set there to {@link Turret#HOME_STOP_DEG}. No stall within {@link Turret#HOME_TIMEOUT_SEC} is a
 *       FAULT.</li>
 *   <li>BACK_OFF: closed loop to {@link Turret#HOME_STOP_DEG} + {@link Turret#HOME_BACKOFF_DEG}, clamped inside the soft limit.
 *       DONE when within {@link Turret#AIM_TOLERANCE_DEG} (or after {@link Turret#HOME_TIMEOUT_SEC}: the zero is already
 *       good).</li>
 * </ol>
 */
@PortedFrom("skeleton:logic/turret/TurretHoming.java")
public final class TurretHoming {
    public enum State { IDLE, PROBE, SEEK_STOP, BACK_OFF, DONE, FAULT }

    private final TurretController backOff = new TurretController();
    private State state = State.IDLE;
    private String fault = "";
    private double power;
    private double phaseStartSec;
    private double probeStartRaw;
    private int probeDir;
    private double lastRaw = Double.NaN;
    private double lastSec;
    private double stalledSinceSec = Double.NaN;

    /** Starts homing from the raw angle now. */
    public void start(double rawDeg, double nowSec) {
        state = State.PROBE;
        fault = "";
        power = 0.0;
        probeDir = 1;
        probeStartRaw = rawDeg;
        phaseStartSec = nowSec;
        lastRaw = rawDeg;
        lastSec = nowSec;
        stalledSinceSec = Double.NaN;
        backOff.reset();
    }

    /** Stops homing without a zero (back to IDLE). */
    public void cancel() {
        state = State.IDLE;
        power = 0.0;
    }

    /**
     * One loop.
     *
     * @return true on the loop the zero is set at the stop
     */
    public boolean update(double rawDeg, double nowSec, TurretZero zero) {
        double dt = nowSec - lastSec;
        double speed = dt > 1e-6 ? Math.abs(rawDeg - lastRaw) / dt : Double.NaN;
        lastRaw = rawDeg;
        lastSec = nowSec;
        double inPhase = nowSec - phaseStartSec;
        boolean zeroed = false;
        switch (state) {
            case PROBE:
                double moved = (rawDeg - probeStartRaw) * probeDir;
                if (moved <= -Turret.HOME_PROBE_DEG) {
                    // The Through Bore counts against the servo power: the seek would drive into the positive stop and set
                    // the zero there, 400 deg off, and every closed loop would run away.
                    fail("Turret encoder reads backward: flip Turret.ENCODER_SIGN");
                } else if (moved >= Turret.HOME_PROBE_DEG) {
                    enter(State.SEEK_STOP, nowSec);
                    power = -Turret.HOME_POWER;
                } else if (inPhase > Turret.HOME_SPINUP_SEC + Turret.HOME_MOVE_MARGIN_SEC) {
                    if (probeDir > 0) {
                        probeDir = -1;
                        probeStartRaw = rawDeg;
                        phaseStartSec = nowSec;
                        power = -Turret.HOME_POWER;
                    } else {
                        fail("Turret did not move: check the Through Bore lead (frontLeft (enc: turret)) and the servos");
                    }
                } else {
                    power = probeDir * Turret.HOME_POWER;
                }
                break;
            case SEEK_STOP:
                if (inPhase > Turret.HOME_TIMEOUT_SEC) {
                    fail("Turret did not find its hard stop (timeout)");
                    break;
                }
                power = -Turret.HOME_POWER;
                if (inPhase >= Turret.HOME_SPINUP_SEC && !Double.isNaN(speed) && speed < Turret.HOME_STALL_DEG_PER_SEC) {
                    if (Double.isNaN(stalledSinceSec)) {
                        stalledSinceSec = nowSec;
                    }
                    if (nowSec - stalledSinceSec >= Turret.HOME_STALL_SEC) {
                        zero.setZero(rawDeg, Turret.HOME_STOP_DEG);
                        zeroed = true;
                        enter(State.BACK_OFF, nowSec);
                        power = backOffPower(rawDeg, nowSec, zero);
                    }
                } else {
                    stalledSinceSec = Double.NaN;
                }
                break;
            case BACK_OFF:
                double angle = zero.angle(rawDeg);
                if (Math.abs(backOffTargetDeg() - angle) <= Turret.AIM_TOLERANCE_DEG || inPhase > Turret.HOME_TIMEOUT_SEC) {
                    state = State.DONE;
                    power = 0.0;
                } else {
                    power = backOffPower(rawDeg, nowSec, zero);
                }
                break;
            default:
                power = 0.0;
                break;
        }
        return zeroed;
    }

    private double backOffPower(double rawDeg, double nowSec, TurretZero zero) {
        return backOff.power(backOffTargetDeg(), zero.angle(rawDeg), nowSec);
    }

    /** The back-off angle: HOME_STOP_DEG + HOME_BACKOFF_DEG, clamped inside the soft limit. */
    public static double backOffTargetDeg() {
        return TurretWrap.clampSoft(Turret.HOME_STOP_DEG + Turret.HOME_BACKOFF_DEG);
    }

    private void enter(State s, double nowSec) {
        state = s;
        phaseStartSec = nowSec;
        stalledSinceSec = Double.NaN;
    }

    private void fail(String why) {
        state = State.FAULT;
        fault = why;
        power = 0.0;
    }

    public State state() {
        return state;
    }

    public double power() {
        return power;
    }

    /** Homing in progress (the turret must not track or fire). */
    public boolean busy() {
        return state == State.PROBE || state == State.SEEK_STOP || state == State.BACK_OFF;
    }

    public boolean faulted() {
        return state == State.FAULT;
    }

    /** Why the last homing failed ("" if it did not). */
    public String faultReason() {
        return fault;
    }
}
