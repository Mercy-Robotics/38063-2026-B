package org.firstinspires.ftc.teamcode.check;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;

/**
 * QB Turret Tuning, the pure program behind the thin SDK shell (PORT-MAP.md 6.5, Kinetic request G7 adapter; robot on
 * blocks). Declared keys: D-pad right and left queue a step of +30 or -30 deg; Y queues the sweep -170 to +170 deg; A
 * confirms each queued move. The power is clamped to {@link #POWER_CLAMP}. The turret needs a valid zero (the INIT
 * confirm on the -200 deg stop): without one nothing moves. <b>The one button rule</b>: X, B, BACK, or any undeclared
 * button stops every output the same loop; A starts again. Each move times out. Pure, allocation-free.
 */
public final class TurretTuningProgram {
    public static final int DECLARED = GamepadInputs.A | GamepadInputs.DPAD_RIGHT | GamepadInputs.DPAD_LEFT
            | GamepadInputs.Y;
    public static final double STEP_DEG = 30.0;
    public static final double SWEEP_LOW_DEG = -170.0;
    public static final double SWEEP_HIGH_DEG = 170.0;
    public static final double POWER_CLAMP = 0.6;
    /** Arrived inside this band (deg). */
    public static final double ARRIVE_DEG = 2.0;
    /** A move times out after its travel at this speed plus a margin. */
    public static final double MIN_SPEED_DEG_PER_S = 30.0;
    public static final double TIMEOUT_MARGIN_S = 2.0;
    /** The soft limit the steps stay inside. */
    public static final double SOFT_LIMIT_DEG = 190.0;

    public enum Phase { IDLE, QUEUED, MOVING, SWEEP_LOW, SWEEP_HIGH, STOPPED, TIMED_OUT }

    private Phase phase = Phase.IDLE;
    private double queuedDeg = Double.NaN;
    private boolean queuedSweep;
    private double targetDeg = Double.NaN;
    private double sinceS;
    private double timeoutS;
    private int lastButtons;

    /** One loop: the buttons, the measured angle (deg; NaN without a valid zero), the time. */
    public void update(GamepadInputs g, double angleDeg, double tS) {
        int now = g.buttons[0] | g.buttons[1];
        int pressed = now & ~lastButtons;
        lastButtons = now;
        if (GateTuningProgram.stopKey(g, DECLARED)) {
            stop();
            return;
        }
        if (Double.isNaN(angleDeg)) {
            // no zero: nothing moves
            if (phase != Phase.STOPPED) {
                phase = Phase.IDLE;
            }
            targetDeg = Double.NaN;
            return;
        }
        if (phase == Phase.STOPPED || phase == Phase.TIMED_OUT) {
            if ((pressed & GamepadInputs.A) != 0) {
                phase = Phase.IDLE;
            }
            targetDeg = Double.NaN;
            return;
        }
        if (phase == Phase.IDLE || phase == Phase.QUEUED) {
            if ((pressed & GamepadInputs.DPAD_RIGHT) != 0) {
                queue(angleDeg + STEP_DEG);
            } else if ((pressed & GamepadInputs.DPAD_LEFT) != 0) {
                queue(angleDeg - STEP_DEG);
            } else if ((pressed & GamepadInputs.Y) != 0) {
                queuedSweep = true;
                queuedDeg = SWEEP_LOW_DEG;
                phase = Phase.QUEUED;
            } else if ((pressed & GamepadInputs.A) != 0 && phase == Phase.QUEUED) {
                begin(queuedSweep ? Phase.SWEEP_LOW : Phase.MOVING, queuedDeg, angleDeg, tS);
            }
            return;
        }
        if (Math.abs(angleDeg - targetDeg) <= ARRIVE_DEG) {
            if (phase == Phase.SWEEP_LOW) {
                begin(Phase.SWEEP_HIGH, SWEEP_HIGH_DEG, angleDeg, tS);
            } else {
                phase = Phase.IDLE;
                targetDeg = Double.NaN;
            }
        } else if (tS - sinceS >= timeoutS - 1e-9) {
            phase = Phase.TIMED_OUT;
            targetDeg = Double.NaN;
        }
    }

    private void queue(double deg) {
        queuedDeg = Math.max(-SOFT_LIMIT_DEG, Math.min(SOFT_LIMIT_DEG, deg));
        queuedSweep = false;
        phase = Phase.QUEUED;
    }

    private void begin(Phase p, double target, double angleDeg, double tS) {
        phase = p;
        targetDeg = target;
        sinceS = tS;
        timeoutS = Math.abs(target - angleDeg) / MIN_SPEED_DEG_PER_S + TIMEOUT_MARGIN_S;
        queuedSweep = false;
    }

    /** Every output off now; A starts again. */
    public void stop() {
        phase = Phase.STOPPED;
        targetDeg = Double.NaN;
    }

    public Phase phase() {
        return phase;
    }

    /** The turret target (deg) to hold this loop, NaN = no power. */
    public double targetDeg() {
        return targetDeg;
    }

    /** True when the turret should be driven this loop. */
    public boolean active() {
        return !Double.isNaN(targetDeg);
    }

    /** The queued move (deg), NaN when none. */
    public double queuedDeg() {
        return phase == Phase.QUEUED ? queuedDeg : Double.NaN;
    }

    /** The power clamp the shell gives the turret control. */
    public double powerClamp() {
        return POWER_CLAMP;
    }
}
