package org.firstinspires.ftc.teamcode.check;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * QB Shovel Tuning, the pure program behind the thin SDK shell (PORT-MAP.md 6.5; SHOVEL-SPEC-v2 8.3, PROVISIONAL
 * [VERIFY SHOVEL-v2]): the field DRAIN angle procedure, docked on the FLOWER. FLOWER only.
 * <ol>
 *   <li>A toggles STOW and INSERT: INSERT seats the bail on its shoes (still for the seat time), reads the INSERT
 *       reference, then goes limp; STOW commands the contact, seats, re-reads, then limp.</li>
 *   <li>Y commands DRAIN from this dock's INSERT reading (refused until one is read).</li>
 *   <li>D-pad up and down step the DRAIN alpha by {@code TUNE_STEP_DEG} (0.25 deg), clamped to the low setpoint and
 *       the active set's high setpoint; it never holds a value above the high setpoint.</li>
 *   <li>The value is kept as the bed angle alpha (from level), never as a servo position, so it survives a servo swap
 *       or a re-zero ({@link #drainAlphaDeg}; the shell stores it in {@code Shovel.DRAIN_DEG}).</li>
 * </ol>
 * <b>The one button rule</b>: X, B, BACK, or any undeclared button stops every output the same loop (the shovel goes
 * limp, nothing commanded); A starts again. Every move times out. Pure, allocation-free; {@link Shovel} writes.
 */
public final class ShovelTuningProgram {
    public static final int DECLARED = GamepadInputs.A | GamepadInputs.Y | GamepadInputs.DPAD_UP
            | GamepadInputs.DPAD_DOWN;

    public enum Phase { IDLE, TO_STOW, TO_INSERT, SEATED, DRAIN, STOPPED, FAULT }

    private final Shovel shovel;
    private final double stepDeg;
    private final double lowDeg;
    private final double highDeg;
    private final double stowAlphaDeg;
    private final double insertAlphaDeg;
    private final double seatStillS;
    private final double seatStillBandDeg;
    private final double moveTimeoutS;
    private double drainDeg;
    private Phase phase = Phase.IDLE;
    private boolean atInsert;
    private double sinceS;
    private double stillRef = Double.NaN;
    private double stillSinceS;
    private int lastButtons;

    /**
     * @param shovel       the shovel actuator (the only writer)
     * @param drainDeg     the stored DRAIN alpha ({@code Shovel.DRAIN_DEG}, or the riding set's)
     * @param lowDeg       {@code Shovel.DRAIN_LOW_DEG}
     * @param highDeg      the active set's high setpoint ({@code DRAIN_HIGH_DEG} or {@code RIDING_DRAIN_HIGH_DEG})
     * @param stepDeg      {@code Shovel.TUNE_STEP_DEG}
     */
    public ShovelTuningProgram(Shovel shovel, double drainDeg, double lowDeg, double highDeg, double stepDeg,
                               double stowAlphaDeg, double insertAlphaDeg, double seatStillS, double seatStillBandDeg,
                               double moveTimeoutS) {
        this.shovel = shovel;
        this.lowDeg = lowDeg;
        this.highDeg = highDeg;
        this.stepDeg = stepDeg;
        this.stowAlphaDeg = stowAlphaDeg;
        this.insertAlphaDeg = insertAlphaDeg;
        this.seatStillS = seatStillS;
        this.seatStillBandDeg = seatStillBandDeg;
        this.moveTimeoutS = moveTimeoutS;
        this.drainDeg = clampDrain(drainDeg);
    }

    /** The DRAIN alpha clamped to the low and high setpoints. */
    public double clampDrain(double alpha) {
        return Math.max(lowDeg, Math.min(highDeg, alpha));
    }

    /** One loop: the buttons, the shovel feedback, the time. */
    public void update(GamepadInputs g, ShovelInputs in, double tS, double dtS) {
        shovel.read(in, dtS);
        int now = g.buttons[0] | g.buttons[1];
        int pressed = now & ~lastButtons;
        lastButtons = now;
        if (GateTuningProgram.stopKey(g, DECLARED)) {
            stop();
            return;
        }
        if (phase == Phase.STOPPED || phase == Phase.FAULT) {
            shovel.limp();
            if ((pressed & GamepadInputs.A) != 0) {
                phase = Phase.IDLE;
            }
            return;
        }
        if ((pressed & GamepadInputs.DPAD_UP) != 0) {
            drainDeg = clampDrain(drainDeg + stepDeg);
        } else if ((pressed & GamepadInputs.DPAD_DOWN) != 0) {
            drainDeg = clampDrain(drainDeg - stepDeg);
        }
        if ((pressed & GamepadInputs.A) != 0) {
            go(atInsert || phase == Phase.TO_INSERT || phase == Phase.DRAIN ? Phase.TO_STOW : Phase.TO_INSERT, tS);
            if (phase == Phase.TO_INSERT) {
                shovel.forgetInsertReference();
            }
        } else if ((pressed & GamepadInputs.Y) != 0 && atInsert
                && !Double.isNaN(shovel.insertReferenceServoDeg())) {
            go(Phase.DRAIN, tS);
        }
        switch (phase) {
            case TO_INSERT:
                shovel.commandAlpha(insertAlphaDeg);
                if (seated(tS)) {
                    if (shovel.referenceInsert()) {
                        atInsert = true;
                        phase = Phase.SEATED;
                        shovel.limp();
                    } else {
                        fault();
                    }
                } else if (tS - sinceS >= moveTimeoutS * 2.0 - 1e-9) {
                    fault();
                }
                break;
            case TO_STOW:
                shovel.commandAlpha(stowAlphaDeg);
                if (seated(tS)) {
                    shovel.limp();
                    atInsert = false;
                    phase = Phase.IDLE;
                } else if (tS - sinceS >= moveTimeoutS * 2.0 - 1e-9) {
                    fault();
                }
                break;
            case DRAIN:
                shovel.command(shovel.drainServoDeg(drainDeg));
                break;
            case SEATED:
            case IDLE:
            default:
                shovel.limp();
                break;
        }
    }

    private boolean seated(double tS) {
        double s = shovel.servoDeg();
        if (Double.isNaN(s)) {
            return false;
        }
        if (Double.isNaN(stillRef) || Math.abs(s - stillRef) > seatStillBandDeg) {
            stillRef = s;
            stillSinceS = tS;
            return false;
        }
        return tS - stillSinceS >= seatStillS - 1e-9;
    }

    private void go(Phase p, double tS) {
        phase = p;
        sinceS = tS;
        stillRef = Double.NaN;
    }

    private void fault() {
        phase = Phase.FAULT;
        shovel.limp();
    }

    /** Every output off now (limp); A starts again. */
    public void stop() {
        phase = Phase.STOPPED;
        shovel.limp();
    }

    public Phase phase() {
        return phase;
    }

    /** The DRAIN alpha to store (deg from level). */
    public double drainAlphaDeg() {
        return drainDeg;
    }

    public boolean atInsert() {
        return atInsert;
    }
}
