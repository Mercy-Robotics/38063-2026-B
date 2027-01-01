package org.firstinspires.ftc.teamcode.check;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * The QB Shovel Tuning program [VERIFY]: finds the DRAIN angle while docked on the FLOWER. A toggles STOW and INSERT;
 * each seats, then goes limp. Y commands DRAIN from this dock's INSERT reading. D-pad up and down step the DRAIN angle
 * between the low and high setpoints. A stop key goes limp in the same loop, and A starts again. Every move times out.
 * A and Y do nothing until STOW_SERVO_POS is measured. The DRAIN value is the bed angle from level (deg), so it
 * survives a servo swap.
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

    private double clampDrain(double alpha) {
        return Math.max(lowDeg, Math.min(highDeg, alpha));
    }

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
        if (!shovel.stowMeasured()) {
            shovel.limp();
            atInsert = false;
            phase = Phase.IDLE;
            return;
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
            shovel.restartMean(); // the reference is the mean of the still part only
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

    /** Limp now; A starts again. */
    public void stop() {
        phase = Phase.STOPPED;
        shovel.limp();
    }

    public Phase phase() {
        return phase;
    }

    /** The DRAIN angle to store (deg from level). */
    public double drainAlphaDeg() {
        return drainDeg;
    }

    public boolean atInsert() {
        return atInsert;
    }
}
