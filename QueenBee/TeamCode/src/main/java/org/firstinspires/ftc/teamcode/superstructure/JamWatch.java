package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.io.HubIO;

/**
 * Jam check for one Expansion Hub motor from two sources: the encoder (too slow for the command) and the hub's
 * over-current bit.
 * <ul>
 * <li>Slow and over-current: JAM at once. Slow at a power too low to trip the bit: JAM by the encoder alone.</li>
 * <li>Slow otherwise: SUSPECT_ENC, then JAM after {@link #encOnlyEscalateS}.</li>
 * <li>Over-current at speed: SUSPECT_CUR, then OVERLOAD (power capped) after {@link #curOnlyOverloadS}.</li>
 * <li>A bit set at command 0 is stuck, and is ignored until the next INIT.</li>
 * </ul>
 * A JAM runs a short low-power reverse burst (G405: no ball leaves the field), then the command again. After
 * {@link #maxTries} tries the motor stays at 0 until the next INIT or the driver's reverse hold. With {@link
 * #reverseStallS} set, a reverse that does not turn the motor ends early: a burst counts as a try, a driver's hold is a
 * fault at once, until the driver lets go.
 */
public final class JamWatch {
    public enum Result { NORMAL, SUSPECT_ENC, SUSPECT_CUR, JAM, OVERLOAD }

    public enum Clear { NONE, REVERSE, RETRY, FAULT }

    public enum Event {
        NONE, JAM_BOTH, JAM_ENC_LOW_POWER, JAM_ONE_SOURCE_ENC, OVERLOAD, JAM_SENSOR_DISAGREE, OVERCURRENT_STUCK,
        ENCODER_SUSPECT, JAM_FAULT
    }

    /** Slow under this share of the expected speed. */
    public double slowFrac = 0.30;
    /** Slow for this long (s). */
    public double encS = 0.25;
    /** The over-current bit set for this long (s). */
    public double curS = 0.25;
    /** SUSPECT_ENC becomes a JAM after this long (s). */
    public double encOnlyEscalateS = 0.75;
    /** SUSPECT_CUR becomes OVERLOAD after this long (s). */
    public double curOnlyOverloadS = 1.0;
    public double overloadCapFrac = 0.70;
    public double overloadCapS = 1.0;
    /** Both sources are ignored this long after a command step or reversal (s). */
    public double ignoreAfterStepS = 0.3;
    /** The encoder is ignored at most this long while a flywheel spins up (s). */
    public double spinUpMaskS = 1.5;
    /** A command change larger than this is a step. */
    public double stepPower = 0.2;
    /** The bit counts when the stall current at the command is at least this times the alert level. */
    public double armRatio = 1.25;
    /** The hub's over-current alert level (A). MEASURE */
    public double alertA = HubIO.JAM_CURRENT_ALERT_A;
    /** Stall current of a goBILDA 5203 at 12 V (A). VERIFY */
    public double stall12vA = 9.2;
    /** Under this command the motor counts as commanded 0. */
    public double minCommand = 0.05;
    /** One-source episodes in an OpMode that raise JAM_SENSOR_DISAGREE. */
    public int disagreeLimit = 3;
    /** The bit set this long at command 0 is stuck (s). */
    public double stuckS = 1.0;
    public double unjamMaxPower = 0.5;
    public double burstS = 0.25;
    /**
     * A JAM within this long of a burst's end is the next try (s): over ignoreAfterStepS + encOnlyEscalateS. Later too,
     * until the motor has turned.
     */
    public double retryWindowS = 1.5;
    public int maxTries = 3;
    /** A reverse this long without motion ends (s); infinite: off. */
    public double reverseStallS = Double.POSITIVE_INFINITY;
    /** This many driver reverses in a row that do not turn the motor refuse the next one for {@link #reversePauseS}. */
    public int reverseStallLimit = 3;
    public double reversePauseS = 2.0;

    private Result result = Result.NORMAL;
    private Clear clear = Clear.NONE;
    private Event event = Event.NONE;
    private double slowSinceS = Double.NaN;
    private double bitSinceS = Double.NaN;
    private double stuckSinceS = Double.NaN;
    private double spinUpSinceS = Double.NaN;
    private boolean episodeArmed;
    private double ignoreUntilS = Double.NEGATIVE_INFINITY;
    private double lastCommand;
    private boolean episodeEnc;
    private boolean episodeCur;
    private boolean episodeAgreed;
    private int disagreements;
    private boolean disagreeRaised;
    private boolean curIgnored;
    private boolean encoderSuspect;
    private double clearSinceS;
    private double lastBurstEndS = Double.NEGATIVE_INFINITY;
    private int tries;
    /** Out of tries: latched until the motor has turned, also through a driver's reverse that stalls. */
    private boolean triesFault;
    private boolean turnedSinceBurst;
    private double overloadUntilS = Double.NEGATIVE_INFINITY;
    private boolean burstSawMotion;
    private double burstSign;
    private double reverseStillSinceS = Double.NaN;
    private int reverseStalls;
    private double reverseRefusedUntilS = Double.NEGATIVE_INFINITY;

    /**
     * One loop.
     * @param command the power asked this loop, before this watch's override
     * @param expectedSpeed the speed that command should give (counts/s, magnitude)
     * @param measuredSpeed encoder speed (counts/s; NaN = missing)
     * @param stale the hub's data is stale: nothing is decided
     * @param spinningUp a flywheel under 90% of its target
     */
    public void update(double tS, double command, double expectedSpeed, double measuredSpeed, boolean overCurrent,
                       double batteryV, boolean stale, boolean spinningUp) {
        event = Event.NONE;
        if (stale || Double.isNaN(measuredSpeed) || Double.isInfinite(measuredSpeed)) {
            // nothing is decided on stale data, and the timers do not run
            slowSinceS = Double.NaN;
            bitSinceS = Double.NaN;
            stuckSinceS = Double.NaN;
            spinUpSinceS = Double.NaN;
            reverseStillSinceS = Double.NaN;
            result = Result.NORMAL;
            if (clear == Clear.REVERSE && tS - clearSinceS >= burstS - 1e-9) {
                endBurst(tS); // a burst never outlasts its time, also with no data
            }
            return;
        }
        if (clear == Clear.FAULT) {
            result = Result.JAM;
            return;
        }
        double cmd = Double.isNaN(command) ? 0.0 : command;
        if (Math.abs(cmd - lastCommand) > stepPower || (cmd * lastCommand < 0.0)) {
            ignoreUntilS = tS + ignoreAfterStepS;
        }
        lastCommand = cmd;
        boolean commanded = Math.abs(cmd) >= minCommand;

        // the bit set at command 0
        if (!commanded && overCurrent && !curIgnored) {
            if (Double.isNaN(stuckSinceS)) {
                stuckSinceS = tS;
            } else if (tS - stuckSinceS >= stuckS - 1e-9) {
                curIgnored = true;
                event = Event.OVERCURRENT_STUCK;
            }
        } else {
            stuckSinceS = Double.NaN;
        }

        boolean still = cmd <= -minCommand && Math.abs(measuredSpeed) < slowFrac * Math.abs(expectedSpeed);
        reverseStillSinceS = still ? (Double.isNaN(reverseStillSinceS) ? tS : reverseStillSinceS) : Double.NaN;
        if (cmd <= -minCommand && !still) {
            reverseStalls = 0; // it turned
            triesFault = false;
        }
        boolean reverseStalled = still && tS - reverseStillSinceS >= reverseStallS - 1e-9;

        double v = batteryV > 0.0 && !Double.isNaN(batteryV) ? batteryV : 12.0;
        boolean lowPower = Math.abs(cmd) * v / 12.0 * stall12vA < armRatio * alertA;
        if (clear == Clear.REVERSE) {
            runBurst(tS, measuredSpeed, expectedSpeed, overCurrent, reverseStalled, lowPower);
            return;
        }
        if (reverseStalled) {
            if (++reverseStalls >= reverseStallLimit) {
                reverseRefusedUntilS = tS + reversePauseS;
            }
            clear = Clear.FAULT;
            event = Event.JAM_FAULT;
            result = Result.JAM;
            return;
        }

        if (spinningUp) {
            if (Double.isNaN(spinUpSinceS)) {
                spinUpSinceS = tS;
            }
        } else {
            spinUpSinceS = Double.NaN;
        }
        boolean stepMasked = tS < ignoreUntilS;
        boolean encMasked = stepMasked || (spinningUp && tS - spinUpSinceS < spinUpMaskS - 1e-9);
        if (commanded && !encMasked && expectedSpeed != 0.0
                && Math.abs(measuredSpeed) >= slowFrac * Math.abs(expectedSpeed)) {
            turnedSinceBurst = true;
            triesFault = false;
        }
        boolean slowNow = commanded && !encMasked && Math.abs(measuredSpeed) < slowFrac * Math.abs(expectedSpeed);
        boolean curMasked = curIgnored || spinningUp || stepMasked;
        boolean armed = !curMasked && !lowPower;
        boolean bitNow = armed && overCurrent;

        slowSinceS = slowNow ? (Double.isNaN(slowSinceS) ? tS : slowSinceS) : Double.NaN;
        bitSinceS = bitNow ? (Double.isNaN(bitSinceS) ? tS : bitSinceS) : Double.NaN;
        boolean slow = slowNow && tS - slowSinceS >= encS - 1e-9;
        boolean bit = bitNow && tS - bitSinceS >= curS - 1e-9;

        Result r;
        if (slow && bit) {
            r = Result.JAM;
            event = Event.JAM_BOTH;
            episodeAgreed = true;
        } else if (slow && lowPower) {
            r = Result.JAM;
            event = Event.JAM_ENC_LOW_POWER;
            episodeAgreed = true;
        } else if (slow) {
            // the encoder alone: escalated later
            episodeEnc = true;
            episodeArmed |= armed;
            if (tS - slowSinceS >= encOnlyEscalateS - 1e-9) {
                r = Result.JAM;
                event = Event.JAM_ONE_SOURCE_ENC;
            } else {
                r = Result.SUSPECT_ENC;
            }
        } else if (bit) {
            episodeCur = true;
            if (tS - bitSinceS >= curOnlyOverloadS - 1e-9) {
                r = Result.OVERLOAD;
                if (tS >= overloadUntilS) {
                    event = Event.OVERLOAD;
                }
                overloadUntilS = tS + overloadCapS;
            } else {
                r = Result.SUSPECT_CUR;
            }
        } else {
            r = Result.NORMAL;
            endEpisode();
            if (clear == Clear.RETRY && tS - lastBurstEndS > retryWindowS) {
                clear = Clear.NONE;
            }
        }
        result = r;
        if (r == Result.JAM) {
            startBurst(tS, cmd);
        }
    }

    private void endEpisode() {
        // a lone slow reading is a disagreement only when the current could have confirmed it
        boolean loneEncCounts = episodeEnc && episodeArmed;
        if ((loneEncCounts || episodeCur) && !episodeAgreed) {
            disagreements++;
            if (disagreements >= disagreeLimit && !disagreeRaised) {
                disagreeRaised = true;
                event = Event.JAM_SENSOR_DISAGREE;
            }
        }
        clearEpisode();
    }
    private void clearEpisode() {
        episodeEnc = false;
        episodeCur = false;
        episodeAgreed = false;
        episodeArmed = false;
    }

    private void startBurst(double tS, double cmd) {
        // time alone is no proof that the jam is gone: the motor must have turned
        if (turnedSinceBurst && tS - lastBurstEndS > retryWindowS) {
            tries = 0;
        }
        turnedSinceBurst = false;
        tries++;
        clearEpisode();
        slowSinceS = Double.NaN;
        bitSinceS = Double.NaN;
        if (tries > maxTries) {
            triesFault = true;
            clear = Clear.FAULT;
            event = Event.JAM_FAULT;
            return;
        }
        clear = Clear.REVERSE;
        clearSinceS = tS;
        burstSign = cmd >= 0.0 ? -1.0 : 1.0;
        burstSawMotion = false;
    }

    private void runBurst(double tS, double measuredSpeed, double expectedSpeed, boolean overCurrent,
                          boolean stalled, boolean lowPower) {
        if (Math.abs(measuredSpeed) >= slowFrac * Math.max(Math.abs(expectedSpeed), 1.0)) {
            burstSawMotion = true;
        }
        result = Result.JAM;
        if (stalled || tS - clearSinceS >= burstS - 1e-9) {
            if (!burstSawMotion && !overCurrent && !encoderSuspect && !lowPower) {
                // no motion, and no over-current where a stall would show it: the encoder is suspect
                encoderSuspect = true;
                event = Event.ENCODER_SUSPECT;
            }
            double stillSinceS = reverseStillSinceS;
            endBurst(tS);
            if (stalled) {
                reverseStillSinceS = stillSinceS; // a reverse straight after it is the same stall
            }
            result = Result.NORMAL;
        }
    }

    private void endBurst(double tS) {
        clear = Clear.RETRY;
        lastBurstEndS = tS;
        ignoreUntilS = tS + ignoreAfterStepS;
        reverseStillSinceS = Double.NaN;
    }

    /** The power to send instead of the command: the reverse burst, or 0 after a fault; NaN = no override. */
    public double overridePower() {
        if (clear == Clear.REVERSE) {
            return burstSign * unjamMaxPower;
        }
        if (clear == Clear.FAULT) {
            return 0.0;
        }
        return Double.NaN;
    }

    /** The largest |power| allowed this loop. */
    public double powerCap(double tS) {
        return tS < overloadUntilS ? overloadCapFrac : 1.0;
    }

    public double apply(double tS, double command) {
        double o = overridePower();
        if (!Double.isNaN(o)) {
            return o;
        }
        double cap = powerCap(tS);
        return Math.max(-cap, Math.min(cap, command));
    }

    public void resetForInit() {
        result = Result.NORMAL;
        clear = Clear.NONE;
        event = Event.NONE;
        slowSinceS = Double.NaN;
        bitSinceS = Double.NaN;
        stuckSinceS = Double.NaN;
        spinUpSinceS = Double.NaN;
        ignoreUntilS = Double.NEGATIVE_INFINITY;
        lastCommand = 0.0;
        clearEpisode();
        disagreements = 0;
        disagreeRaised = false;
        curIgnored = false;
        encoderSuspect = false;
        lastBurstEndS = Double.NEGATIVE_INFINITY;
        tries = 0;
        triesFault = false;
        turnedSinceBurst = false;
        overloadUntilS = Double.NEGATIVE_INFINITY;
        reverseStillSinceS = Double.NaN;
        reverseStalls = 0;
        reverseRefusedUntilS = Double.NEGATIVE_INFINITY;
    }

    /**
     * The driver's reverse hold on this motor clears a fault, so the hold runs; not in the pause after repeated stalls. A burst
     * in progress finishes.
     */
    public void clearFaultByDriver(double tS) {
        if (tS < reverseRefusedUntilS) {
            clear = Clear.FAULT; // the press waits out the pause
            return;
        }
        if (clear == Clear.FAULT) {
            clearFault();
            tries = 0;
            lastBurstEndS = Double.NEGATIVE_INFINITY;
        }
    }

    /** The driver let go of the reverse: a fault from its stall ends, so the motor feeds again. */
    public void driverReverseEnded() {
        if (clear == Clear.FAULT && !triesFault) {
            clearFault();
        }
    }

    private void clearFault() {
        clear = Clear.NONE;
        result = Result.NORMAL;
        slowSinceS = Double.NaN;
        bitSinceS = Double.NaN;
        reverseStillSinceS = Double.NaN;
    }

    public boolean bursting() {
        return clear == Clear.REVERSE;
    }

    public Result result() {
        return result;
    }

    public Clear clear() {
        return clear;
    }

    public boolean faulted() {
        return clear == Clear.FAULT;
    }

    public Event event() {
        return event;
    }

    public int disagreements() {
        return disagreements;
    }

    public boolean disagreeRaised() {
        return disagreeRaised;
    }

    public boolean encoderSuspect() {
        return encoderSuspect;
    }

    public int tries() {
        return tries;
    }
}
