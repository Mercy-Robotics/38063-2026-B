package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * Jam redundancy for one Expansion Hub motor (ARCHITECTURE.md 7.2, decision J1, 2026-12-12: "use jams and encoders for
 * redundancy checks"). One per EH motor: intake, indexer, lift, flywheel. Two sources each loop, both from the EH bulk
 * data:
 * <ul>
 *   <li><b>E</b> (encoder): the measured speed under {@link #slowFrac} of the speed the command should give, for
 *       {@link #encS};</li>
 *   <li><b>C</b> (current): the hub's over-current bit for {@link #curS}. C is <b>armed</b> only when the command could
 *       trip it: the stall current at the command and battery ({@code |cmd| x V / 12 x stall12vA}) is at least
 *       {@link #armRatio} x {@link #alertA}. C is ignored for {@link #ignoreAfterStepS} after a command step or reversal and
 *       while a flywheel spins up.</li>
 * </ul>
 * The masks ignore a source; they never promote the other one (M5 review fix). E waits out the same
 * {@link #ignoreAfterStepS} after a step (a roller starting from rest, the retry after a burst), and at most
 * {@link #spinUpMaskS} while a flywheel spins up (after that E applies again, so a wheel that never turns is still caught).
 * <b>Low power</b> is its own test: the stall current at the command and battery under {@link #armRatio} x
 * {@link #alertA}, whatever the masks say.
 * <p>
 * The result table (7.2): slow and set = JAM at once; slow and low power = JAM by E alone ({@code JAM_ENC_LOW_POWER},
 * not a disagreement); slow otherwise (C armed and clear, or C masked) = SUSPECT_ENC, escalated to a JAM at
 * {@link #encOnlyEscalateS} ({@code JAM_ONE_SOURCE_ENC}; a disagreement only when C was armed and could have agreed); at
 * speed and set = SUSPECT_CUR, no reverse, {@code OVERLOAD} (power capped at {@link #overloadCapFrac}
 * for {@link #overloadCapS}) after {@link #curOnlyOverloadS}. A SUSPECT episode that ends with no agreement adds one to the
 * disagreement count; {@link #disagreeLimit} in one OpMode raises {@code JAM_SENSOR_DISAGREE}. A bit set for
 * {@link #stuckS} at command 0 is {@code OVERCURRENT_STUCK}: C is ignored until the next INIT. While the EH is
 * quarantined both sources are stale and nothing is decided.
 * <p>
 * A JAM runs the clear sequence here: a reverse burst of at most {@link #unjamMaxPower} for {@link #burstS} (the
 * {@link #overridePower()}), then the command again; a JAM within {@link #retryWindowS} of the burst is another try, and
 * {@link #maxTries} tries are {@code JAM_FAULT} (power 0 until {@link #resetForInit()}, or until the driver's reverse hold
 * on this motor clears it, {@link #clearFaultByDriver()}). Nothing here ejects a ball out of the field: the burst is short
 * and low-power (G405). Pure, SI, allocation-free.
 */
public final class JamWatch {
    /** The table's result this loop. */
    public enum Result { NORMAL, SUSPECT_ENC, SUSPECT_CUR, JAM, OVERLOAD }

    /** The clear sequence. */
    public enum Clear { NONE, REVERSE, RETRY, FAULT }

    /** One-loop events, for the log and alerts. */
    public enum Event {
        NONE, JAM_BOTH, JAM_ENC_LOW_POWER, JAM_ONE_SOURCE_ENC, OVERLOAD, JAM_SENSOR_DISAGREE, OVERCURRENT_STUCK,
        ENCODER_SUSPECT, JAM_FAULT
    }

    /** Which source stood alone more often (the disagreement line). */
    public enum Lone { NONE, ENCODER, CURRENT }

    // ------------------------------------------------------------------------------------------- tunables (Jam.*)
    /** E: slow under this share of the expected speed [est, TUNE]. */
    public double slowFrac = 0.30;
    /** E: slow for this long [est, TUNE]. */
    public double encS = 0.25;
    /** C: the bit set for this long [TUNE]. */
    public double curS = 0.25;
    /** SUSPECT_ENC handled as a JAM after this long [TUNE]. */
    public double encOnlyEscalateS = 0.75;
    /** SUSPECT_CUR becomes OVERLOAD after this long [TUNE]. */
    public double curOnlyOverloadS = 1.0;
    /** OVERLOAD caps the power at this share [TUNE]. */
    public double overloadCapFrac = 0.70;
    /** ... for this long [TUNE]. */
    public double overloadCapS = 1.0;
    /** C (and E) ignored after a command step or reversal [TUNE]. */
    public double ignoreAfterStepS = 0.3;
    /** E ignored at most this long while a flywheel spins up ({@code Jam.SPIN_UP_MASK_S}) [TUNE]. */
    public double spinUpMaskS = 1.5;
    /** A command change larger than this is a step [TUNE]. */
    public double stepPower = 0.2;
    /** C armed when the stall current at the command is at least this times the alert level. */
    public double armRatio = 1.25;
    /** The motor's over-current alert level (A) [est, MEASURE at the bench]. */
    public double alertA = QbTuning.Io.JAM_CURRENT_ALERT_A;
    /** The motor's 12 V stall current (A) [est, MEASURE]. */
    public double stall12vA = 9.2;
    /** Under this command the motor counts as commanded 0. */
    public double minCommand = 0.05;
    /** One-source episodes in an OpMode that raise JAM_SENSOR_DISAGREE [TUNE]. */
    public int disagreeLimit = 3;
    /** The bit set this long at command 0 is OVERCURRENT_STUCK [TUNE]. */
    public double stuckS = 1.0;
    /** The reverse burst's power, at most 0.5 (ARCHITECTURE.md 7.2). */
    public double unjamMaxPower = QbTuning.Jam.UNJAM_MAX_POWER;
    /** The reverse burst's length [TUNE]. */
    public double burstS = 0.25;
    /** A JAM within this long of a burst's end is the next try [TUNE]. */
    public double retryWindowS = 1.0;
    /** Tries before JAM_FAULT [TUNE]. */
    public int maxTries = 3;

    private final String prefix;
    private int[] slots;

    // ------------------------------------------------------------------------------------------- state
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
    private int loneEnc;
    private int loneCur;
    private boolean disagreeRaised;
    private boolean curIgnored;
    private boolean encoderSuspect;
    private double clearSinceS;
    private double lastBurstEndS = Double.NEGATIVE_INFINITY;
    private int tries;
    private double overloadUntilS = Double.NEGATIVE_INFINITY;
    private boolean burstSawMotion;
    private double burstSign;

    /**
     * A watch for one motor: {@code name} for the log and the Driver Station line, {@code stallAt12vA} its stall current
     * at 12 V (the goBILDA 5203 9.2 A [est, MEASURE at the bench]; {@code PowerModel}'s value once it exists).
     */
    public JamWatch(String name, double stallAt12vA) {
        this.prefix = name == null ? "" : name;
        if (stallAt12vA > 0.0) {
            this.stall12vA = stallAt12vA;
        }
    }

    /** The motor's name. */
    public String name() {
        return prefix;
    }

    /** The bound tunables ({@code QbTuning.Jam}; one set for every EH motor). */
    private static final String[] NAMES = {
            "Jam.ENC_FRAC", "Jam.ENC_SEC", "Jam.CUR_SEC", "Jam.ONE_SOURCE_S", "Jam.OVERLOAD_S", "Jam.OVERLOAD_CAP",
            "Jam.OVERLOAD_HOLD_S", "Jam.INRUSH_MASK_S", "Jam.DISAGREE_LIMIT", "Jam.STUCK_BIT_S", "Jam.UNJAM_REVERSE_S",
            "Jam.UNJAM_TRIES", "Jam.CUR_ARM_FACTOR", "Jam.SPIN_UP_MASK_S"};

    /** Looks the tunable slots up once (setup). */
    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    /** Reads the bound tunables (each loop; allocation-free). */
    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        slowFrac = Superstructure.read(v, slots[0], slowFrac);
        encS = Superstructure.read(v, slots[1], encS);
        curS = Superstructure.read(v, slots[2], curS);
        encOnlyEscalateS = Superstructure.read(v, slots[3], encOnlyEscalateS);
        curOnlyOverloadS = Superstructure.read(v, slots[4], curOnlyOverloadS);
        overloadCapFrac = Superstructure.read(v, slots[5], overloadCapFrac);
        overloadCapS = Superstructure.read(v, slots[6], overloadCapS);
        ignoreAfterStepS = Superstructure.read(v, slots[7], ignoreAfterStepS);
        disagreeLimit = Superstructure.readInt(v, slots[8], disagreeLimit);
        stuckS = Superstructure.read(v, slots[9], stuckS);
        burstS = Superstructure.read(v, slots[10], burstS);
        maxTries = Superstructure.readInt(v, slots[11], maxTries);
        armRatio = Superstructure.read(v, slots[12], armRatio);
        spinUpMaskS = Superstructure.read(v, slots[13], spinUpMaskS);
    }

    /**
     * One loop.
     *
     * @param tS            loop time (s)
     * @param command       the power the machine asks for this loop, -1 to 1 (before this watch's override)
     * @param expectedSpeed the speed that command should give (counts/s, magnitude): free speed x |command| for an
     *                      open-loop roller, the velocity target for the flywheel
     * @param measuredSpeed the encoder speed (counts/s; NaN = missing, never data)
     * @param overCurrent   the hub's over-current bit for this motor
     * @param batteryV      the battery voltage (V)
     * @param stale         the EH is quarantined or the data is stale: nothing is decided
     * @param spinningUp    a flywheel under 90% of its target (C ignored; E ignored for at most {@link #spinUpMaskS})
     */
    public void update(double tS, double command, double expectedSpeed, double measuredSpeed, boolean overCurrent,
                       double batteryV, boolean stale, boolean spinningUp) {
        event = Event.NONE;
        if (stale || Double.isNaN(measuredSpeed) || Double.isInfinite(measuredSpeed)) {
            // EH_LOST: both sources stale, nothing decided (the timers do not run either).
            slowSinceS = Double.NaN;
            bitSinceS = Double.NaN;
            stuckSinceS = Double.NaN;
            spinUpSinceS = Double.NaN;
            result = Result.NORMAL;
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

        // OVERCURRENT_STUCK: the bit set while commanded 0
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

        if (clear == Clear.REVERSE) {
            runBurst(tS, measuredSpeed, expectedSpeed, overCurrent);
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
        boolean slowNow = commanded && !encMasked && Math.abs(measuredSpeed) < slowFrac * Math.abs(expectedSpeed);
        double v = batteryV > 0.0 && !Double.isNaN(batteryV) ? batteryV : 12.0;
        // low power is its own test (the command cannot trip the bit), never a mask's side effect
        boolean lowPower = Math.abs(cmd) * v / 12.0 * stall12vA < armRatio * alertA;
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
            episodeAgreed = true; // not a disagreement: a stalled motor at low power cannot trip the bit
        } else if (slow) {
            // C armed and clear, or C masked (inrush, spin-up, a stuck bit): E alone, escalated later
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
        // a lone E is a disagreement only when C was armed and could have agreed
        boolean loneEncCounts = episodeEnc && episodeArmed;
        if ((loneEncCounts || episodeCur) && !episodeAgreed) {
            disagreements++;
            if (loneEncCounts) {
                loneEnc++;
            }
            if (episodeCur) {
                loneCur++;
            }
            if (disagreements >= disagreeLimit && !disagreeRaised) {
                disagreeRaised = true;
                event = Event.JAM_SENSOR_DISAGREE;
            }
        }
        episodeEnc = false;
        episodeCur = false;
        episodeAgreed = false;
        episodeArmed = false;
    }

    private void startBurst(double tS, double cmd) {
        if (tS - lastBurstEndS > retryWindowS) {
            tries = 0;
        }
        tries++;
        episodeEnc = false;
        episodeCur = false;
        episodeAgreed = false;
        episodeArmed = false;
        slowSinceS = Double.NaN;
        bitSinceS = Double.NaN;
        if (tries > maxTries) {
            clear = Clear.FAULT;
            event = Event.JAM_FAULT;
            return;
        }
        clear = Clear.REVERSE;
        clearSinceS = tS;
        burstSign = cmd >= 0.0 ? -1.0 : 1.0;
        burstSawMotion = false;
    }

    private void runBurst(double tS, double measuredSpeed, double expectedSpeed, boolean overCurrent) {
        if (Math.abs(measuredSpeed) >= slowFrac * Math.max(Math.abs(expectedSpeed), 1.0)) {
            burstSawMotion = true;
        }
        result = Result.JAM;
        if (tS - clearSinceS >= burstS - 1e-9) {
            if (!burstSawMotion && !overCurrent && !encoderSuspect) {
                // E still reads no motion during the burst while C stays clear: the encoder is suspect.
                encoderSuspect = true;
                event = Event.ENCODER_SUSPECT;
            }
            clear = Clear.RETRY;
            lastBurstEndS = tS;
            ignoreUntilS = tS + ignoreAfterStepS;
            result = Result.NORMAL;
        }
    }

    /**
     * The power to send in place of the command this loop: the reverse burst, or 0 after JAM_FAULT; NaN = no override.
     */
    public double overridePower() {
        if (clear == Clear.REVERSE) {
            return burstSign * unjamMaxPower;
        }
        if (clear == Clear.FAULT) {
            return 0.0;
        }
        return Double.NaN;
    }

    /** The largest |power| allowed this loop (OVERLOAD caps it; 1 otherwise). */
    public double powerCap(double tS) {
        return tS < overloadUntilS ? overloadCapFrac : 1.0;
    }

    /** Applies the override and the cap to a command. */
    public double apply(double tS, double command) {
        double o = overridePower();
        if (!Double.isNaN(o)) {
            return o;
        }
        double cap = powerCap(tS);
        return Math.max(-cap, Math.min(cap, command));
    }

    /** A new INIT: the fault, the counts, and the stuck-bit flag clear (ARCHITECTURE.md 7.2). */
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
        episodeArmed = false;
        episodeEnc = false;
        episodeCur = false;
        episodeAgreed = false;
        disagreements = 0;
        loneEnc = 0;
        loneCur = 0;
        disagreeRaised = false;
        curIgnored = false;
        encoderSuspect = false;
        lastBurstEndS = Double.NEGATIVE_INFINITY;
        tries = 0;
        overloadUntilS = Double.NEGATIVE_INFINITY;
    }

    /**
     * The driver held the reverse for this motor (Y, A, or X; M5 review fix): a {@code JAM_FAULT} clears so the hold
     * runs (the driver is the jam tool), and the tries start again. A burst in progress is left to finish.
     */
    public void clearFaultByDriver() {
        if (clear == Clear.FAULT) {
            clear = Clear.NONE;
            result = Result.NORMAL;
            tries = 0;
            slowSinceS = Double.NaN;
            bitSinceS = Double.NaN;
            lastBurstEndS = Double.NEGATIVE_INFINITY;
        }
    }

    /** The reverse burst is running (the owning machine's JAM_CLEAR; a FAULT is not a burst). */
    public boolean bursting() {
        return clear == Clear.REVERSE;
    }

    public Result result() {
        return result;
    }

    public Clear clear() {
        return clear;
    }

    /** True while the reverse burst runs or after JAM_FAULT (the owning machine's JAM_CLEAR). */
    public boolean clearing() {
        return clear == Clear.REVERSE || clear == Clear.FAULT;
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

    /** The source that stood alone more often. */
    public Lone lone() {
        if (loneEnc == 0 && loneCur == 0) {
            return Lone.NONE;
        }
        return loneEnc >= loneCur ? Lone.ENCODER : Lone.CURRENT;
    }

    public boolean currentIgnored() {
        return curIgnored;
    }

    public boolean encoderSuspect() {
        return encoderSuspect;
    }

    public int tries() {
        return tries;
    }
}
