package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * The gate crank (ARCHITECTURE.md 10.3; decision A6, timed crank with S2 re-phase): a continuous 25-4 servo on CH servo
 * 3 turning a Scotch-yoke crank <b>one full turn per ball</b>. Nothing senses the crank phase, so this class:
 * <ul>
 *   <li><b>estimates the phase</b> (turns, 0 = closed) open-loop from the command and the calibrated rate
 *       {@link #rateTurnsPerS} at {@link #feedPower} (measured in QB Gate Tuning) [TUNE];</li>
 *   <li><b>re-phases on every S2 edge</b> (the ball leaves the gate at {@link #releasePhase} [MEASURE on the bench]);</li>
 *   <li><b>times out</b> when no S2 edge comes within {@link #timeoutFactor} (1.5) x the nominal turn time
 *       ({@link #nominalPollenS} 0.35 s, {@link #nominalNectarS} 0.5 s [est]): the shot is marked suspect;</li>
 *   <li><b>recovers</b> in order: (1) FINISH_SLOW, the rest of the estimated turn at {@link #slowPower} (a full
 *       Scotch-yoke turn always returns the finger to closed); (2) if S2 still shows no edge and a ball is still staged,
 *       REVERSE the indexer briefly ({@link #reverseS} at {@link #reversePower}) and RETRY one feed; (3) then
 *       {@code GATE_FAULT}: no feeding until {@link #rephase} (Robot Check's Gate Re-phase step);</li>
 *   <li>after an app restart the phase is unknown: the first feed runs with {@link #firstTimeoutFactor} x the nominal
 *       time and its S2 edge sets the phase.</li>
 * </ul>
 * Every wait has a timeout: TURNING the feed timeout, FINISH_SLOW the slow finish of a full turn plus a margin, REVERSE
 * {@link #reverseS}. Driven on the loop clock (a stepped clock in tests). Pure, SI, allocation-free.
 */
public final class GateCrank {
    /** The crank's states. */
    public enum State { IDLE, TURNING, FINISH_SLOW, REVERSE, RETRY, FAULT }

    /** One-loop events. */
    public enum Event { NONE, FEED_STARTED, RELEASED, TURN_DONE, SUSPECT, RETRYING, GATE_FAULT, REPHASED }

    // ------------------------------------------------------------------------------------------- tunables (Gate.*)
    /** The crank rate at {@link #feedPower} (turns/s), from QB Gate Tuning [TUNE]. */
    public double rateTurnsPerS = 2.9;
    /** The feed command (servo power) [TUNE]. */
    public double feedPower = 1.0;
    /** The slow finish's command [TUNE]. */
    public double slowPower = 0.3;
    /** The crank phase (turns) where a ball leaves the gate (the S2 edge) [MEASURE on the bench]. */
    public double releasePhase = 0.5;
    /** Nominal turn time per POLLEN (s) [est]. */
    public double nominalPollenS = 0.35;
    /** Nominal turn time per NECTAR (s) [est]. */
    public double nominalNectarS = 0.5;
    /** Timeout factor on the nominal time (ARCHITECTURE.md 10.3: 1.5). */
    public double timeoutFactor = 1.5;
    /** The first feed's factor when the phase is unknown after a restart (TEST-PLAN.md 4.10: 2 x [est]). */
    public double firstTimeoutFactor = 2.0;
    /** The brief indexer reverse of recovery step 2 (s) [TUNE]. */
    public double reverseS = 0.2;
    /** Its indexer power [TUNE]. */
    public double reversePower = -0.4;
    /** The slow finish's margin over its own estimated time (s) [TUNE]. */
    public double finishMarginS = 0.3;

    private int[] slots;

    // ------------------------------------------------------------------------------------------- state
    private State state = State.IDLE;
    private Event event = Event.NONE;
    private double phase;
    private boolean phaseKnown;
    private boolean edgeSeen;
    private boolean retried;
    private boolean suspect;
    private double stateSinceS;
    private double timeoutS;
    private double finishLimitS;
    private boolean nectar;
    private double power;
    private double indexerOverride = Double.NaN;
    private int turns;

    /** A crank whose phase is unknown (an app restart); {@link #rephase} or the first S2 edge sets it. */
    public GateCrank() {
    }

    /** The bound tunables ({@code QbTuning.Gate}; the reverse power is the indexer's). */
    private static final String[] NAMES = {
            "Gate.SERVO_RATE_RAD_PER_S", "Gate.FEED_POWER", "Gate.SLOW_FINISH_POWER", "Gate.RELEASE_PHASE_RAD",
            "Gate.TURN_POLLEN_S", "Gate.TURN_NECTAR_S", "Gate.TIMEOUT_FACTOR", "Gate.FIRST_FEED_FACTOR",
            "Gate.RECOVER_REVERSE_S", "Indexer.REVERSE_POWER"};

    /** Looks the tunable slots up once (setup). */
    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    /** Reads the bound tunables (each loop; allocation-free). The rate and the release phase are stored in turns. */
    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        rateTurnsPerS = Superstructure.read(v, slots[0], rateTurnsPerS * TWO_PI) / TWO_PI;
        feedPower = Superstructure.read(v, slots[1], feedPower);
        slowPower = Superstructure.read(v, slots[2], slowPower);
        releasePhase = Superstructure.read(v, slots[3], releasePhase * TWO_PI) / TWO_PI;
        nominalPollenS = Superstructure.read(v, slots[4], nominalPollenS);
        nominalNectarS = Superstructure.read(v, slots[5], nominalNectarS);
        timeoutFactor = Superstructure.read(v, slots[6], timeoutFactor);
        firstTimeoutFactor = Superstructure.read(v, slots[7], firstTimeoutFactor);
        reverseS = Superstructure.read(v, slots[8], reverseS);
        reversePower = -Math.abs(Superstructure.read(v, slots[9], reversePower));
    }

    private static final double TWO_PI = 2.0 * Math.PI;

    /**
     * Starts one turn (one ball). Refused (false) unless IDLE: a fault waits for {@link #rephase}, a turn in progress
     * finishes first.
     *
     * @param isNectar the staged ball is NECTAR (the longer nominal turn); UNKNOWN uses the NECTAR time (the safe side)
     */
    public boolean feed(double tS, boolean isNectar) {
        if (state != State.IDLE) {
            return false;
        }
        nectar = isNectar;
        retried = false;
        suspect = false;
        startTurn(tS);
        event = Event.FEED_STARTED;
        return true;
    }

    private void startTurn(double tS) {
        state = State.TURNING;
        stateSinceS = tS;
        edgeSeen = false;
        double nominal = nectar ? nominalNectarS : nominalPollenS;
        timeoutS = nominal * (phaseKnown ? timeoutFactor : firstTimeoutFactor);
        if (!phaseKnown) {
            phase = 0.0;
        }
    }

    /**
     * One loop.
     *
     * @param tS        loop time (s)
     * @param dtS       the loop's capped step (s) for the phase integral
     * @param s2Edge    an S2 falling edge this loop (a ball left the gate)
     * @param ballStaged S2 shows a ball at the gate
     */
    public void update(double tS, double dtS, boolean s2Edge, boolean ballStaged) {
        event = Event.NONE;
        indexerOverride = Double.NaN;
        double dt = dtS > 0.0 && !Double.isNaN(dtS) ? dtS : 0.0;
        switch (state) {
            case TURNING:
            case RETRY:
                power = feedPower;
                advance(dt, feedPower);
                if (s2Edge) {
                    phase = releasePhase;
                    phaseKnown = true;
                    edgeSeen = true;
                    event = Event.RELEASED;
                }
                if (edgeSeen && phase >= 1.0) {
                    finishTurn(tS);
                } else if (!edgeSeen && tS - stateSinceS >= timeoutS - 1e-9) {
                    suspect = true;
                    event = Event.SUSPECT;
                    enter(State.FINISH_SLOW, tS);
                    double remaining = Math.max(0.0, 1.0 - phase);
                    finishLimitS = remaining / Math.max(1e-6, rate(slowPower)) + finishMarginS;
                    power = slowPower;
                }
                break;
            case FINISH_SLOW:
                power = slowPower;
                advance(dt, slowPower);
                if (s2Edge) {
                    // The ball left late: the shot is still suspect (timed out), and the phase is known again.
                    phase = Math.max(phase, releasePhase);
                    phaseKnown = true;
                    edgeSeen = true;
                    event = Event.RELEASED;
                }
                if (phase >= 1.0 || tS - stateSinceS >= finishLimitS - 1e-9) {
                    phase = 0.0;
                    if (edgeSeen || !ballStaged) {
                        // Released late, or the gate is clear: the turn is done (suspect stays set for the shot).
                        finishTurn(tS);
                    } else if (!retried) {
                        retried = true;
                        enter(State.REVERSE, tS);
                        power = 0.0;
                        indexerOverride = reversePower;
                        event = Event.RETRYING;
                    } else {
                        fault();
                    }
                }
                break;
            case REVERSE:
                power = 0.0;
                indexerOverride = reversePower;
                if (tS - stateSinceS >= reverseS - 1e-9) {
                    indexerOverride = Double.NaN;
                    startTurn(tS);
                    state = State.RETRY;
                }
                break;
            case FAULT:
                power = 0.0;
                break;
            default:
                power = 0.0;
                break;
        }
        if (state == State.TURNING || state == State.RETRY || state == State.FINISH_SLOW) {
            // the phase estimate never runs away
            phase = Math.min(phase, 1.0);
        }
    }

    private double rate(double cmd) {
        return feedPower > 1e-6 ? rateTurnsPerS * cmd / feedPower : 0.0;
    }

    private void advance(double dt, double cmd) {
        phase += rate(cmd) * dt;
    }

    private void finishTurn(double tS) {
        state = State.IDLE;
        stateSinceS = tS;
        phase = 0.0;
        power = 0.0;
        turns++;
        event = event == Event.RELEASED ? Event.RELEASED : Event.TURN_DONE;
        lastTurnDone = true;
    }

    private boolean lastTurnDone;

    /** True once per finished turn (read and cleared by the caller each loop). */
    public boolean takeTurnDone() {
        boolean d = lastTurnDone;
        lastTurnDone = false;
        return d;
    }

    private void fault() {
        state = State.FAULT;
        power = 0.0;
        indexerOverride = Double.NaN;
        event = Event.GATE_FAULT;
    }

    private void enter(State s, double tS) {
        state = s;
        stateSinceS = tS;
    }

    /** Robot Check's Gate Re-phase: the pit crew turned the crank by hand to its marked closed position. */
    public void rephase() {
        state = State.IDLE;
        phase = 0.0;
        phaseKnown = true;
        power = 0.0;
        suspect = false;
        event = Event.REPHASED;
    }

    /** A new INIT after an app restart: the phase is unknown, the fault stays until re-phased. */
    public void forgetPhase() {
        phaseKnown = false;
    }

    /**
     * Stops a turn in progress (an end stop); the crank is left where it is with the phase kept, so {@link #closed()}
     * stays false until a turn finishes it (the next feed runs on from the kept phase).
     */
    public void halt() {
        if (state != State.FAULT) {
            state = State.IDLE;
        }
        power = 0.0;
        indexerOverride = Double.NaN;
    }

    public State state() {
        return state;
    }

    public Event event() {
        return event;
    }

    /** The gate servo power this loop. */
    public double power() {
        return power;
    }

    /** The indexer power recovery asks for (the brief reverse), NaN = none. */
    public double indexerOverride() {
        return indexerOverride;
    }

    /** The phase estimate (turns, 0 = closed). */
    public double phase() {
        return phase;
    }

    public boolean phaseKnown() {
        return phaseKnown;
    }

    /** The last turn timed out (the shot is suspect). */
    public boolean suspect() {
        return suspect;
    }

    public boolean faulted() {
        return state == State.FAULT;
    }

    /**
     * IDLE with the finger closed (its last S2 re-phase or the slow finish): the re-home may start. A turn halted part
     * way (the phase kept past 0) is not closed (M5 review fix).
     */
    public boolean closed() {
        return state == State.IDLE && phase <= 1e-6;
    }

    /** The timeout of the turn in progress (s). */
    public double timeoutS() {
        return timeoutS;
    }

    public int turns() {
        return turns;
    }
}
