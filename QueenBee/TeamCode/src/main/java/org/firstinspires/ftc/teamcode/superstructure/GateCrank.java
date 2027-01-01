package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * The gate crank: a continuous servo that turns one full turn per ball. Nothing senses its phase, so the phase is
 * estimated from the command and set again on each S2 edge.
 * With no S2 edge in time, recovery runs in order: finish the turn slowly (a full turn always closes the finger); if S2
 * still shows a ball, reverse the indexer briefly and retry once; then GATE_FAULT, which stays for the OpMode.
 */
public final class GateCrank {
    private static final double TWO_PI = 2.0 * Math.PI;

    public enum State { IDLE, TURNING, FINISH_SLOW, REVERSE, RETRY, FAULT }

    public enum Event { NONE, FEED_STARTED, RELEASED, TURN_DONE, SUSPECT, RETRYING, GATE_FAULT }

    /** Crank rate at {@link #feedPower} (turns/s). MEASURE */
    public double rateTurnsPerS = 17.95 / TWO_PI;
    public double feedPower = 1.0;
    public double slowPower = 0.3;
    /** The phase (turns) where a ball leaves the gate (the S2 edge). MEASURE */
    public double releasePhase = 3.14 / TWO_PI;
    /** The finger still blocks the ball up to this phase (turns). MEASURE */
    public double fingerClearPhase = 0.25;
    /**
     * With more balls to fire, a turn goes on to here (turns past closed) and waits with the finger still blocking, so the
     * next ball leaves without the opening travel. Keep it well under {@link #fingerClearPhase}: nothing senses the
     * phase. MEASURE
     */
    public double parkPhase = 0.12;
    /** From here (turns) the finger blocks again on the way back, so the pads may let the next ball up. MEASURE */
    public double fingerBackPhase = 0.85;
    /** Nominal turn time (s). */
    public double nominalPollenS = 0.35;
    public double nominalNectarS = 0.5;
    public double timeoutFactor = 1.5;
    /** The first feed after a restart: the phase is unknown. */
    public double firstTimeoutFactor = 2.0;
    /** Recovery's indexer reverse (s). */
    public double reverseS = 0.15;
    public double reversePower = -0.4;
    /** Added to the slow finish's estimated time (s). */
    public double finishMarginS = 0.3;

    private static final String[] NAMES = {"Gate.FEED_POWER", "Gate.TURN_POLLEN_S", "Gate.TURN_NECTAR_S"};
    private final Tunables tunables = new Tunables(NAMES);

    private State state = State.IDLE;
    private Event event = Event.NONE;
    private double phase;
    private boolean phaseKnown;
    private boolean edgeSeen;
    private boolean retried;
    private boolean lastTurnDone;
    private boolean suspect;
    private double stateSinceS;
    private double timeoutS;
    private double finishLimitS;
    private boolean nectar;
    private double power;
    private double indexerOverride = Double.NaN;
    private boolean another;
    private boolean parked;


    public void fill(TuningView v) {
        if (tunables.use(v)) {
            feedPower = tunables.get(0, feedPower);
            nominalPollenS = tunables.get(1, nominalPollenS);
            nominalNectarS = tunables.get(2, nominalNectarS);
        }
    }

    /** Starts one turn; refused unless IDLE. An UNKNOWN ball counts as NECTAR, the longer turn. */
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

    /** More balls wait behind this one: the turn ends at {@link #parkPhase}. */
    public void another(boolean more) {
        another = more;
    }

    private void startTurn(double tS) {
        parked = false;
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
     * @param dtS the loop's capped step (s)
     * @param s2Edge a ball left the gate this loop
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
                // a ball that rests with a hole on S2 shows no edge; with a known phase the turn still ends after one turn,
                // since running on to the timeout is a second turn that can push out another ball
                if (phase >= turnEnd() && (edgeSeen || phaseKnown && !ballStaged)) {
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
                    // the ball left late: still suspect, but the phase is known again
                    phase = Math.max(phase, releasePhase);
                    phaseKnown = true;
                    edgeSeen = true;
                    event = Event.RELEASED;
                }
                if (phase >= 1.0 || tS - stateSinceS >= finishLimitS - 1e-9) {
                    phase = 0.0;
                    if (edgeSeen || !ballStaged) {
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
            default:
                power = 0.0;
                break;
        }
        if (state == State.TURNING || state == State.RETRY || state == State.FINISH_SLOW) {
            // the phase estimate never runs away
            phase = Math.min(phase, state == State.FINISH_SLOW ? 1.0 : turnEnd());
        }
    }

    private double turnEnd() {
        return another ? 1.0 + parkPhase : 1.0;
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
        parked = another && phase > 1.0;
        phase = parked ? phase - 1.0 : 0.0;
        power = 0.0;
        if (event != Event.RELEASED) {
            event = Event.TURN_DONE;
        }
        lastTurnDone = true;
    }

    /** True once per finished turn. */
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

    /** Stops a turn in progress and keeps its phase, so {@link #closed} stays false until the next feed finishes it. */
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

    public double power() {
        return power;
    }

    /** The indexer power that recovery asks for; NaN = none. */
    public double indexerOverride() {
        return indexerOverride;
    }

    /** Turns; 0 = closed. */
    public double phase() {
        return phase;
    }

    public boolean phaseKnown() {
        return phaseKnown;
    }

    /** The last turn timed out. */
    public boolean suspect() {
        return suspect;
    }

    public boolean faulted() {
        return state == State.FAULT;
    }

    /** IDLE with the finger closed (at 0 or parked); a turn halted part way is not closed. */
    public boolean closed() {
        return state == State.IDLE && (phase <= 1e-6 || parked);
    }

    /** Closed, or a ball has left and the finger is back: the next ball may come up while the crank finishes. */
    public boolean blocking() {
        return closed() || state == State.TURNING && another && edgeSeen && phase >= fingerBackPhase;
    }

    /** Time from the start of a turn until the finger can let a ball by (s). */
    public double fingerClearS() {
        return Math.max(0.0, fingerClearPhase - phase) / rateTurnsPerS;
    }

    public double timeoutS() {
        return timeoutS;
    }
}
