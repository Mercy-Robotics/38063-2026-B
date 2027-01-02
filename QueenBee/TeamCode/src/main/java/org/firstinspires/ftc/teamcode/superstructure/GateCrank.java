package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * The gate crank: a continuous servo that turns one full turn per ball. Nothing senses its phase, so the phase is
 * estimated from the command and set again on each S2 edge.
 * With no S2 edge in time, recovery runs in order: finish the turn slowly (a full turn always closes the finger); if S2
 * still shows a ball, reverse the indexer briefly and retry once; then GATE_FAULT, until the driver presses the
 * indexer reverse. A wheel dip sets the phase as an S2 edge does, whatever S2 shows (touching balls, or a dead beam).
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
    /**
     * The phase (turns) when a dip is seen: {@link #releasePhase} and the shortest way from there to a seen dip, 0.1 s.
     * A slower dip then runs the finger on, never short: it is shut at 0.85 to 1.05 of the set rate. MEASURE
     */
    public double dipPhase = 0.785;
    /** No ball's dip is seen before this phase. */
    public double dipFromPhase = 0.6;
    /** After one turn with S2 still blocked, the finger waits closed this long for the wheel dip (s). */
    public double dipWaitS = 0.12;
    /** The turn is over and S2 is not read: this long until the gate gives up (s). MEASURE: a real hub gap. */
    public double unreadWaitS = 0.5;

    /**
     * A finished turn that ran past closed by this much (turns) or less left the finger closed: 54 deg, 14 mm of the
     * finger's 68 mm, and under half of the 120 deg at which it lets a ball by. A loop over 52 ms at the full rate runs
     * farther. MEASURE
     */
    public double closedTurns = 0.15;
    /**
     * A finger in doubt that is surely within this far (turns) past closed still holds a ball, which the lane may push
     * onto it: 90 deg, 30 deg short of where it lets one by. MEASURE
     */
    public double holdTurns = 0.25;

    /** Two dips farther apart than this have a missed ball between them. */
    private static final double MAX_RATE_ERROR = 0.3;
    private static final String[] NAMES = {"Gate.FEED_POWER", "Gate.TURN_POLLEN_S", "Gate.TURN_NECTAR_S"};
    private final Tunables tunables = new Tunables(NAMES);

    /**
     * The finger was last seen not closed. Static, so that the next OpMode knows it too; a power-off or a hand loses it,
     * and then only an eye can tell.
     */
    private static boolean leftOpen;
    /** Where it was then (turns), NaN if that was not known, and whether a finished turn had run past closed. */
    private static double leftPhase = Double.NaN;
    private static boolean leftPast;
    private static double leftSlack;
    /** When an OpMode last saw it there (ns). */
    private static long leftNs;
    /** As long as the turret zero is carried ({@code TurretZero.handoffMaxAgeS}): later a hand may have turned it. */
    private static final double CARRY_MAX_AGE_S = 30.0;

    private long nowNs;
    /** {@link #restore} took a phase that ages until START. */
    private boolean carried;

    /** When the flywheel last had power (ns): the next OpMode's gate waits for that coast too. */
    private static boolean wheelPowered;
    private static long wheelPoweredNs;

    private State state = State.IDLE;
    /** The driver cleared a fault: the lane may push at an open gate until the next turn. */
    private boolean driverRetry;
    private boolean retryWanted = true;
    private Event event = Event.NONE;
    private double phase;
    /** Turns past closed since the turn's start, which {@link #phase} stops at. */
    private double overshoot;
    /**
     * The finger may stand this far (turns) past {@link #phase}: the edge or dip that last set it came at any time in
     * its loop, and {@link #phase} takes it as just then.
     */
    private double slack;
    /** {@link #seen}, for this loop's {@link #update}. */
    private double edgeAgeS = Double.NaN;
    private double edgeLoopS = Double.NaN;
    private double dipLoopS = Double.NaN;
    /** The phase is unknown only because a slow loop left the finger's place in doubt. */
    private boolean doubted;
    /** In doubt, but within {@link #holdTurns} wherever it is. */
    private boolean holds;
    /** The last thing was a finished turn, so a phase over 0 is travel past closed. */
    private boolean finished;
    private boolean phaseKnown;
    private boolean edgeSeen;
    private boolean closing;
    /** A turn showed no ball leaving and none has left since: the next such turn faults, across feeds. */
    private boolean failedTurn;
    private boolean lastTurnDone;
    private boolean suspect;
    private double stateSinceS;
    private double timeoutS;
    private double finishLimitS;
    private boolean nectar;
    private double power;
    private double indexerOverride = Double.NaN;
    private boolean ballLeft;
    private boolean blind;
    private boolean unread;
    /** S2 was not read in some loop of this turn: the ball may have left unseen. */
    private boolean unreadInTurn;
    private double unreadSinceS;
    /** The crank's rate over {@link #rateTurnsPerS}, from the turning between two dips. */
    private double rateScale = 1.0;
    /** Turns at the set rate since the last dip. */
    private double sinceDip = Double.POSITIVE_INFINITY;
    private boolean beamDoubt;
    private boolean beamMoved;
    private boolean beamStuck;
    private double closedAtS;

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
        suspect = false;
        startTurn(tS);
        event = Event.FEED_STARTED;
        return true;
    }

    /** A new OpMode: a gate left part open is not closed; where the finger is, only if the last one knew. */
    public void restore() {
        failedTurn = false;
        carried = leftOpen;
        if (leftOpen) {
            phaseKnown = !Double.isNaN(leftPhase);
            phase = phaseKnown ? leftPhase : releasePhase;
            finished = leftPast;
            slack = leftSlack;
        }
    }

    /**
     * The loop's real time, before anything else in it. Until START a carried phase keeps its age, and one that is too
     * old is unknown: in INIT a hand is most likely at the finger.
     */
    public void clock(long ns, boolean started) {
        if (carried && (ns - leftNs) * 1e-9 > CARRY_MAX_AGE_S) {
            phaseKnown = false;
            phase = releasePhase;
            finished = false;
            carried = false;
        }
        carried &= !started;
        nowNs = ns;
    }

    private void leave() {
        if (!carried) {
            leftNs = nowNs;
        }
        leftOpen = !closed();
        leftPhase = phaseKnown && state != State.FAULT ? phase : Double.NaN;
        leftPast = ranPast();
        leftSlack = slack;
    }

    public static void forgetLeftOpen() {
        leftOpen = false;
        wheelPowered = false;
    }

    public static void wheelPowered(long nowNs) {
        wheelPowered = true;
        wheelPoweredNs = nowNs;
    }

    /** The flywheel has had no power for this long (s). A time before the stamp is another clock's. */
    public static boolean wheelCoasted(long nowNs, double coastS) {
        return !wheelPowered || nowNs < wheelPoweredNs || (nowNs - wheelPoweredNs) * 1e-9 >= coastS - 1e-9;
    }

    /** The indexer may push forward outside a turn. */
    public boolean mayPush() {
        return closed() || driverRetry || holds;
    }

    /** Not known to be closed, but it holds a ball: the next turn's edge sets the phase again. */
    public boolean holds() {
        return holds;
    }

    private void startTurn(double tS) {
        driverRetry = false;
        doubted = false;
        holds = false;
        closing = false;
        state = State.TURNING;
        stateSinceS = tS;
        edgeSeen = false;
        closedAtS = Double.NaN;
        unreadInTurn = false;
        unreadSinceS = Double.NaN;
        double nominal = nectar ? nominalNectarS : nominalPollenS;
        timeoutS = nominal * (phaseKnown ? timeoutFactor : firstTimeoutFactor);
        if (!phaseKnown) {
            phase = 0.0;
            slack = 0.0;
        }
        overshoot = 0.0;
        finished = false;
    }

    /**
     * Turns a halted finger slowly home, with no ball at the gate and no retry or fault after it; false when nobody knows
     * where the finger is, or when it halted before the release point: a ball that S2 does not show may still be there.
     */
    public boolean close(double tS) {
        if (!canClose()) {
            return false;
        }
        closing = true;
        doubted = false;
        edgeSeen = true;
        overshoot = 0.0;
        finished = false;
        enter(State.FINISH_SLOW, tS);
        finishLimitS = (1.0 - phase) / Math.max(1e-6, rate(slowPower)) + finishMarginS;
        power = slowPower;
        return true;
    }

    public boolean canClose() {
        return state == State.IDLE && phaseKnown && !closed() && (phase >= releasePhase - 1e-9 || ranPast());
    }

    public boolean closing() {
        return closing && state == State.FINISH_SLOW;
    }

    /**
     * What the wheel says; call before {@link #update}.
     * @param dipped the wheel dipped in this turn
     * @param dead S2 is faulted: only a dip shows that a ball left
     * @param doubt S2 has not moved since an earlier dip, and at most one ball can be left
     */
    public void evidence(boolean dipped, boolean dead, boolean doubt) {
        ballLeft = dipped;
        blind = dead;
        beamDoubt = doubt;
    }

    /** The shot is still asked for and allowed; without that no second turn starts. Call before {@link #update}. */
    public void wantRetry(boolean wanted) {
        retryWanted = wanted;
    }

    /** S2 was not read this loop; call before {@link #update} and pass a staged ball there: it is not proven gone. */
    public void unread(boolean missing) {
        unread = missing;
    }

    /**
     * When the evidence of the next {@link #update} arose; NaN: in its own loop.
     * @param edgeAgeS how long ago the S2 edge was first read (the beam's debounce)
     * @param edgeLoopS the time of the loop that first read it
     * @param dipLoopS the time of the loop with the wheel dip's first low sample
     */
    public void seen(double edgeAgeS, double edgeLoopS, double dipLoopS) {
        this.edgeAgeS = edgeAgeS;
        this.edgeLoopS = edgeLoopS;
        this.dipLoopS = dipLoopS;
    }

    /**
     * @param dtS the loop's whole time (s)
     * @param s2Edge a ball left the gate this loop
     * @param ballStaged S2 shows a ball at the gate
     */
    public void update(double tS, double dtS, boolean s2Edge, boolean ballStaged) {
        event = Event.NONE;
        beamStuck = false;
        indexerOverride = Double.NaN;
        double dt = dtS > 0.0 && !Double.isNaN(dtS) ? dtS : 0.0;
        unreadInTurn |= unread;
        if (s2Edge || ballLeft) {
            failedTurn = false;
        }
        switch (state) {
            case TURNING:
            case RETRY:
                power = feedPower;
                advance(dt, feedPower);
                if (s2Edge) {
                    // only the first ball of a turn is surely at the release point: a later one must not move the phase
                    if (!edgeSeen) {
                        // the travel since the beam was first read clear is sure; the time within that loop is not
                        phase = releasePhase + rate(feedPower) * since();
                        overshoot = 0.0;
                        slack = rate(feedPower) * seenLoop(dt);
                        phaseKnown = true;
                        edgeSeen = true;
                    }
                    event = Event.RELEASED;
                }
                // a ball that rests with a hole on S2 shows no edge; with a known phase the turn still ends after one turn,
                // since running on to the timeout is a second turn that can push out another ball
                if (!edgeSeen && ballLeft && phase >= dipFromPhase) {
                    // one turn lies between two dips, whatever the climb takes
                    double scale = 1.0 / sinceDip;
                    if (Math.abs(scale - 1.0) <= MAX_RATE_ERROR) {
                        rateScale += 0.5 * (scale - rateScale);
                    }
                    sinceDip = 0.0;
                    phase = dipPhase;
                    overshoot = 0.0;
                    slack = rate(feedPower) * (dipLoopS > dt ? dipLoopS : dt);
                    phaseKnown = true;
                    edgeSeen = true;
                }
                if (phase >= 1.0 && (edgeSeen || phaseKnown && !ballStaged && !blind)) {
                    failedTurn &= ballStaged;
                    finishTurn(tS);
                } else if (!edgeSeen && phase >= 1.0 && Double.isNaN(closedAtS)) {
                    closedAtS = tS;
                    power = 0.0;
                } else if (!edgeSeen && tS - closedAtS < dipWaitS - 1e-9) {
                    power = 0.0; // running on now would push out the next of two touching balls
                } else if (!edgeSeen && phase >= 1.0 && unreadInTurn && ballStaged) {
                    endUnseen(tS);
                } else if (!edgeSeen && (phase >= 1.0 && (phaseKnown || blind) || tS - stateSinceS >= timeoutS - 1e-9)) {
                    suspect = true;
                    event = Event.SUSPECT;
                    enter(State.FINISH_SLOW, tS);
                    double remaining = Math.max(0.0, 1.0 - phase);
                    finishLimitS = remaining / Math.max(1e-6, rate(slowPower)) + finishMarginS;
                    power = slowPower;
                }
                break;
            case FINISH_SLOW:
                if (power > 0.0) { // a finger held for an unread S2 does not travel
                    advance(dt, slowPower);
                }
                power = slowPower;
                if (s2Edge) {
                    // the ball left late: still suspect, but the phase is known again
                    double sure = releasePhase + rate(slowPower) * since();
                    if (phase <= sure) {
                        slack = rate(slowPower) * seenLoop(dt);
                        phase = sure;
                    }
                    phaseKnown = true;
                    edgeSeen = true;
                    event = Event.RELEASED;
                }
                if (phase >= 1.0 || tS - stateSinceS >= finishLimitS - 1e-9) {
                    settle();
                    if (edgeSeen || ballLeft || !ballStaged) {
                        failedTurn &= ballStaged || closing; // closing an empty gate shows no ball leaving
                        finishTurn(tS);
                    } else if (unreadInTurn) {
                        endUnseen(tS);
                    } else if (!failedTurn) {
                        failedTurn = true;
                        beamMoved = false;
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
                beamMoved |= !ballStaged;
                if (ballLeft) {
                    indexerOverride = Double.NaN;
                    finishTurn(tS);
                } else if (tS - stateSinceS >= reverseS - 1e-9) {
                    indexerOverride = Double.NaN;
                    if (unreadInTurn) {
                        endUnseen(tS);
                    } else if (beamDoubt && !beamMoved) {
                        beamStuck = true; // a last ball would have rolled back off S2
                        failedTurn = false;
                        finishTurn(tS);
                    } else if (!retryWanted) {
                        finishTurn(tS); // the slow finish closed the finger: that ends the shot
                    } else {
                        startTurn(tS);
                        state = State.RETRY;
                    }
                }
                break;
            default:
                power = 0.0;
                break;
        }
        if (state == State.TURNING || state == State.RETRY || state == State.FINISH_SLOW) {
            // the phase estimate never runs away
            phase = Math.min(phase, 1.0);
        }
        seen(Double.NaN, Double.NaN, Double.NaN);
        leave();
    }

    private double since() {
        return edgeAgeS > 0.0 ? edgeAgeS : 0.0;
    }

    private double seenLoop(double dt) {
        return Double.isNaN(edgeLoopS) ? dt : edgeLoopS;
    }

    /**
     * The turn is over, but the ball may have left while S2 was not read: a retry could push out the next one. Waits for a
     * reading with the finger closed; then only a known phase proves that it is closed.
     */
    private void endUnseen(double tS) {
        power = 0.0;
        if (unread) {
            phase = 1.0;
            if (Double.isNaN(unreadSinceS)) {
                unreadSinceS = tS;
            }
            if (tS - unreadSinceS >= unreadWaitS - 1e-9) {
                fault();
            }
        } else if (phaseKnown) {
            finishTurn(tS);
        } else {
            fault();
        }
    }

    private double rate(double cmd) {
        return feedPower > 1e-6 ? rateScale * rateTurnsPerS * cmd / feedPower : 0.0;
    }

    private void advance(double dt, double cmd) {
        phase += rate(cmd) * dt;
        if (state == State.FINISH_SLOW || Double.isNaN(closedAtS)) { // not while the finger waits for a dip
            overshoot += Math.max(0.0, Math.min(rate(cmd) * dt, phase - 1.0));
        }
        sinceDip += rate(cmd) * dt / rateScale;
    }

    private void finishTurn(double tS) {
        state = State.IDLE;
        stateSinceS = tS;
        finished = settle(); // the next turn starts from here
        power = 0.0;
        if (event != Event.RELEASED) {
            event = Event.TURN_DONE;
        }
        lastTurnDone = true;
    }

    /**
     * The phase a turn ends at: 0 only if the finger is within {@link #closedTurns} past closed wherever it may be,
     * else how far it surely ran past. False, with the phase unknown, when it can't be told.
     */
    private boolean settle() {
        double p = overshoot % 1.0;
        if (p + slack <= closedTurns) {
            phase = 0.0;
        } else if (p > closedTurns && slack <= closedTurns) {
            phase = p;
        } else {
            phase = releasePhase;
            phaseKnown = false;
            doubted = true;
            holds = p + slack <= holdTurns;
            return false;
        }
        return true;
    }

    /** True once per finished turn. */
    public boolean takeTurnDone() {
        boolean d = lastTurnDone;
        lastTurnDone = false;
        return d;
    }

    /** The crank gives up: turns without any sign of a ball leaving. */
    public void fault() {
        state = State.FAULT;
        holds = false;
        power = 0.0;
        indexerOverride = Double.NaN;
        event = Event.GATE_FAULT;
        leave();
    }

    /** The driver wants another try. Nobody knows where the finger is: {@link #closed} stays false until a turn ends. */
    public void clearFault() {
        if (state == State.FAULT) {
            state = State.IDLE;
            phase = releasePhase;
            phaseKnown = false;
            finished = false;
            driverRetry = true;
            doubted = false;
            failedTurn = false;
        }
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
        leave();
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

    /** This loop: the lane is empty and S2 still shows a ball. */
    public boolean beamStuck() {
        return beamStuck;
    }

    public boolean doubted() {
        return doubted;
    }

    public boolean faulted() {
        return state == State.FAULT;
    }

    /** IDLE with the finger closed; a turn halted part way or a cleared fault is not closed. */
    public boolean closed() {
        return state == State.IDLE && phase <= 1e-6;
    }

    /** A finished turn ran too far past closed, as a slow loop at its end does. */
    public boolean ranPast() {
        return state == State.IDLE && finished && phase > 1e-6;
    }

    public double timeoutS() {
        return timeoutS;
    }
}
