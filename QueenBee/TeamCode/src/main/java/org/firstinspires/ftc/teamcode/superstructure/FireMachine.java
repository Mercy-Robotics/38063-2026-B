package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.shot.DriftLead;

/**
 * One ball per gate turn: IDLE, FEED_ONE, RECOVER, DONE, ABORT.
 * <ul>
 * <li>A feed needs an asked shot with the fire permit, a staged ball, clamped escapement pads, and a clear shovel. A
 * started turn is never cut, because the finger must close.</li>
 * <li>The ball counts as fired on the S2 falling edge. A wheel dip in the turn confirms it, and also counts it when S2
 * shows nothing (then S2 is suspect). While S2 stays blocked or is faulted, a smaller dip is enough.</li>
 * <li>RECOVER waits for the closed gate, the wheel back in its band, and the minimum time.</li>
 * </ul>
 */
public final class FireMachine {
    public static final class In {
        public double tS;
        public double dtS;
        public boolean fireAsked;
        /** {@code RobotState.fire.permit}. */
        public boolean permit;
        public boolean holdFire;
        public boolean shovelClear = true;
        public boolean ballStaged;
        /** No S2 edge will come, so the gate is never told that a ball still sits there. */
        public boolean s2Fault;
        public int held;
        public boolean countKnown;
        public BallType headType = BallType.UNKNOWN;
        public boolean s2Falling;
        /** For an S2 edge: how long ago the beam was first read clear, and that loop's time (s); NaN: this loop. */
        public double s2AgeS = Double.NaN;
        public double s2SeenLoopS = Double.NaN;
        /** S2 was read this loop; without that the gate can't take it as clear. */
        public boolean s2Read = true;
        public double wheelRadPerS;
        /** The same speed without the loop's jitter; NaN while invalid. */
        public double sampledRadPerS = Double.NaN;
        public double batteryV = Double.NaN;
        /** S2 has not moved since an earlier shot by the dip alone. */
        public boolean beamDoubt;
        public boolean gateOk = true;
        /** rad/s */
        public double wheelTargetRadPerS;
        public boolean presetShot;
        public double robotSpeedMps;
        public double yawRateRadPerS;
    }

    /** The wheel dips by this fraction as a ball leaves. */
    public double dipFracPollen = 0.04;
    public double dipFracNectar = 0.04;
    /**
     * The same, for the fall of the smoothed speed from its peak in the turn, used only while S2 cannot tell: near
     * 195 rad/s a POLLEN takes only 1.9% and a NECTAR 2.8%. MEASURE
     */
    public double softDipFrac = 0.01;
    /** The smoothing (s): one encoder count is 0.8% of a reading. */
    public double meanS = 0.02;
    /** The wheel's loss in one turn over the battery's loss. */
    public double sagShare = 0.5;
    /** No ball reaches the wheel this soon after the turn starts (s). */
    public double noDipS = 0.1;
    /** The dip may still come this long after the turn (s). */
    public double dipLateS = 0.08;
    /** Minimum recovery before the next feed (s). */
    public double recoverPollenS = 0.05;
    public double recoverNectarS = 0.15;
    /** RECOVER gives up after this (s). */
    public double recoverTimeoutS = 1.0;
    /**
     * With S2 faulted, this many turns in a row without a dip while the count says a ball is there are a stuck gate.
     * Not under {@link IndexMachine#emptyTurns}, so that a self-driving robot clears a false count first.
     */
    public int noDipTurns = 4;
    /** ABORT clears after this (s). */
    public double abortS = 0.3;
    /** RECOVER ends with the wheel within this fraction of its target. */
    public double recoverBand = 0.03;

    public final GateCrank gate;
    public final Escapement escapement;

    private SuperState.Fire state = SuperState.Fire.IDLE;
    private double sinceS;
    private BallType piece = BallType.UNKNOWN;
    private double refRadPerS = Double.NaN;
    private double dipFrac;
    private int lowSamples;
    /** The loop of the first low sample (s): the dip came at any time in it. */
    private double lowLoopS;
    private boolean dipSeen;
    private boolean softDip;
    private int dipless;
    private double feedS;
    private double peakRadPerS;
    private double fall;
    private double mean;
    private double startV;
    private boolean counted;
    private double turnDoneS = Double.NaN;
    private boolean fired;
    private boolean confirmed;
    private boolean dipWithoutEdge;
    private Refusal refusal = Refusal.NONE;

    public FireMachine(GateCrank gate, Escapement escapement) {
        this.gate = gate;
        this.escapement = escapement;
    }

    public void fill(TuningView v) {
        gate.fill(v);
        escapement.fill(v);
    }

    public void update(In in, SuperState s) {
        fired = false;
        dipWithoutEdge = false;
        refusal = Refusal.NONE;
        double t = in.tS;
        boolean edge = in.s2Falling && (state == SuperState.Fire.FEED_ONE);

        if (state == SuperState.Fire.FEED_ONE) {
            watchDip(in, t);
        }
        gate.evidence(dipSeen || softDip, in.s2Fault, in.beamDoubt && in.held <= 1);
        if (in.held == 0) {
            dipless = Math.min(dipless, noDipTurns - 1); // an empty lane; the next ball gets one turn
        }
        gate.unread(!in.s2Read && !in.s2Fault);
        gate.seen(in.s2AgeS, in.s2SeenLoopS, dipSeen ? lowLoopS : Double.NaN);
        gate.wantRetry(in.fireAsked && !in.holdFire && in.permit && in.shovelClear && in.gateOk);
        gate.update(t, in.dtS, edge, (in.ballStaged || !in.s2Read) && !in.s2Fault);
        boolean turnDone = gate.takeTurnDone();
        if (gate.faulted()) {
            s.gateFault = true;
        }
        // the pads may clamp while the fire gate is still closed, so the clamp adds no wait
        escapement.update(t, clampWanted(in), gate.closed());

        switch (state) {
            case IDLE:
            case DONE:
                if (in.fireAsked) {
                    refusal = why(in);
                    if (refusal == Refusal.NONE && in.s2Fault && dipless >= noDipTurns) {
                        gate.fault();
                        s.gateFault = true;
                        refusal = Refusal.GATE_FAULT;
                    }
                    if (refusal == Refusal.NONE && escapement.clamped()
                            && gate.feed(t, in.headType != BallType.POLLEN)) {
                        startFeed(in, t);
                    }
                }
                if (state != SuperState.Fire.FEED_ONE) {
                    state = in.countKnown && in.held == 0 ? SuperState.Fire.DONE : SuperState.Fire.IDLE;
                }
                break;
            case FEED_ONE:
                if (edge && !counted) {
                    counted = true;
                    fire(s, t, dipSeen);
                }
                if (turnDone) {
                    turnDoneS = t;
                    dipSeen |= softDip;
                }
                if (!Double.isNaN(turnDoneS)) {
                    if (!counted && dipSeen) {
                        counted = true;
                        dipWithoutEdge = true;
                        fire(s, t, true);
                    }
                    if (counted && !confirmed && dipSeen) {
                        confirmed = true;
                    }
                    if (t - turnDoneS >= dipLateS - 1e-9 || (counted && dipSeen)) {
                        dipless = counted ? 0 : dipless + 1;
                        enter(SuperState.Fire.RECOVER, t);
                    }
                }
                if (gate.faulted()) {
                    enter(SuperState.Fire.ABORT, t);
                }
                break;
            case RECOVER:
                double need = piece == BallType.POLLEN ? recoverPollenS : recoverNectarS;
                boolean inBand = !(in.wheelTargetRadPerS > 0.0)
                        || Math.abs(in.wheelRadPerS - in.wheelTargetRadPerS) <= recoverBand * in.wheelTargetRadPerS;
                if ((gate.closed() && inBand && t - sinceS >= need - 1e-9) || t - sinceS >= recoverTimeoutS - 1e-9) {
                    enter(in.countKnown && in.held == 0 ? SuperState.Fire.DONE : SuperState.Fire.IDLE, t);
                }
                if (gate.faulted()) {
                    enter(SuperState.Fire.ABORT, t);
                }
                break;
            case ABORT:
                if (t - sinceS >= abortS - 1e-9 && (!gate.faulted() || !in.fireAsked)) {
                    enter(SuperState.Fire.IDLE, t);
                }
                break;
            default:
                enter(SuperState.Fire.IDLE, t);
                break;
        }
        s.fire = state;
        s.feedWindowOpen = state == SuperState.Fire.FEED_ONE;
        s.gate = gateState();
        s.gateKnown = gate.phaseKnown();
        s.gatePhaseRad = gate.phase() * 2.0 * Math.PI;
        s.gateRateRadPerS = gate.power() != 0.0
                ? gate.rateTurnsPerS * gate.power() / Math.max(1e-6, gate.feedPower) * 2.0 * Math.PI : 0.0;
    }

    /** A shot is asked with a ball staged; only the permit or a preset shot's stillness may still be missing. */
    boolean clampWanted(In in) {
        return in.fireAsked && in.ballStaged && !in.holdFire && in.shovelClear && in.gateOk && !gate.faulted();
    }

    /** Why a feed is refused now; NONE when it may start. */
    public Refusal why(In in) {
        if (in.holdFire) {
            return Refusal.HOLD_FIRE;
        }
        if (!in.shovelClear) {
            return Refusal.SHOT_SHOVEL_OUT;
        }
        if (!in.gateOk || gate.faulted()) {
            return Refusal.GATE_FAULT;
        }
        if (!in.permit) {
            return Refusal.FIRE_GATE;
        }
        if (in.presetShot && !(Math.abs(in.robotSpeedMps) < DriftLead.STILL_MAX_SPEED_MPS
                && Math.abs(in.yawRateRadPerS) < DriftLead.STILL_MAX_YAW_RAD_PER_S)) {
            return Refusal.FIRE_GATE; // a preset has no motion lead
        }
        if (!in.ballStaged) {
            return Refusal.FIRE_GATE;
        }
        return Refusal.NONE;
    }

    private void startFeed(In in, double t) {
        piece = in.headType == null ? BallType.UNKNOWN : in.headType;
        refRadPerS = in.wheelRadPerS;
        dipFrac = piece == BallType.POLLEN ? dipFracPollen : dipFracNectar;
        lowSamples = 0;
        lowLoopS = Double.NaN;
        dipSeen = false;
        softDip = false;
        feedS = t;
        peakRadPerS = 0.0;
        fall = 0.0;
        mean = in.sampledRadPerS;
        startV = in.batteryV;
        counted = false;
        confirmed = false;
        turnDoneS = Double.NaN;
        enter(SuperState.Fire.FEED_ONE, t);
    }

    private void watchDip(In in, double t) {
        double w = in.wheelRadPerS;
        if (dipSeen || Double.isNaN(refRadPerS) || !(refRadPerS > 0.0) || Double.isNaN(w)) {
            return;
        }
        if (w < refRadPerS * (1.0 - dipFrac)) {
            if (lowSamples++ == 0) {
                lowLoopS = in.dtS;
            }
            if (lowSamples >= 2) {
                dipSeen = true;
            }
        } else {
            lowSamples = 0;
        }
        double read = in.sampledRadPerS;
        if (Double.isNaN(mean)) {
            mean = read;
        } else if (!Double.isNaN(read)) {
            mean += (read - mean) * in.dtS / (in.dtS + meanS);
        }
        if (in.wheelTargetRadPerS > 0.0) {
            peakRadPerS = Math.min(peakRadPerS, in.wheelTargetRadPerS); // a wheel that follows a lowered target
        }
        peakRadPerS = Math.max(peakRadPerS, mean); // it may still be recovering from the last ball
        if (t - feedS > noDipS + 1e-9) {
            fall = Math.max(fall, 1.0 - mean / peakRadPerS);
        }
        softDip = false;
        if (!counted && (in.ballStaged || in.s2Fault || !in.s2Read)) {
            double sag = in.batteryV < startV ? sagShare * (1.0 - in.batteryV / startV) : 0.0;
            softDip = fall > softDipFrac + sag;
        }
    }

    private void fire(SuperState s, double t, boolean dip) {
        fired = true;
        confirmed = dip;
        s.ballFired = true;
        s.firedPiece = piece;
        s.firedTimeS = t;
        s.launchCount++;
        s.rumbleFlags |= SuperState.RUMBLE_FIRED;
    }

    private void enter(SuperState.Fire next, double t) {
        state = next;
        sinceS = t;
    }

    public SuperState.Gate gateState() {
        switch (gate.state()) {
            case TURNING:
                return SuperState.Gate.TURNING;
            case FINISH_SLOW:
                return SuperState.Gate.SLOW_FINISH;
            case REVERSE:
                return SuperState.Gate.REVERSE;
            case RETRY:
                return SuperState.Gate.RETRY;
            case FAULT:
                return SuperState.Gate.FAULT;
            default:
                return gate.phaseKnown() ? SuperState.Gate.CLOSED : SuperState.Gate.UNKNOWN_PHASE;
        }
    }

    /** The driver's indexer reverse is the gate's second chance: its fault ends, and the turns count again. */
    public void clearFaultByDriver(SuperState s) {
        gate.clearFault();
        s.gateFault = false;
        dipless = 0;
    }

    /** Halts the turn in progress and closes the feed window. */
    public void abort(double tS) {
        gate.halt();
        enter(SuperState.Fire.ABORT, tS);
    }

    public SuperState.Fire state() {
        return state;
    }

    public boolean fired() {
        return fired;
    }

    /** Both the S2 edge and the wheel dip. */
    public boolean confirmed() {
        return confirmed;
    }

    /** The wheel dipped and S2 saw no edge: the shot was counted by the dip. */
    public boolean dipWithoutEdge() {
        return dipWithoutEdge;
    }

    public Refusal refusal() {
        return refusal;
    }

    /** The indexer feeds the gate while the turn runs. */
    public boolean feeding() {
        return state == SuperState.Fire.FEED_ONE;
    }
}
