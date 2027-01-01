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
 * shows nothing (then S2 is suspect).</li>
 * <li>RECOVER waits for the closed gate, the wheel back in its band, and the minimum time.</li>
 * </ul>
 */
public final class FireMachine {
    public static final class In {
        public double tS;
        public double dtS;
        public boolean fireAsked;
        /** The shot is asked, whether or not the aim is ready this loop. */
        public boolean fireWanted;
        /** In a volley, the fire gate and the aim miss only the wheel, which the last ball slowed. */
        public boolean recovering;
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
        public double wheelRadPerS;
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
    /** The dip may still come this long after the turn (s). */
    public double dipLateS = 0.08;
    /** Minimum recovery before the next feed (s). 0: the measured wheel speed alone decides, so a volley is a burst. */
    public double recoverPollenS = 0.0;
    public double recoverNectarS = 0.0;
    /** RECOVER gives up after this (s). */
    public double recoverTimeoutS = 1.0;
    /**
     * A volley is still open this long after a ball (s): the next one starts while the wheel recovers, since it needs
     * {@link GateCrank}'s turn and the climb to reach the wheels. MEASURE
     */
    public double volleyS = 0.5;
    /** Below this share of its target the wheel is not waited out by the turn. MEASURE */
    public double volleyWheelFloor = 0.90;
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
    private boolean dipSeen;
    private boolean counted;
    private double turnDoneS = Double.NaN;
    private boolean fired;
    private double firedS = Double.NEGATIVE_INFINITY;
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

        // the ball in this turn is still in the count until its S2 edge
        gate.another((in.fireAsked || in.fireWanted) && !in.holdFire && !gate.suspect()
                && (!in.countKnown || in.held > (counted || edge ? 0 : 1)));
        gate.update(t, in.dtS, edge, in.ballStaged && !in.s2Fault);
        boolean turnDone = gate.takeTurnDone();
        if (gate.faulted()) {
            s.gateFault = true;
        }
        // the pads may clamp while the fire gate is still closed, so the clamp adds no wait
        escapement.update(t, clampWanted(in), gate.blocking());

        switch (state) {
            case IDLE:
            case DONE:
                tryFeed(in, t);
                if (state != SuperState.Fire.FEED_ONE) {
                    state = in.countKnown && in.held == 0 ? SuperState.Fire.DONE : SuperState.Fire.IDLE;
                }
                break;
            case FEED_ONE:
                watchDip(in.wheelRadPerS);
                if (edge && !counted) {
                    counted = true;
                    fire(s, t, dipSeen);
                }
                if (turnDone) {
                    turnDoneS = t;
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
                    if (t - turnDoneS >= dipLateS - 1e-9 || counted) {
                        enter(SuperState.Fire.RECOVER, t);
                    }
                }
                if (gate.faulted()) {
                    enter(SuperState.Fire.ABORT, t);
                }
                break;
            case RECOVER:
                // the fire permit is stricter than the recovery band: with it the next ball goes at once
                if (!gate.faulted() && gate.closed() && t - sinceS >= minRecoverS() - 1e-9 && tryFeed(in, t)) {
                    break;
                }
                double need = minRecoverS();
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

    private double minRecoverS() {
        return piece == BallType.POLLEN ? recoverPollenS : recoverNectarS;
    }

    private boolean tryFeed(In in, double t) {
        if (!in.fireAsked) {
            return false;
        }
        refusal = why(in);
        if (refusal != Refusal.NONE || !escapement.clampedWithin(t, gate.fingerClearS())
                || !gate.feed(t, in.headType != BallType.POLLEN)) {
            return false;
        }
        startFeed(in, t);
        return true;
    }

    /** A shot is asked with a ball staged; only the permit or a preset shot's stillness may still be missing. */
    boolean clampWanted(In in) {
        return (in.fireAsked || in.fireWanted) && in.ballStaged && !in.holdFire && in.shovelClear && in.gateOk && !gate.faulted();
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
        if (!in.permit && !(in.recovering && inVolley(in.tS) && in.wheelTargetRadPerS > 0.0
                && in.wheelRadPerS >= volleyWheelFloor * in.wheelTargetRadPerS)) {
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

    /** A ball left within {@link #volleyS}. */
    public boolean inVolley(double tS) {
        return tS - firedS <= volleyS;
    }

    private void startFeed(In in, double t) {
        piece = in.headType == null ? BallType.UNKNOWN : in.headType;
        refRadPerS = in.wheelRadPerS;
        dipFrac = piece == BallType.POLLEN ? dipFracPollen : dipFracNectar;
        lowSamples = 0;
        dipSeen = false;
        counted = false;
        confirmed = false;
        turnDoneS = Double.NaN;
        enter(SuperState.Fire.FEED_ONE, t);
    }

    private void watchDip(double w) {
        if (dipSeen || Double.isNaN(refRadPerS) || !(refRadPerS > 0.0) || Double.isNaN(w)) {
            return;
        }
        if (w < refRadPerS * (1.0 - dipFrac)) {
            lowSamples++;
            if (lowSamples >= 2) {
                dipSeen = true;
            }
        } else {
            lowSamples = 0;
        }
    }

    private void fire(SuperState s, double t, boolean dip) {
        fired = true;
        firedS = t;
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
