package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.shot.DriftLead;

/**
 * One ball per gate turn (ARCHITECTURE.md 10.2; SHOT-PHYSICS.md 12; M5-PLAN.md G8, G21): IDLE, FEED_ONE, RECOVER, DONE,
 * ABORT.
 * <ul>
 *   <li><b>Feeds only on the permit</b>: a shot asked this loop and {@code RobotState.fire.permit} true (the shot step's
 *       gate list for the asked {@code FireMode}: MANUAL presets and the hand shot have their own short lists, so they
 *       work before the moving-shot surfaces exist); never with hold-fire, a gate fault, a ball not staged, or the
 *       shovel out of STOW and GATE (G21).</li>
 *   <li><b>One turn per ball</b>: {@link GateCrank#feed}; the turn finishes on its own clock (a started turn is never
 *       cut, the finger must close).</li>
 *   <li><b>The escapement</b> ({@link Escapement}, its own servo since the approved CAD of 2026-12-20): a shot asked
 *       with a ball staged clamps the pads ({@link #clampWanted}), and the crank starts only once they are clamped; the
 *       pads stay clamped until the gate is shut again, then release so the next ball drops to the gate.</li>
 *   <li><b>Fired</b> = the S2 falling edge during the turn, cross-checked by the wheel dip (from the skeleton's
 *       {@code DipDetector}): speed under {@code (1 - k)} of the pre-feed speed for two samples. A dip with no edge in
 *       a turn is still a shot (counted by the dip, flagged for {@link S2Health}); an edge without a dip is a shot with
 *       {@link #confirmed()} false.</li>
 *   <li><b>Events for the shot step</b> (G8): {@code SuperState.feedWindowOpen} while FEED_ONE runs, and
 *       {@code ballFired}, {@code firedPiece}, {@code firedTimeS}, and {@code launchCount} on the fired loop; the shot step
 *       applies them on the next loop.</li>
 *   <li>RECOVER waits for the gate closed and the piece's recovery time, with a timeout; DONE is the empty robot.</li>
 * </ul>
 * Pure, preallocated.
 */
@PortedFrom("skeleton:logic/shooter/DipDetector.java")
public final class FireMachine {
    /** One loop's inputs (preallocated; {@link Superstructure} fills them). */
    public static final class In {
        public double tS;
        public double dtS;
        public boolean fireAsked;
        /** {@code RobotState.fire.permit}. */
        public boolean permit;
        public boolean holdFire;
        /** The shovel at STOW or GATE (G21). */
        public boolean shovelClear = true;
        public boolean ballStaged;
        /** S2 is faulted: no S2 edge will come, so the gate is never told a ball still sits there (no retry fault). */
        public boolean s2Fault;
        public int held;
        public boolean countKnown;
        public BallType headType = BallType.UNKNOWN;
        public boolean s2Falling;
        /** The main-shaft speed (rad/s) from the windowed speed. */
        public double wheelRadPerS;
        /** The gate is usable: no GATE_FAULT, no S2 fault, devices present. */
        public boolean gateOk = true;
        /** The wheel's target (rad/s); RECOVER waits until the wheel is back inside {@link #recoverBand} of it. */
        public double wheelTargetRadPerS;
        /** The asked shot is a preset (MANUAL RT or the hand shot): it needs the robot still ({@code DriftLead}). */
        public boolean presetShot;
        /** Robot speed (m/s) and yaw rate (rad/s), for the preset shot's still check. */
        public double robotSpeedMps;
        public double yawRateRadPerS;
    }

    // ------------------------------------------------------------------------------------------- tunables (Fire.*)
    /** Dip fraction k for POLLEN and NECTAR [TUNE]. */
    public double dipFracPollen = 0.04;
    public double dipFracNectar = 0.06;
    /** After the turn, the dip may still come this long (s). */
    public double dipLateS = 0.1;
    /** Recovery before the next feed (s): {@code QbTuning.Shooter.*_RECOVERY_SEC}. */
    public double recoverPollenS = 0.05;
    public double recoverNectarS = 0.15;
    /** RECOVER gives up after this (s). */
    public double recoverTimeoutS = 1.0;
    /** ABORT clears after this (s). */
    public double abortS = 0.3;
    /** RECOVER's wheel band: the wheel within this fraction of its target ({@code Fire.RECOVER_BAND}). */
    public double recoverBand = 0.03;

    public final GateCrank gate;
    /** The escapement pads: clamped before the gate opens, released after it shuts. */
    public final Escapement escapement;
    private int[] slots;

    private SuperState.Fire state = SuperState.Fire.IDLE;
    private double sinceS;
    private BallType piece = BallType.UNKNOWN;
    private double refRadPerS = Double.NaN;
    private double dipFrac;
    private int lowSamples;
    private boolean dipSeen;
    private boolean edgeSeen;
    private boolean counted;
    private double turnDoneS = Double.NaN;
    private boolean fired;
    private boolean firedByDipOnly;
    private boolean confirmed;
    private boolean dipWithoutEdge;
    private Refusal refusal = Refusal.NONE;

    /** The bound tunables ({@code QbTuning.Fire} and the recovery waits of {@code QbTuning.Shooter}). */
    private static final String[] NAMES = {
            "Fire.DIP_FRAC", "Fire.DIP_WINDOW_S", "Shooter.POLLEN_RECOVERY_SEC", "Shooter.NECTAR_RECOVERY_SEC",
            "Fire.RECOVER_TIMEOUT_S", "Fire.RECOVER_BAND"};

    public FireMachine(GateCrank gate) {
        this(gate, null);
    }

    public FireMachine(GateCrank gate, Escapement escapement) {
        this.gate = gate != null ? gate : new GateCrank();
        this.escapement = escapement != null ? escapement : new Escapement();
    }

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
        gate.bind(v);
        escapement.bind(v);
    }

    public void fill(TuningView v) {
        gate.fill(v);
        escapement.fill(v);
        if (slots == null || v == null) {
            return;
        }
        dipFracPollen = Superstructure.read(v, slots[0], dipFracPollen);
        dipFracNectar = dipFracPollen;
        dipLateS = Superstructure.read(v, slots[1], dipLateS);
        recoverPollenS = Superstructure.read(v, slots[2], recoverPollenS);
        recoverNectarS = Superstructure.read(v, slots[3], recoverNectarS);
        recoverTimeoutS = Superstructure.read(v, slots[4], recoverTimeoutS);
        recoverBand = Superstructure.read(v, slots[5], recoverBand);
    }

    /** One loop; publishes the events in {@code s}. */
    public void update(In in, SuperState s) {
        fired = false;
        firedByDipOnly = false;
        dipWithoutEdge = false;
        refusal = Refusal.NONE;
        double t = in.tS;
        boolean edge = in.s2Falling && (state == SuperState.Fire.FEED_ONE);

        gate.update(t, in.dtS, edge, in.ballStaged && !in.s2Fault);
        boolean turnDone = gate.takeTurnDone();
        if (gate.faulted()) {
            s.gateFault = true;
        }
        // the escapement clamps before the gate opens (already while the fire gate is still closing, so the clamp adds
        // no wait once it passes) and releases after the gate shuts
        escapement.update(t, clampWanted(in), gate.closed());

        switch (state) {
            case IDLE:
            case DONE:
                if (in.fireAsked) {
                    refusal = why(in);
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
                watchDip(in.wheelRadPerS);
                if (edge && !counted) {
                    edgeSeen = true;
                    counted = true;
                    fire(s, t, dipSeen);
                }
                if (turnDone) {
                    turnDoneS = t;
                }
                if (!Double.isNaN(turnDoneS)) {
                    if (!counted && dipSeen) {
                        // the wheel took a ball, S2 saw nothing: count by the dip, flag S2
                        counted = true;
                        firedByDipOnly = true;
                        dipWithoutEdge = true;
                        fire(s, t, true);
                    }
                    if (counted && !confirmed && dipSeen) {
                        confirmed = true;
                    }
                    if (t - turnDoneS >= dipLateS - 1e-9 || (counted && dipSeen)) {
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
                if (t - sinceS >= abortS - 1e-9 && !gate.faulted()) {
                    enter(SuperState.Fire.IDLE, t);
                } else if (t - sinceS >= abortS - 1e-9 && !in.fireAsked) {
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
        s.gateRateRadPerS = gate.power() != 0.0 ? gate.rateTurnsPerS * gate.power() / Math.max(1e-6, gate.feedPower) * 2.0 * Math.PI : 0.0;
    }

    /**
     * The escapement should clamp: a shot is asked with a ball staged at the gate, and nothing but the fire gate's own
     * permit (or a preset shot's stillness) holds it back. Hold fire, the shovel out, and a gate fault leave the pads open.
     */
    boolean clampWanted(In in) {
        return in.fireAsked && in.ballStaged && !in.holdFire && in.shovelClear && in.gateOk && !gate.faulted();
    }

    /** Why a feed is refused now ({@link Refusal#NONE} when it may start). */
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
            return Refusal.FIRE_GATE; // DriftLead.stillEnough: a preset or hand shot only from a still robot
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
        dipSeen = false;
        edgeSeen = false;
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

    /** The gate crank's state on the {@link SuperState.Gate} axis. */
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

    /** Stops for an end stop or a fault: the turn in progress is halted, the window closed. */
    public void abort(double tS) {
        gate.halt();
        enter(SuperState.Fire.ABORT, tS);
    }

    public SuperState.Fire state() {
        return state;
    }

    /** A ball fired this loop. */
    public boolean fired() {
        return fired;
    }

    /** The fired ball was counted by the dip alone (S2 saw no edge): the index machine removes the head. */
    public boolean firedByDipOnly() {
        return firedByDipOnly;
    }

    /** The shot had both the S2 edge and the wheel dip. */
    public boolean confirmed() {
        return confirmed;
    }

    /** A dip with no S2 edge in a turn ({@link S2Health} input). */
    public boolean dipWithoutEdge() {
        return dipWithoutEdge;
    }

    /** The newest refusal of an asked shot ({@link Refusal#NONE} when it fed or nothing was asked). */
    public Refusal refusal() {
        return refusal;
    }

    /** The indexer feeds the gate while the turn runs. */
    public boolean feeding() {
        return state == SuperState.Fire.FEED_ONE;
    }
}
