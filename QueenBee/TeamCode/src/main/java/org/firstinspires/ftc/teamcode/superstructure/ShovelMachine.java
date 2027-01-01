package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.MatchLock;
import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * The FLOWER shovel (PROVISIONAL [VERIFY SHOVEL-v2]). It takes balls only from a FLOWER column.
 * <ul>
 * <li>STOW: seats on its contact, re-reads the reference there, then holds just short of it (the CAD has no detent).
 * Limp if the contact was never measured, or while STOW_SERVO_POS is the placeholder.</li>
 * <li>TO_GATE, GATE: the mouth closed with balls aboard, at 4 held (G407), or with an opponent NECTAR (G408). Never
 * while docked.</li>
 * <li>A pull: SWEEP_OUT, DOCK, SEAT (reads the INSERT reference), DRAIN (tilts up in steps until the balls stop), HOLD,
 * BACK_OFF, SWEEP_IN. While docked the only move is DRAIN to INSERT.</li>
 * <li>STOP: a move is stopped where it is; no state runs.</li>
 * <li>FAULT: hold and limp, on missing feedback, a timeout, or a servo off its spline or gear.</li>
 * </ul>
 * It decides; {@link Shovel} writes.
 */
public final class ShovelMachine {
    public static final class In {
        public double tS;
        public boolean started;
        /** LT held, or MANUAL by hand. */
        public boolean pullAsked;
        public boolean collectAsked;
        public boolean reverseAsked;
        public int held;
        public boolean ballsAboard;
        public boolean opponentNectarAtMouth;
        public boolean pocketBall;
        public boolean pocketsKnownEmpty;
        public boolean atFlowerTarget;
        public boolean flowerNectarSeen;
        public boolean opponentNectarOnColumn;
        public boolean flowerWindowOpen = true;
        public boolean forcedPark;
        /** Under the forced park: the drain fits before the forced start. */
        public boolean drainFitsBeforePark;
        public boolean disabled;
        /** STOP, a rule stop, or a FATAL: nothing new moves, and nothing is let fall. */
        public boolean stopped;
        /** The clearance guard sent nothing last loop: the bail stands still because it must. */
        public boolean blocked;
        public boolean liftDown;
        public boolean s2Fault;
        /** Distance beyond the docked range (m); NaN when unknown. */
        public double beyondDockM = Double.NaN;
        /** No loose ball in the sweep. */
        public boolean sweepClear;
        /** Contact with the FLOWER. */
        public boolean docked;
        public double lateralOffsetM = Double.NaN;
        public double yawErrRad = Double.NaN;
        public boolean intakeForward;
        /** A ball reached the roller this loop. */
        public boolean ballAtRoller;
        public boolean rollerJam;
        /** An opponent NECTAR seen while docked (G408). */
        public boolean webcamAbort;
    }

    // All start values: VERIFY. The riding set, the standoff, and the sensor tolerance: MEASURE.
    public double stowAlphaRad = Math.toRadians(180.0);
    public double gateAlphaRad = Math.toRadians(29.0);
    public double insertAlphaRad = 0.0;
    public double drainLowRad = Math.toRadians(8.5);
    public double drainRad = Math.toRadians(9.0);
    public double drainHighRad = Math.toRadians(9.2);
    public double drainCapRad = Math.toRadians(9.9);
    public boolean ridingSet = false;
    public double ridingDrainRad = Math.toRadians(11.0);
    public double ridingDrainHighRad = Math.toRadians(11.5);
    public double ridingDrainCapRad = Math.toRadians(12.22);
    public double stageStepRad = Math.toRadians(1.0);
    public double stageWaitS = 0.4;
    /** Each of the two windows compared by {@link Shovel#still}. */
    public double seatStillS = 0.2;
    /** Between the windows' means: twice the spread at 10 mV and 20 ms loops. A move over 5 deg/s is not still. */
    public double seatStillBandRad = Math.toRadians(1.0);
    public double seatTimeoutS = 1.0;
    public double dockLateralTolM = 0.050;
    public double dockYawTolRad = Math.toRadians(2.0);
    public double deployStandoffM = 0.20;
    public double frontSensorTolM = 0.02;
    public double moveTimeoutS = 1.0;
    public double arriveBandRad = Math.toRadians(2.0);
    /**
     * A rest at STOW or GATE ends at the first reading this far off, five times the noise at 10 mV. Thrown from rest at
     * the slip hub's torque (35000 deg/s2, then the servo's 800 deg/s alpha) the bail is here in 20 ms, so a 20 ms loop
     * sees it within 40 ms, or 60 if noise hides it once. In the CAD no swing meets the turret (48 mm at the nearest)
     * or the lift. The first thing below GATE is a ball in a front pocket at alpha 9.1, 37 ms away. VERIFY
     */
    public double poseLeaveRad = Math.toRadians(7.0);
    /** Or when the average is this far off: a small push. GATE still closes the mouth down to alpha 25.5. */
    public double poseMeanLeaveRad = Math.toRadians(3.5);
    public double fbFaultBandRad = Math.toRadians(5.0);
    public boolean benchPassed;
    /** The whole pull, DOCK to SWEEP_IN (s). */
    public double flowerTimeoutS = 8.0;
    public boolean pullEnabled = true;
    /** A field so that tests can set it. */
    public boolean matchLock = MatchLock.MATCH_LOCK;

    /** The staged drain's ceiling. */
    public static final double STAGE_MAX_RAD = Math.toRadians(13.0);

    private static final String[] NAMES = {
            "Shovel.GATE_ALPHA_DEG", "Shovel.DRAIN_DEG", "Shovel.PULL_BENCH_PASSED"};

    public final Shovel shovel;
    private final Tunables tunables = new Tunables(NAMES);
    private SuperState.Shovel state = SuperState.Shovel.STOW;
    private double sinceS;
    private double pullStartS;
    private boolean stowSeated;
    private double drainAlphaRad;
    private double stageSinceS;
    private boolean stackStarted;
    private Refusal refusal = Refusal.NONE;
    private boolean faultLatched;
    private boolean wantsDock;
    private boolean wantsBackOff;
    private ShovelPose pose = ShovelPose.STOW;
    private boolean feedbackLess;
    private boolean wasStopped;

    public ShovelMachine(Shovel shovel) {
        this.shovel = shovel;
    }

    public void fill(TuningView v) {
        shovel.fill(v);
        if (tunables.use(v)) {
            gateAlphaRad = Math.toRadians(tunables.get(0, Math.toDegrees(gateAlphaRad)));
            drainRad = Math.toRadians(tunables.get(1, Math.toDegrees(drainRad)));
            benchPassed = tunables.getBoolean(2, benchPassed);
        }
    }

    public void reset(double tS) {
        go(SuperState.Shovel.STOW, tS);
        stowSeated = false;
        wasStopped = false;
        faultLatched = false;
        refusal = Refusal.NONE;
        shovel.none();
    }

    public double storedDrainRad() {
        double d = ridingSet ? ridingDrainRad : drainRad;
        double hi = ridingSet ? ridingDrainHighRad : drainHighRad;
        return Math.max(drainLowRad, Math.min(hi, d));
    }

    /** The first ceiling of the staged drain. */
    public double drainCap() {
        return ridingSet ? ridingDrainCapRad : drainCapRad;
    }

    /** The cap first, then one step at a time, never past the ceiling. */
    public double nextStage(double alpha) {
        double cap = drainCap();
        double next = alpha < cap - 1e-9 ? Math.min(cap, alpha + stageStepRad) : alpha + stageStepRad;
        return Math.min(STAGE_MAX_RAD, next);
    }

    /** Far enough from the FLOWER to swing. */
    public boolean standoffOk(In in) {
        return !Double.isNaN(in.beyondDockM) && in.beyondDockM >= deployStandoffM + frontSensorTolM;
    }

    /** Lateral and yaw within tolerance. */
    public boolean dockAligned(In in) {
        return !Double.isNaN(in.lateralOffsetM) && !Double.isNaN(in.yawErrRad)
                && Math.abs(in.lateralOffsetM) <= dockLateralTolM
                && Math.abs(in.yawErrRad) <= dockYawTolRad;
    }

    /** The pull's rule checks and interlocks; NONE when a pull may start. */
    public Refusal pullRefusal(In in) {
        if (in.disabled) {
            return Refusal.PIT_DISABLED;
        }
        if (faultLatched) {
            return Refusal.SHOVEL_FAULT;
        }
        if (!pullEnabled) {
            return Refusal.FLOWER_PULL_OFF;
        }
        if (matchLock && !benchPassed) {
            return Refusal.FLOWER_BENCH_NOT_PASSED;
        }
        if (in.forcedPark) {
            return Refusal.SHOVEL_FORCED_PARK;
        }
        if (!in.atFlowerTarget) {
            return Refusal.FLOWER_NOT_TARGET;
        }
        if (in.held != 0) {
            return Refusal.FLOWER_NOT_EMPTY;
        }
        if (in.flowerNectarSeen) {
            return Refusal.FLOWER_NECTAR_SEEN;
        }
        if (in.opponentNectarOnColumn) {
            return Refusal.FLOWER_OPPONENT_NECTAR;
        }
        if (!in.flowerWindowOpen) {
            return Refusal.FLOWER_LAST_60S;
        }
        if (in.s2Fault) {
            return Refusal.S2_FAULT;
        }
        if (!in.liftDown) {
            return Refusal.LIFT_NOT_DOWN;
        }
        if (!shovel.feedbackOk()) {
            return Refusal.SHOVEL_FAULT;
        }
        if (!standoffOk(in) || !in.sweepClear) {
            return Refusal.SHOVEL_DEPLOY_STANDOFF;
        }
        if (in.pocketBall) {
            return Refusal.SHOVEL_POCKET;
        }
        return Refusal.NONE;
    }

    public void update(In in) {
        refusal = Refusal.NONE;
        wantsDock = false;
        wantsBackOff = false;
        feedbackLess = !shovel.feedbackOk();
        if (in.disabled || !shovel.stowMeasured()) {
            // the pit switch, or STOW_SERVO_POS never measured (find it with Kinetic's Device Tester first)
            shovel.limp();
            go(SuperState.Shovel.STOW, in.tS);
            stowSeated = false;
            pose = ShovelPose.STOW;
            refusal = !in.pullAsked ? Refusal.NONE : in.disabled ? Refusal.PIT_DISABLED : Refusal.SHOVEL_FAULT;
            return;
        }
        if (!in.started) {
            // INIT: no motion, and the move's time starts at START
            shovel.none();
            go(state, in.tS);
            classify();
            return;
        }
        if (in.stopped) {
            // once: a move is stopped where it is; GATE, DRAIN, and a seated STOW keep their command
            boolean settled = state == SuperState.Shovel.GATE || state == SuperState.Shovel.DRAIN
                    || (state == SuperState.Shovel.STOW && stowSeated);
            if (!wasStopped && !settled) {
                shovel.freeze();
            }
            wasStopped = true;
            classify();
            return;
        }
        if (wasStopped) {
            // released: the same state, its timers started again
            wasStopped = false;
            go(state, in.tS);
            stageSinceS = Double.NaN;
        }
        if (in.blocked && !docked()) {
            // no stall and no timeout counts against a move that was never sent
            go(state, in.tS);
        }
        if (feedbackLess && (docked() || state == SuperState.Shovel.SWEEP_OUT)) {
            // the feedback went missing out of STOW and GATE
            fault(in.tS);
        }
        switch (state) {
            case STOW:
                stow(in);
                break;
            case TO_GATE:
                moveTo(in, gateAlphaRad, SuperState.Shovel.GATE);
                break;
            case GATE:
                shovel.commandAlphaRad(gateAlphaRad);
                if (wantStow(in)) {
                    go(SuperState.Shovel.STOW, in.tS);
                    stowSeated = false;
                } else if (in.pullAsked) {
                    tryPull(in);
                }
                break;
            case SWEEP_OUT:
                if (abortSweep(in)) {
                    break;
                }
                moveTo(in, insertAlphaRad, SuperState.Shovel.DOCK);
                break;
            case DOCK:
                shovel.commandAlphaRad(insertAlphaRad);
                wantsDock = true;
                if (holdAsked(in)) {
                    go(SuperState.Shovel.HOLD, in.tS);
                } else if (in.docked) {
                    if (dockAligned(in)) {
                        if (in.pocketsKnownEmpty && !in.pocketBall) {
                            go(SuperState.Shovel.SEAT, in.tS);
                        } else {
                            refusal = Refusal.SHOVEL_POCKET;
                        }
                    } else {
                        refusal = Refusal.SHOVEL_DOCK_GATE;
                    }
                } else if (in.tS - pullStartS >= flowerTimeoutS - 1e-9) {
                    refusal = Refusal.DOCK_TIMEOUT;
                    go(SuperState.Shovel.HOLD, in.tS);
                }
                break;
            case SEAT:
                seat(in);
                break;
            case DRAIN:
                drain(in);
                break;
            case HOLD:
                hold(in);
                break;
            case BACK_OFF:
                shovel.commandAlphaRad(insertAlphaRad);
                wantsBackOff = true;
                if (standoffOk(in) && !in.docked) {
                    go(SuperState.Shovel.SWEEP_IN, in.tS);
                } else if (in.tS - sinceS >= flowerTimeoutS - 1e-9) {
                    refusal = Refusal.WAIT_TIMEOUT;
                    fault(in.tS);
                }
                break;
            case FAULT:
                shovel.limp();
                break;
            case SWEEP_IN:
                sweepBack(in);
                break;
            default:
                shovel.none();
                break;
        }
        classify();
    }

    private void sweepBack(In in) {
        if (in.held > 0 || in.ballsAboard || in.pocketBall) {
            moveTo(in, gateAlphaRad, SuperState.Shovel.GATE);
            return;
        }
        moveTo(in, stowAlphaRad, SuperState.Shovel.STOW);
        if (state == SuperState.Shovel.STOW) {
            stowSeated = false;
        }
    }

    private void stow(In in) {
        if (needGate(in)) {
            go(SuperState.Shovel.TO_GATE, in.tS);
            moveTo(in, gateAlphaRad, SuperState.Shovel.GATE);
            return;
        }
        if (in.pullAsked && stowSeated) {
            tryPull(in);
            if (state != SuperState.Shovel.STOW) {
                return;
            }
        }
        if (stowSeated) {
            shovel.holdStow();
            return;
        }
        shovel.commandAlphaRad(stowAlphaRad);
        if (feedbackLess) {
            if (in.tS - sinceS >= moveTimeoutS - 1e-9) {
                stowSeated = true;
                shovel.holdStow();
            }
            return;
        }
        if (still(in.tS)) {
            double a = shovel.restAlphaRad();
            if (Math.abs(a - stowAlphaRad) > fbFaultBandRad) {
                fault(in.tS); // the servo moved on its spline or gear
                return;
            }
            shovel.referenceStowHere();
            stowSeated = true;
            shovel.holdStow();
        } else if (in.tS - sinceS >= moveTimeoutS + seatTimeoutS - 1e-9) {
            fault(in.tS);
        }
    }

    private boolean needGate(In in) {
        return (in.held >= 4 || in.opponentNectarAtMouth || in.ballsAboard || in.pocketBall)
                && !in.collectAsked && !in.reverseAsked;
    }

    private boolean wantStow(In in) {
        return (in.collectAsked && in.held < 4 && !in.opponentNectarAtMouth) || in.reverseAsked
                || (!in.ballsAboard && in.held == 0 && !in.pocketBall && !in.opponentNectarAtMouth);
    }

    private void moveTo(In in, double alpha, SuperState.Shovel done) {
        shovel.commandAlphaRad(alpha);
        if (arrived(alpha, in.tS)) {
            go(done, in.tS);
        } else if (in.tS - sinceS >= moveTimeoutS - 1e-9 && !feedbackLess) {
            fault(in.tS);
        }
    }

    private void tryPull(In in) {
        Refusal r = pullRefusal(in);
        if (r != Refusal.NONE) {
            refusal = r;
            return;
        }
        pullStartS = in.tS;
        stackStarted = false;
        shovel.forgetInsertReference();
        go(SuperState.Shovel.SWEEP_OUT, in.tS);
        shovel.commandAlphaRad(insertAlphaRad);
    }

    private boolean abortSweep(In in) {
        if (!in.pullAsked || in.forcedPark || in.webcamAbort || !in.liftDown) {
            // before SEAT a cancelled pull goes back the way it came
            go(SuperState.Shovel.SWEEP_IN, in.tS);
            if (in.forcedPark) {
                refusal = Refusal.SHOVEL_FORCED_PARK;
            }
            return true;
        }
        return false;
    }

    private boolean holdAsked(In in) {
        return !in.pullAsked || in.held >= 4 || in.webcamAbort || in.rollerJam
                || (in.forcedPark && !in.drainFitsBeforePark);
    }

    private void seat(In in) {
        shovel.commandAlphaRad(insertAlphaRad);
        if (holdAsked(in)) {
            go(SuperState.Shovel.HOLD, in.tS);
            return;
        }
        if (still(in.tS)) {
            double a = shovel.restAlphaRad();
            if (Math.abs(a - insertAlphaRad) > fbFaultBandRad || !shovel.referenceInsert()) {
                fault(in.tS);
                return;
            }
            shovel.limp();
            drainAlphaRad = storedDrainRad();
            go(SuperState.Shovel.DRAIN, in.tS);
            stageSinceS = Double.NaN;
        } else if (in.tS - sinceS >= seatTimeoutS - 1e-9) {
            refusal = Refusal.WAIT_TIMEOUT;
            fault(in.tS);
        }
    }

    private void drain(In in) {
        if (holdAsked(in)) {
            go(SuperState.Shovel.HOLD, in.tS);
            hold(in);
            return;
        }
        if (!in.pocketsKnownEmpty || in.pocketBall) {
            refusal = Refusal.SHOVEL_POCKET;
            go(SuperState.Shovel.HOLD, in.tS);
            hold(in);
            return;
        }
        if (!in.intakeForward) {
            // the roller first: wait limp at INSERT
            refusal = Refusal.SHOVEL_ROLLER_OFF;
            shovel.limp();
            if (in.tS - sinceS >= flowerTimeoutS - 1e-9) {
                go(SuperState.Shovel.HOLD, in.tS);
            }
            return;
        }
        if (Double.isNaN(stageSinceS)) {
            stageSinceS = in.tS;
        }
        if (in.ballAtRoller) {
            stackStarted = true;
            stageSinceS = in.tS;
        } else if (in.tS - stageSinceS >= stageWaitS - 1e-9) {
            if (stackStarted || drainAlphaRad >= STAGE_MAX_RAD - 1e-9) {
                // the stack ran out, or the ceiling gave nothing
                go(SuperState.Shovel.HOLD, in.tS);
                hold(in);
                return;
            }
            drainAlphaRad = nextStage(drainAlphaRad);
            stageSinceS = in.tS;
        }
        shovel.commandDrainRad(drainAlphaRad);
        if (in.tS - pullStartS >= flowerTimeoutS - 1e-9) {
            refusal = Refusal.WAIT_TIMEOUT;
            go(SuperState.Shovel.HOLD, in.tS);
        }
    }

    private void hold(In in) {
        shovel.commandAlphaRad(insertAlphaRad);
        if (arrived(insertAlphaRad, in.tS) || in.tS - sinceS >= moveTimeoutS - 1e-9) {
            go(SuperState.Shovel.BACK_OFF, in.tS);
        }
    }

    private boolean arrived(double alpha, double tS) {
        if (feedbackLess) {
            return tS - sinceS >= moveTimeoutS - 1e-9;
        }
        return Math.abs(shovel.alphaRad() - alpha) <= arriveBandRad;
    }

    private boolean still(double tS) {
        return shovel.still(tS, seatStillS, Math.toDegrees(seatStillBandRad));
    }

    private void fault(double tS) {
        faultLatched = true;
        go(SuperState.Shovel.FAULT, tS);
        shovel.limp();
    }

    private void go(SuperState.Shovel s, double tS) {
        state = s;
        sinceS = tS;
        shovel.restartStill();
    }

    /**
     * The measured pose; SWEEP whenever it is not known to be at a pose. STOW and GATE are entered by the average and
     * then held through the noise, so entering is slower than leaving.
     */
    private void classify() {
        if (state == SuperState.Shovel.FAULT) {
            pose = ShovelPose.SWEEP;
            return;
        }
        if (feedbackLess) {
            switch (state) {
                case STOW:
                    pose = ShovelPose.STOW;
                    break;
                case GATE:
                case TO_GATE:
                    pose = ShovelPose.GATE;
                    break;
                default:
                    pose = ShovelPose.SWEEP;
                    break;
            }
            return;
        }
        double a = shovel.alphaRad();
        double mean = shovel.meanAlphaRad();
        // the seated bail is held this far short of STOW, give or take the seat's error
        double stowExtra = Math.toRadians(Shovel.STOW_HOLD_SHORT_DEG * shovel.shaftPerServo);
        if (at(ShovelPose.STOW, a - stowAlphaRad, mean - stowAlphaRad, stowExtra)) {
            pose = ShovelPose.STOW;
        } else if (at(ShovelPose.GATE, a - gateAlphaRad, mean - gateAlphaRad, 0.0)) {
            pose = ShovelPose.GATE;
        } else if (Math.abs(a - insertAlphaRad) <= arriveBandRad) {
            pose = ShovelPose.INSERT;
        } else if (state == SuperState.Shovel.DRAIN && a > insertAlphaRad && a <= STAGE_MAX_RAD + arriveBandRad) {
            pose = ShovelPose.DRAIN;
        } else if (stowAlphaRad > gateAlphaRad && a > gateAlphaRad - (pose == ShovelPose.GATE ? poseLeaveRad : 0.0)
                && !(mean <= gateAlphaRad) && a < stowAlphaRad + poseLeaveRad + 2.0 * stowExtra
                && (state == SuperState.Shovel.STOW || state == SuperState.Shovel.TO_GATE
                || state == SuperState.Shovel.GATE)) {
            // the arc above the front face
            pose = ShovelPose.GATE;
        } else {
            pose = ShovelPose.SWEEP;
        }
    }

    /** From the offsets of one reading and of the average; {@code extra} widens the bands for leaving. */
    private boolean at(ShovelPose p, double offRad, double meanOffRad, double extra) {
        // a commanded move leaves at the first sign; only a rest is held through the noise
        if (Math.abs(offRad) > (targetPose() == p ? poseLeaveRad + 2.0 * extra : arriveBandRad)) {
            return false;
        }
        return pose == p ? !(Math.abs(meanOffRad) > poseMeanLeaveRad + extra) : Math.abs(meanOffRad) <= arriveBandRad;
    }

    public SuperState.Shovel state() {
        return state;
    }

    public ShovelPose targetPose() {
        switch (state) {
            case STOW:
                return ShovelPose.STOW;
            case TO_GATE:
            case GATE:
                return ShovelPose.GATE;
            case DRAIN:
                return ShovelPose.DRAIN;
            case SWEEP_OUT:
            case DOCK:
            case SEAT:
            case HOLD:
            case BACK_OFF:
                return ShovelPose.INSERT;
            default:
                return ShovelPose.SWEEP;
        }
    }

    public ShovelPose pose() {
        return pose;
    }

    /** DOCK, SEAT, DRAIN, HOLD, or BACK_OFF. */
    public boolean docked() {
        return state == SuperState.Shovel.DOCK || state == SuperState.Shovel.SEAT || state == SuperState.Shovel.DRAIN
                || state == SuperState.Shovel.HOLD || state == SuperState.Shovel.BACK_OFF;
    }

    /** Feeds, the lift, and the re-home may run. */
    public boolean clearForShots() {
        return !docked() && (pose == ShovelPose.STOW || pose == ShovelPose.GATE)
                && state != SuperState.Shovel.SWEEP_OUT && state != SuperState.Shovel.SWEEP_IN
                && state != SuperState.Shovel.FAULT;
    }

    public Refusal refusal() {
        return refusal;
    }

    public boolean faulted() {
        return faultLatched;
    }

    /** The drive should dock on the FLOWER. */
    public boolean wantsDock() {
        return wantsDock;
    }

    /** The drive should back off to the deploy standoff. */
    public boolean wantsBackOff() {
        return wantsBackOff;
    }

    public double drainAlphaRad() {
        return drainAlphaRad;
    }

    public boolean stowSeated() {
        return stowSeated;
    }
}
