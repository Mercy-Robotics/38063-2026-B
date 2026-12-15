package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.MatchLock;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * The FLOWER shovel v2 sub-machine (M5-PLAN.md 5; SHOVEL-SPEC-v2 8 and 16, PROVISIONAL: every number
 * [VERIFY SHOVEL-v2], read from {@code QbTuning.Shovel} through the tuning view). FLOWER only: it never takes a ball
 * from anywhere but a FLOWER column, and no state, name, or request uses it any other way.
 * <ul>
 *   <li><b>STOW</b> (alpha {@code STOW_ALPHA_DEG}): the default with 0 balls; commands the STOW contact, waits for the
 *       feedback to be still for {@code SEAT_STILL_S}, re-reads the STOW reference, then goes limp (PWM off).</li>
 *   <li><b>TO_GATE, GATE</b> (alpha {@code GATE_ALPHA_DEG}): the mouth closed: 4 held (G407), an opponent NECTAR at
 *       the mouth (G408), driving with balls aboard, a ball in a corner pocket. Never while docked.</li>
 *   <li><b>DEPLOY</b>: SWEEP_OUT (to INSERT, over the front face), DOCK (wait for contact and the dock gates), SEAT
 *       (INSERT under the seat power until still, read the INSERT reference, limp), DRAIN (the staged drain from the
 *       reference: the stored DRAIN alpha, then {@code DRAIN_STAGE_STEP_DEG} more each {@code DRAIN_STAGE_WAIT_S}
 *       with no ball at the roller, to the cap first, then to {@code DRAIN_STAGE_MAX_RAD}), HOLD (U1: LT released, 4
 *       held, a webcam abort, the forced park; no bail move but DRAIN to INSERT), BACK_OFF (the drive backs to the
 *       deploy standoff), SWEEP_IN (to GATE with balls aboard, STOW when empty).</li>
 *   <li><b>FAULT</b>: hold and limp; feedback missing or outside its band, a seat or move timeout, a slipped hub seen at
 *       the next reference.</li>
 *   <li><b>TUNE</b>: only from {@code ShovelTuningProgram}, never in a match OpMode.</li>
 * </ul>
 * The pull's rule checks (M5-PLAN.md 5.2) and the shovel interlock rows (5.3) refuse with their named
 * {@link Refusal}; {@code PULL_BENCH_PASSED} is required under {@link MatchLock#MATCH_LOCK} (G35). Every wait has a
 * timeout. Pure, allocation-free; it decides, {@link Shovel} writes.
 */
public final class ShovelMachine {
    /** Inputs, filled by the superstructure each loop. */
    public static final class In {
        public double tS;
        public boolean started;
        /** A FLOWER pull asked this loop (LT held, or MANUAL by hand). */
        public boolean pullAsked;
        public boolean collectAsked;
        /** A reverse hold (A or X): the mouth to STOW when not docked. */
        public boolean reverseAsked;
        public int held;
        /** Balls aboard that are not yet released (GATE while driving). */
        public boolean ballsAboard;
        public boolean opponentNectarAtMouth;
        public boolean pocketBall;
        public boolean pocketsKnownEmpty;
        public boolean atFlowerTarget;
        public boolean flowerNectarSeen;
        public boolean opponentNectarOnColumn;
        /** Not in the last 60 s plus the margin (QA-05 open). */
        public boolean flowerWindowOpen = true;
        public boolean forcedPark;
        /** Under the forced park: the drain fits before the forced start. */
        public boolean drainFitsBeforePark;
        public boolean disabled;
        public boolean liftDown;
        public boolean s2Fault;
        /** Distance beyond the docked range (m) from the front sensor, NaN when unknown. */
        public double beyondDockM = Double.NaN;
        /** No loose ball in the sweep (the webcam, or the LT hold in TeleOp, G17). */
        public boolean sweepClear;
        /** The drive reports contact with the FLOWER (DockController). */
        public boolean docked;
        public double lateralOffsetM = Double.NaN;
        public double yawErrRad = Double.NaN;
        /** The intake roller runs forward. */
        public boolean intakeForward;
        /** A ball reached the roller this loop (S1 or the intake current). */
        public boolean ballAtRoller;
        public boolean rollerJam;
        /** The webcam abort (G408 NECTAR seen while docked). */
        public boolean webcamAbort;
    }

    // ------------------------------------------------------------------------------------------- tunables
    // Start values (SHOVEL-SPEC-v2 16 [VERIFY SHOVEL-v2]); every one is read from QbTuning.Shovel through the view
    // (degrees there, radians here: the superstructure is SI). ShovelV2ValuesTest checks they match QbTuning.
    public double stowAlphaRad = Math.toRadians(180.0);
    public double gateAlphaRad = Math.toRadians(29.0);
    public double insertAlphaRad = 0.0;
    public double drainLowRad = Math.toRadians(8.5);
    public double drainRad = Math.toRadians(9.0);
    public double drainHighRad = Math.toRadians(9.3);
    public double drainCapRad = Math.toRadians(10.0);
    public boolean ridingSet;
    public double ridingDrainRad = Math.toRadians(9.0);
    public double ridingDrainHighRad = Math.toRadians(9.3);
    public double ridingDrainCapRad = Math.toRadians(10.0);
    public double stageStepRad = Math.toRadians(1.0);
    public double stageWaitS = 0.4;
    public double seatStillS = 0.15;
    public double seatStillBandRad = Math.toRadians(0.3);
    public double seatTimeoutS = 1.0;
    public double dockLateralTolM = 0.050;
    public double dockYawTolRad = Math.toRadians(2.0);
    public double deployStandoffM = 0.20;
    public double frontSensorTolM = 0.02;
    public double moveTimeoutS = 1.0;
    public double arriveBandRad = Math.toRadians(2.0);
    public double fbFaultBandRad = Math.toRadians(5.0);
    public boolean benchPassed;
    /** The whole pull, DOCK to SWEEP_IN, times out after this ({@code Super.FLOWER_TIMEOUT_S}). */
    public double flowerTimeoutS = 8.0;
    /** {@code FLOWER_PULL_ENABLED} (the rule flag, default on; a CORE handoff names the tunable). */
    public boolean pullEnabled = true;
    /** The match-build switch (G35); a field so tests can set it. */
    public boolean matchLock = MatchLock.MATCH_LOCK;

    /** The staged drain's ceiling, a code constant (spec 8.3 step 5; {@code QbTuning.Shovel.DRAIN_STAGE_MAX_DEG}, 13 deg; ShovelV2ValuesTest checks it). */
    public static final double STAGE_MAX_RAD = Math.toRadians(13.0);

    /** {@code SuperState.Shovel}'s return sweep ({@code SWEEP_IN} is a reviewed SI-rule exception, {@code ArchitectureTest}). */
    static final SuperState.Shovel RETURN_SWEEP = SuperState.Shovel.SWEEP_IN;

    private static final String[] NAMES = {
            "Shovel.STOW_ALPHA_DEG", "Shovel.GATE_ALPHA_DEG", "Shovel.INSERT_ALPHA_DEG", "Shovel.DRAIN_LOW_DEG",
            "Shovel.DRAIN_DEG", "Shovel.DRAIN_HIGH_DEG", "Shovel.DRAIN_CAP_DEG", "Shovel.RIDING_BRACKET_SET",
            "Shovel.RIDING_DRAIN_DEG", "Shovel.RIDING_DRAIN_HIGH_DEG", "Shovel.RIDING_DRAIN_CAP_DEG",
            "Shovel.DRAIN_STAGE_STEP_DEG", "Shovel.DRAIN_STAGE_WAIT_S", "Shovel.SEAT_STILL_S",
            "Shovel.SEAT_STILL_BAND_DEG", "Shovel.SEAT_TIMEOUT_S", "Shovel.DOCK_LATERAL_TOL_M",
            "Shovel.DOCK_YAW_TOL_DEG", "Shovel.DEPLOY_STANDOFF_M", "Shovel.FRONT_SENSOR_TOL_M",
            "Shovel.MOVE_TIMEOUT_S", "Shovel.ARRIVE_BAND_DEG", "Shovel.FB_FAULT_BAND_DEG", "Shovel.PULL_BENCH_PASSED",
            "Super.FLOWER_TIMEOUT_S", "Shovel.FLOWER_PULL_ENABLED"};

    public final Shovel shovel;
    private int[] slots;
    private SuperState.Shovel state = SuperState.Shovel.STOW;
    private double sinceS;
    private double pullStartS;
    private boolean stowSeated;
    private double stillSinceS = Double.NaN;
    private double stillRefRad = Double.NaN;
    private double drainAlphaRad;
    private double stageSinceS;
    private boolean stackStarted;
    private double stackStartAlphaRad = Double.NaN;
    private boolean drainCommandedInsert;
    private Refusal refusal = Refusal.NONE;
    private boolean faultLatched;
    private boolean wantsDock;
    private boolean wantsBackOff;
    private ShovelPose pose = ShovelPose.STOW;
    private boolean feedbackLess;

    public ShovelMachine(Shovel shovel) {
        this.shovel = shovel;
    }

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
        shovel.bind(v);
    }

    public void fill(TuningView v) {
        shovel.fill(v);
        if (slots == null || v == null) {
            return;
        }
        stowAlphaRad = rad(v, 0, stowAlphaRad);
        gateAlphaRad = rad(v, 1, gateAlphaRad);
        insertAlphaRad = rad(v, 2, insertAlphaRad);
        drainLowRad = rad(v, 3, drainLowRad);
        drainRad = rad(v, 4, drainRad);
        drainHighRad = rad(v, 5, drainHighRad);
        drainCapRad = rad(v, 6, drainCapRad);
        ridingSet = Superstructure.readBool(v, slots[7], ridingSet);
        ridingDrainRad = rad(v, 8, ridingDrainRad);
        ridingDrainHighRad = rad(v, 9, ridingDrainHighRad);
        ridingDrainCapRad = rad(v, 10, ridingDrainCapRad);
        stageStepRad = rad(v, 11, stageStepRad);
        stageWaitS = Superstructure.read(v, slots[12], stageWaitS);
        seatStillS = Superstructure.read(v, slots[13], seatStillS);
        seatStillBandRad = rad(v, 14, seatStillBandRad);
        seatTimeoutS = Superstructure.read(v, slots[15], seatTimeoutS);
        dockLateralTolM = Superstructure.read(v, slots[16], dockLateralTolM);
        dockYawTolRad = rad(v, 17, dockYawTolRad);
        deployStandoffM = Superstructure.read(v, slots[18], deployStandoffM);
        frontSensorTolM = Superstructure.read(v, slots[19], frontSensorTolM);
        moveTimeoutS = Superstructure.read(v, slots[20], moveTimeoutS);
        arriveBandRad = rad(v, 21, arriveBandRad);
        fbFaultBandRad = rad(v, 22, fbFaultBandRad);
        benchPassed = Superstructure.readBool(v, slots[23], benchPassed);
        flowerTimeoutS = Superstructure.read(v, slots[24], flowerTimeoutS);
        pullEnabled = Superstructure.readBool(v, slots[25], pullEnabled);
    }

    /** A degree tunable read as radians (an unbound slot keeps the start value). */
    private double rad(TuningView v, int i, double startRad) {
        return Math.toRadians(Superstructure.read(v, slots[i], Math.toDegrees(startRad)));
    }

    /** A new OpMode: STOW, not seated, no fault. */
    public void reset(double tS) {
        go(SuperState.Shovel.STOW, tS);
        stowSeated = false;
        faultLatched = false;
        refusal = Refusal.NONE;
        shovel.none();
    }

    /** The stored DRAIN alpha, clamped to the active set's low and high setpoints. */
    public double storedDrainRad() {
        double d = ridingSet ? ridingDrainRad : drainRad;
        double hi = ridingSet ? ridingDrainHighRad : drainHighRad;
        return Math.max(drainLowRad, Math.min(hi, d));
    }

    /** The active set's DRAIN cap (the first ceiling of the staged drain). */
    public double drainCap() {
        return ridingSet ? ridingDrainCapRad : drainCapRad;
    }

    /** The next staged-drain angle from {@code alpha}: the cap first, then one step, never past the ceiling. */
    public double nextStage(double alpha) {
        double cap = drainCap();
        double next = alpha < cap - 1e-9 ? Math.min(cap, alpha + stageStepRad) : alpha + stageStepRad;
        return Math.min(STAGE_MAX_RAD, next);
    }

    /** The deploy standoff gate (spec 16: the standoff plus the front sensor's tolerance). */
    public boolean standoffOk(In in) {
        return !Double.isNaN(in.beyondDockM) && in.beyondDockM >= deployStandoffM + frontSensorTolM;
    }

    /** The dock gate (spec F8): lateral and yaw within their tolerances. */
    public boolean dockAligned(In in) {
        return !Double.isNaN(in.lateralOffsetM) && !Double.isNaN(in.yawErrRad)
                && Math.abs(in.lateralOffsetM) <= dockLateralTolM
                && Math.abs(in.yawErrRad) <= dockYawTolRad;
    }

    /** The pull's rule checks (5.2) and the deploy interlocks (5.3), named; NONE when a pull may start. */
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
        if (in.disabled) {
            // the pit switch: limp at STOW, every pull refused
            shovel.limp();
            state = SuperState.Shovel.STOW;
            pose = ShovelPose.STOW;
            refusal = in.pullAsked ? Refusal.PIT_DISABLED : Refusal.NONE;
            return;
        }
        if (!in.started) {
            // INIT: no motion
            shovel.none();
            classify();
            return;
        }
        if (feedbackLess && (docked() || state == SuperState.Shovel.SWEEP_OUT)) {
            // the feedback went missing out of STOW and GATE: hold, limp, FAULT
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
                shovel.commandAlphaRad(insertAlphaRad);
                if (arrived(insertAlphaRad, in.tS)) {
                    go(SuperState.Shovel.DOCK, in.tS);
                } else if (in.tS - sinceS >= moveTimeoutS - 1e-9 && !feedbackLess) {
                    fault(in.tS);
                }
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
                            stillSinceS = Double.NaN;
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
                // the only docked move is DRAIN to INSERT: the bail holds INSERT while the drive backs off
                shovel.commandAlphaRad(insertAlphaRad);
                wantsBackOff = true;
                if (standoffOk(in) && !in.docked) {
                    go(RETURN_SWEEP, in.tS);
                } else if (in.tS - sinceS >= flowerTimeoutS - 1e-9) {
                    refusal = Refusal.WAIT_TIMEOUT;
                    fault(in.tS);
                }
                break;
            case FAULT:
                shovel.limp();
                break;
            case TUNE:
                // only the tuning program drives TUNE; in a match it is never entered
                shovel.none();
                break;
            default:
                if (state == RETURN_SWEEP) {
                    sweepBack(in);
                } else {
                    shovel.none();
                }
                break;
        }
        classify();
    }

    /** SWEEP_IN: back to GATE with balls aboard (or a pocket ball), else STOW. */
    private void sweepBack(In in) {
        double back = in.held > 0 || in.ballsAboard || in.pocketBall ? gateAlphaRad : stowAlphaRad;
        shovel.commandAlphaRad(back);
        if (arrived(back, in.tS)) {
            if (back == gateAlphaRad) {
                go(SuperState.Shovel.GATE, in.tS);
            } else {
                go(SuperState.Shovel.STOW, in.tS);
                stowSeated = false;
            }
        } else if (in.tS - sinceS >= moveTimeoutS - 1e-9 && !feedbackLess) {
            fault(in.tS);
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
            shovel.limp();
            return;
        }
        shovel.commandAlphaRad(stowAlphaRad);
        if (feedbackLess) {
            // no feedback (bring-up): seat by time, then limp
            if (in.tS - sinceS >= moveTimeoutS - 1e-9) {
                stowSeated = true;
                shovel.limp();
            }
            return;
        }
        if (still(in.tS)) {
            double a = shovel.alphaRad();
            if (Math.abs(a - stowAlphaRad) > fbFaultBandRad) {
                fault(in.tS); // a slipped hub, seen at the reference
                return;
            }
            shovel.referenceStowHere(); // the STOW reference is re-read at each seat (spec 8.3)
            stowSeated = true;
            shovel.limp();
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
        stackStartAlphaRad = Double.NaN;
        shovel.forgetInsertReference();
        go(SuperState.Shovel.SWEEP_OUT, in.tS);
        shovel.commandAlphaRad(insertAlphaRad);
    }

    private boolean abortSweep(In in) {
        if (!in.pullAsked || in.forcedPark || in.webcamAbort || !in.liftDown) {
            // before SEAT the pull is cancelled at once: back the way it came
            go(RETURN_SWEEP, in.tS);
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
            double a = shovel.alphaRad();
            if (Math.abs(a - insertAlphaRad) > fbFaultBandRad || !shovel.referenceInsert()) {
                fault(in.tS);
                return;
            }
            shovel.limp();
            drainAlphaRad = storedDrainRad();
            drainCommandedInsert = false;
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
            if (!stackStarted) {
                stackStarted = true;
                stackStartAlphaRad = drainAlphaRad;
            }
            stageSinceS = in.tS;
        } else if (in.tS - stageSinceS >= stageWaitS - 1e-9) {
            if (stackStarted || drainAlphaRad >= STAGE_MAX_RAD - 1e-9) {
                // the stack ran out, or the ceiling gave nothing: finish (DRAIN to INSERT, then back off)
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
        // no bail move except DRAIN to INSERT, then the drive backs off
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
        if (feedbackLess) {
            return false;
        }
        double s = shovel.servoRad();
        if (Double.isNaN(stillRefRad) || Math.abs(s - stillRefRad) > seatStillBandRad) {
            stillRefRad = s;
            stillSinceS = tS;
            return false;
        }
        return tS - stillSinceS >= seatStillS - 1e-9;
    }

    private void fault(double tS) {
        faultLatched = true;
        go(SuperState.Shovel.FAULT, tS);
        shovel.limp();
    }

    private void go(SuperState.Shovel s, double tS) {
        state = s;
        sinceS = tS;
        stillRefRad = Double.NaN;
        stillSinceS = Double.NaN;
    }

    /** The measured pose for the clamps; the swing (SWEEP) whenever it is not known to be at a pose. */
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
        if (Math.abs(a - stowAlphaRad) <= arriveBandRad) {
            pose = ShovelPose.STOW;
        } else if (Math.abs(a - gateAlphaRad) <= arriveBandRad) {
            pose = ShovelPose.GATE;
        } else if (Math.abs(a - insertAlphaRad) <= arriveBandRad) {
            pose = ShovelPose.INSERT;
        } else if (state == SuperState.Shovel.DRAIN && a > insertAlphaRad && a <= STAGE_MAX_RAD + arriveBandRad) {
            pose = ShovelPose.DRAIN;
        } else if (stowAlphaRad > gateAlphaRad && a > gateAlphaRad && a < stowAlphaRad
                && (state == SuperState.Shovel.STOW || state == SuperState.Shovel.TO_GATE
                || state == SuperState.Shovel.GATE)) {
            // between STOW and GATE: the arc above the front face (the TO_GATE swing)
            pose = ShovelPose.GATE;
        } else {
            pose = ShovelPose.SWEEP;
        }
    }

    // ------------------------------------------------------------------------------------------- outputs
    public SuperState.Shovel state() {
        return state;
    }

    /** Where this state drives the bail (the clamp checks the move to it; SWEEP_IN checks the swing). */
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

    /** The measured pose (the clamp's shovel axis). */
    public ShovelPose pose() {
        return pose;
    }

    /** DOCK, SEAT, DRAIN, HOLD, or BACK_OFF: the only bail move is DRAIN to INSERT. */
    public boolean docked() {
        return state == SuperState.Shovel.DOCK || state == SuperState.Shovel.SEAT || state == SuperState.Shovel.DRAIN
                || state == SuperState.Shovel.HOLD || state == SuperState.Shovel.BACK_OFF;
    }

    /** The shovel is STOW or GATE and not moving out: feeds, the lift, and the re-home may run. */
    public boolean clearForShots() {
        return !docked() && (pose == ShovelPose.STOW || pose == ShovelPose.GATE)
                && state != SuperState.Shovel.SWEEP_OUT && state != RETURN_SWEEP
                && state != SuperState.Shovel.FAULT;
    }

    public Refusal refusal() {
        return refusal;
    }

    public boolean faulted() {
        return faultLatched;
    }

    /** DOCK: the drive is asked to dock on the FLOWER (DockController). */
    public boolean wantsDock() {
        return wantsDock;
    }

    /** BACK_OFF: the drive is asked to back off to the deploy standoff. */
    public boolean wantsBackOff() {
        return wantsBackOff;
    }

    /** The drain angle commanded now (deg). */
    public double drainAlphaRad() {
        return drainAlphaRad;
    }

    /** The drain angle at which the stack started this pull (NaN until a ball came), logged to tune the default. */
    public double stackStartAlphaRad() {
        return stackStartAlphaRad;
    }

    public boolean stowSeated() {
        return stowSeated;
    }

    /** The tuning program owns the shovel (never in a match OpMode). */
    public void enterTune(double tS) {
        go(SuperState.Shovel.TUNE, tS);
    }
}
