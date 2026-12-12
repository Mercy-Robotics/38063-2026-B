package org.firstinspires.ftc.teamcode.queenbee.logic.flower;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Flower;
import org.firstinspires.ftc.teamcode.queenbee.logic.indexer.BallCounter;
import org.firstinspires.ftc.teamcode.queenbee.logic.intake.VisorHeight;
import org.firstinspires.ftc.teamcode.queenbee.logic.sensing.Median;

/**
 * The stationary swing-rake FLOWER tool (v2.1 on H), four rounds with the robot parked once. Written from concept-H.md sections
 * 4 and 5 (they win) with the per-state detail of proposal/h/spec-flower.md section 9.
 * <p>
 * Order: DEPLOY (visor closed, Axon-confirmed; post down only within 300 mm of the seat and below 0.3 m/s), VISOR_UP (visor to
 * FLOWER height), SEAT (on S3), SWING_OUT (to the far stop), then the loop CHECK, BOLT_IN, PULL (S3 follows), RELIEF (FLOWER
 * token), HANDOFF (bolt out), RETURN, until S1 counts 4 or a pull gets no S3 follow; then the visor closes and the tool stows.
 * The visor never closes while a pulled ball is still on its way to S1 (a FLOWER token is pending): CHECK and ABORT wait with
 * the roller on until S1 counts it or the token expires.
 * <p>
 * Swing angle b (deg): 0 far stop, 29.60 pull end, 28.60 relief, 35.14 stow. Bolt: IN, OUT, POST_UP.
 * <p>
 * Rules in the logic: G418 (only the bolt and scoop enter, below the middle ring), G410 (pulls lock at 1:00 left, unless the driver
 * runs it by hand), G407 (pulls only while limitCount is 3 or less), G408 (visor at FLOWER height through the loop; the roller
 * runs only in the hand-off window; a webcam NECTAR at the FLOWER aborts).
 * <p>
 * Pure Java. Fill {@link Inputs}, call {@link #update}, read the outputs.
 */
public final class FlowerTool {
    public enum State {
        STOWED, DEPLOY, VISOR_UP, SEAT, SWING_OUT, CHECK, MOUTH_RUN, BOLT_IN, PULL, RELIEF, HANDOFF, RETURN,
        ABORT, STOW_VISOR, STOW_POST, STOW_SWING, FAULT
    }

    public enum Bolt { IN, OUT, POST_UP }

    /** One loop's inputs. */
    public static final class Inputs {
        /** LT held in FLOWER mode, or an AUTO FLOWER step running. Letting go stows. */
        public boolean runHeld;
        /** MANUAL mode: no seat or S3 checks, one pull per second, the 1:00 lock lifted (the driver owns G418). */
        public boolean manual;
        /** Distance from the robot to the FLOWER seat pose (mm); NaN if unknown. */
        public double seatDistanceMm = Double.NaN;
        public double robotSpeedMps;
        public double timeLeftSec = 999.0;
        /** Swing feedback as b (deg); NaN if no feedback (timers then stand in). */
        public double swingDeg = Double.NaN;
        /** Bolt servo feedback (servo deg); NaN if none. */
        public double boltFbDeg = Double.NaN;
        /** Visor Axon confirms closed (or S3 reads 95 to 106 mm). */
        public boolean visorClosed;
        /** Visor Axon confirms FLOWER height. */
        public boolean visorAtFlower;
        /** S3 distance (mm); NaN if dead. */
        public double s3Mm = Double.NaN;
        /** Webcam sees a red or blue blob at the FLOWER (any doubt skips the FLOWER). */
        public boolean webcamNectarAtFlower;
        /** Robot moved more than 3 mm or 0.5 deg from the seat pose, or an IMU jerk. */
        public boolean robotPushed;
    }

    private final BallCounter counter;
    private State state = State.STOWED;
    private double stateStartSec;
    private Bolt bolt = Bolt.POST_UP;
    private double swingCmd = Flower.STOW_DEG;
    private VisorHeight visor = VisorHeight.CLOSED;
    private boolean roller;
    private boolean wantSeat;
    private boolean holdPosition;
    private String reason = "";
    private final Median s3Median = new Median(5);
    private double s3SettleRef = Double.NaN;
    private double s3SettleSinceSec = Double.NaN;
    private boolean followed;
    private int noFollowCount;
    private boolean lastPullFollowed = true;
    private int pulls;
    private int mouthRuns;
    private double lastBoltInSec = -99.0;
    private double returnFromDeg = Flower.RELIEF_DEG;
    private boolean justEntered;
    private boolean lastRunHeld;
    private boolean needRelease;

    public FlowerTool(BallCounter counter) {
        this.counter = counter;
    }

    public void update(Inputs in, double nowSec) {
        roller = false;
        wantSeat = false;
        holdPosition = state != State.STOWED && state != State.DEPLOY && state != State.FAULT;
        boolean tokenExpired = counter.takeTokenExpired();
        boolean lockOk = in.manual || in.timeLeftSec > Flower.PULL_LOCK_SEC_LEFT;

        // Loop-wide abort rules (only while the bolt or post may be down).
        if (inLoop()) {
            String why = null;
            if (!in.runHeld) {
                why = "released";
            } else if (in.robotPushed) {
                why = "robot pushed";
            } else if (in.webcamNectarAtFlower) {
                why = "NECTAR seen at the FLOWER";
            } else if (!lockOk) {
                why = "1:00 left (G410)";
            } else if (tokenExpired) {
                why = "no S1 entry within 1.0 s";
            }
            if (why != null) {
                startAbort(why, nowSec);
            }
        }

        boolean entry = justEntered;
        justEntered = false;
        boolean pressed = in.runHeld && !lastRunHeld;
        lastRunHeld = in.runHeld;

        switch (state) {
            case STOWED: {
                swingCmd = Flower.STOW_DEG;
                bolt = Bolt.POST_UP;
                visor = VisorHeight.CLOSED;
                if (!in.runHeld) {
                    needRelease = false;
                    break;
                }
                if (needRelease) {
                    break;  // a finished run needs a new press (no redeploy while the control is still held)
                }
                String block = deployBlock(in, lockOk);
                if (block != null) {
                    reason = block;
                    break;
                }
                pulls = 0;
                noFollowCount = 0;
                mouthRuns = 0;
                reason = "";
                go(State.DEPLOY, nowSec);
                break;
            }
            case DEPLOY: {
                // Visor stays closed (Axon-confirmed) while the boom swings out from the stow.
                visor = VisorHeight.CLOSED;
                if (!in.runHeld) {
                    go(State.STOW_POST, nowSec);
                    break;
                }
                if (!in.visorClosed) {
                    if (elapsed(nowSec) > Flower.VISOR_TIMEOUT_SEC) {
                        reason = "visor not closed";
                        go(State.STOWED, nowSec);
                    }
                    break;  // wait for the visor before moving the boom
                }
                swingCmd = Flower.PULL_END_DEG;
                bolt = Bolt.OUT;  // the post drops and latches, bolt out
                boolean swingOk = atSwing(in, Flower.PULL_END_DEG, nowSec, Flower.DEPLOY_TIMEOUT_SEC);
                boolean boltOk = atBolt(in, Flower.BOLT_OUT_FB_DEG, nowSec, Flower.DEPLOY_TIMEOUT_SEC);
                if (swingOk && boltOk) {
                    go(State.VISOR_UP, nowSec);
                } else if (elapsed(nowSec) > Flower.DEPLOY_TIMEOUT_SEC && !Double.isNaN(in.swingDeg)) {
                    // A deploy stall (lag test): treat it as a collision and stow.
                    startAbort("deploy stalled", nowSec);
                }
                break;
            }
            case VISOR_UP: {
                visor = VisorHeight.FLOWER;
                if (in.visorAtFlower) {
                    s3Median.clear();
                    go(in.manual ? State.SWING_OUT : State.SEAT, nowSec);
                } else if (elapsed(nowSec) > Flower.VISOR_TIMEOUT_SEC) {
                    startAbort("visor not at FLOWER height", nowSec);
                }
                break;
            }
            case SEAT: {
                visor = VisorHeight.FLOWER;
                wantSeat = true;
                holdPosition = false;
                s3Median.add(in.s3Mm);
                double m = s3Median.value();
                if (s3Median.full() && Math.abs(m - Flower.SEAT_TARGET_MM) <= Flower.SEAT_TOLERANCE_MM) {
                    go(State.SWING_OUT, nowSec);
                } else if (elapsed(nowSec) > Flower.SEAT_TIMEOUT_SEC) {
                    startAbort("no seat on S3", nowSec);
                }
                break;
            }
            case SWING_OUT: {
                visor = VisorHeight.FLOWER;
                bolt = Bolt.OUT;
                swingCmd = Flower.FAR_STOP_CMD_DEG;
                if (atSwing(in, Flower.FAR_STOP_DEG, nowSec, Flower.SWING_OUT_TIMEOUT_SEC)) {
                    resetSettle();
                    go(State.CHECK, nowSec);
                } else if (elapsed(nowSec) > Flower.SWING_OUT_TIMEOUT_SEC && !Double.isNaN(in.swingDeg)) {
                    startAbort("far stop not reached", nowSec);
                }
                break;
            }
            case CHECK: {
                visor = VisorHeight.FLOWER;
                bolt = Bolt.OUT;
                swingCmd = Flower.FAR_STOP_CMD_DEG;
                roller = counter.flowerTokenPending();
                if (counter.pullsAllowed() <= 0) {
                    if (counter.flowerTokenPending()) {
                        // The 4th pulled POLLEN may still be between the visor and the roller. Keep the visor at FLOWER height and
                        // the roller on until S1 counts it (concept-H.md 5: stow when S1 counts 4); a token that expires aborts.
                        break;
                    }
                    startStow("4 held", nowSec);
                    break;
                }
                if (!lastPullFollowed && noFollowCount > Flower.PULL_RETRIES && !in.manual) {
                    startStow("no S3 follow", nowSec);
                    break;
                }
                if (in.manual) {
                    if (nowSec - lastBoltInSec >= 1.0) {
                        go(State.BOLT_IN, nowSec);
                    }
                    break;
                }
                if (!settled(in.s3Mm, nowSec)) {
                    break;
                }
                double s3 = in.s3Mm;
                if (s3 >= Flower.S3_EMPTY_MIN_MM) {
                    startStow("FLOWER empty", nowSec);
                } else if (s3 >= Flower.S3_MOUTH_MIN_MM && s3 <= Flower.S3_MOUTH_MAX_MM) {
                    if (mouthRuns >= 2) {
                        startStow("ball stuck at the mouth", nowSec);
                    } else {
                        mouthRuns++;
                        go(State.MOUTH_RUN, nowSec);
                    }
                } else if (s3 < Flower.S3_MOUTH_MIN_MM) {
                    startAbort("S3 reads too close", nowSec);
                } else if (s3 < Flower.S3_PRESENT_MIN_MM) {
                    // A short reading (a bigger ball, NECTAR) means abort (review A8, R8).
                    startAbort("short S3 reading (NECTAR?)", nowSec);
                } else {
                    // 152 to 190: present (170 to 190 is treated as present: at worst one wasted pull).
                    go(State.BOLT_IN, nowSec);
                }
                break;
            }
            case MOUTH_RUN: {
                visor = VisorHeight.FLOWER;
                roller = true;
                if (elapsed(nowSec) >= QueenBeeConstants.Intake.MOUTH_RUN_SEC) {
                    resetSettle();
                    go(State.CHECK, nowSec);
                }
                break;
            }
            case BOLT_IN: {
                visor = VisorHeight.FLOWER;
                swingCmd = Flower.FAR_STOP_CMD_DEG;
                bolt = Bolt.IN;
                if (entry) {
                    lastBoltInSec = nowSec;
                }
                if (elapsed(nowSec) >= Flower.BOLT_IN_SEC) {
                    followed = false;
                    go(State.PULL, nowSec);
                }
                break;
            }
            case PULL: {
                visor = VisorHeight.FLOWER;
                bolt = Bolt.IN;
                double t = Math.min(1.0, elapsed(nowSec) / Flower.PULL_SEC);
                swingCmd = Flower.FAR_STOP_DEG + t * (Flower.PULL_END_DEG - Flower.FAR_STOP_DEG);
                if (!Double.isNaN(in.s3Mm) && in.s3Mm < Flower.FOLLOW_MAX_MM && t <= Flower.FOLLOW_BY_FRACTION + 1e-9) {
                    followed = true;
                }
                if (in.manual) {
                    followed = true;  // no S3 checks by hand
                }
                if (lagging(in, swingCmd)) {
                    startAbort("swing jam (lag)", nowSec);
                    break;
                }
                if (t >= 1.0) {
                    pulls++;
                    lastPullFollowed = followed;
                    if (followed) {
                        noFollowCount = 0;
                        go(State.RELIEF, nowSec);
                    } else {
                        noFollowCount++;
                        returnFromDeg = Flower.PULL_END_DEG;
                        go(State.HANDOFF, nowSec);  // bolt out, return, retry once from CHECK
                    }
                }
                break;
            }
            case RELIEF: {
                visor = VisorHeight.FLOWER;
                bolt = Bolt.IN;
                swingCmd = Flower.RELIEF_DEG;
                roller = true;
                if (entry) {
                    counter.addFlowerToken(nowSec);
                }
                if (elapsed(nowSec) >= Flower.RELIEF_SEC) {
                    returnFromDeg = Flower.RELIEF_DEG;
                    go(State.HANDOFF, nowSec);
                }
                break;
            }
            case HANDOFF: {
                visor = VisorHeight.FLOWER;
                bolt = Bolt.OUT;
                roller = lastPullFollowed;
                if (atBolt(in, Flower.BOLT_OUT_FB_DEG, nowSec, Flower.HANDOFF_SEC)) {
                    go(State.RETURN, nowSec);
                } else if (elapsed(nowSec) > Flower.HANDOFF_SEC && !Double.isNaN(in.boltFbDeg)) {
                    fault("bolt did not come out", nowSec);
                }
                break;
            }
            case RETURN: {
                visor = VisorHeight.FLOWER;
                bolt = Bolt.OUT;
                roller = counter.flowerTokenPending();
                double t = Math.min(1.0, elapsed(nowSec) / Flower.RETURN_SEC);
                swingCmd = returnFromDeg + t * (Flower.FAR_STOP_CMD_DEG - returnFromDeg);
                if (lagging(in, swingCmd)) {
                    startAbort("swing jam on return (lag)", nowSec);
                    break;
                }
                if (t >= 1.0 && atSwing(in, Flower.FAR_STOP_DEG, nowSec, 0.0)) {
                    resetSettle();
                    go(State.CHECK, nowSec);
                }
                break;
            }
            case ABORT: {
                visor = VisorHeight.FLOWER;
                bolt = Bolt.OUT;
                // A pulled ball not yet seen by S1 is still in the mouth: keep the visor at FLOWER height (no NECTAR fits under it)
                // and the roller on until S1 counts it or its token expires, so the visor never closes on it.
                boolean ballInMouth = counter.flowerTokenPending();
                roller = ballInMouth;
                if (atBolt(in, Flower.BOLT_OUT_FB_DEG, nowSec, Flower.HANDOFF_SEC)) {
                    if (!ballInMouth) {
                        go(State.STOW_VISOR, nowSec);
                    }
                } else if (elapsed(nowSec) > Flower.HANDOFF_SEC && !Double.isNaN(in.boltFbDeg)) {
                    fault("bolt did not come out", nowSec);
                }
                break;
            }
            case STOW_VISOR: {
                bolt = Bolt.OUT;
                visor = VisorHeight.CLOSED;
                if (in.visorClosed) {
                    go(State.STOW_POST, nowSec);
                } else if (elapsed(nowSec) > Flower.VISOR_TIMEOUT_SEC) {
                    // Never swing the boom into a visor that did not close.
                    fault("visor did not close", nowSec);
                }
                break;
            }
            case STOW_POST: {
                visor = VisorHeight.CLOSED;
                bolt = Bolt.POST_UP;
                holdPosition = false;
                if (atBolt(in, Flower.POST_UP_FB_DEG, nowSec, Flower.HANDOFF_SEC)) {
                    go(State.STOW_SWING, nowSec);
                } else if (elapsed(nowSec) > Flower.STOW_TIMEOUT_SEC) {
                    fault("post did not come up", nowSec);
                }
                break;
            }
            case STOW_SWING: {
                visor = VisorHeight.CLOSED;
                bolt = Bolt.POST_UP;
                swingCmd = Flower.STOW_DEG;
                holdPosition = false;
                if (atSwing(in, Flower.STOW_DEG, nowSec, 0.3)) {
                    needRelease = true;
                    go(State.STOWED, nowSec);
                } else if (elapsed(nowSec) > Flower.STOW_TIMEOUT_SEC) {
                    fault("swing did not reach the stow stop", nowSec);
                }
                break;
            }
            case FAULT: {
                // Freeze and alert: hold the last commands. A new press of the FLOWER control tries the stow again.
                holdPosition = false;
                if (pressed) {
                    go(State.STOW_VISOR, nowSec);
                }
                break;
            }
            default:
                break;
        }
    }

    /** Null if DEPLOY may start, else why not. */
    private String deployBlock(Inputs in, boolean lockOk) {
        if (counter.pullsAllowed() <= 0) {
            return "4 held (G407)";
        }
        if (!lockOk) {
            return "1:00 left (G410)";
        }
        if (in.robotSpeedMps >= QueenBeeConstants.Drive.STILL_SPEED_MPS) {
            return "too fast to drop the post";
        }
        if (!in.manual && !(in.seatDistanceMm <= Flower.DEPLOY_MAX_DISTANCE_MM)) {
            return "not within 300 mm of a FLOWER seat";
        }
        if (in.webcamNectarAtFlower) {
            return "NECTAR seen at the FLOWER";
        }
        return null;
    }

    private boolean inLoop() {
        switch (state) {
            case VISOR_UP:
            case SEAT:
            case SWING_OUT:
            case CHECK:
            case MOUTH_RUN:
            case BOLT_IN:
            case PULL:
            case RELIEF:
            case HANDOFF:
            case RETURN:
                return true;
            default:
                return false;
        }
    }

    private void startAbort(String why, double nowSec) {
        reason = why;
        go(State.ABORT, nowSec);
    }

    private void startStow(String why, double nowSec) {
        reason = why;
        go(State.ABORT, nowSec);  // bolt out first (it already is), then close the visor and stow
    }

    private void fault(String why, double nowSec) {
        reason = why;
        go(State.FAULT, nowSec);
    }

    private boolean atSwing(Inputs in, double targetDeg, double nowSec, double timerSec) {
        if (Double.isNaN(in.swingDeg)) {
            return elapsed(nowSec) >= timerSec;
        }
        return Math.abs(in.swingDeg - targetDeg) <= Flower.SWING_TOLERANCE_DEG;
    }

    private boolean atBolt(Inputs in, double targetFbDeg, double nowSec, double timerSec) {
        if (Double.isNaN(in.boltFbDeg)) {
            return elapsed(nowSec) >= timerSec;
        }
        return Math.abs(in.boltFbDeg - targetFbDeg) <= Flower.BOLT_TOLERANCE_DEG;
    }

    /** Lag test: only flags jams (review A15). */
    private boolean lagging(Inputs in, double profileDeg) {
        return !Double.isNaN(in.swingDeg) && Math.abs(profileDeg - in.swingDeg) > Flower.LAG_JAM_DEG;
    }

    private void resetSettle() {
        s3SettleRef = Double.NaN;
        s3SettleSinceSec = Double.NaN;
    }

    /** S3 within +/-4 mm for 60 ms. A dead S3 (NaN) never settles; CHECK then times out through the abort rules. */
    private boolean settled(double s3, double nowSec) {
        if (Double.isNaN(s3)) {
            if (elapsed(nowSec) > 0.5) {
                startAbort("S3 dead", nowSec);
            }
            return false;
        }
        if (Double.isNaN(s3SettleRef) || Math.abs(s3 - s3SettleRef) > Flower.S3_SETTLE_MM) {
            s3SettleRef = s3;
            s3SettleSinceSec = nowSec;
            return false;
        }
        return nowSec - s3SettleSinceSec >= Flower.S3_SETTLE_SEC;
    }

    private void go(State s, double nowSec) {
        state = s;
        stateStartSec = nowSec;
        justEntered = true;
    }

    private double elapsed(double nowSec) {
        return nowSec - stateStartSec;
    }

    public State state() {
        return state;
    }

    /** Swing command as b (deg). */
    public double swingCommandDeg() {
        return swingCmd;
    }

    public Bolt bolt() {
        return bolt;
    }

    /** The visor height the tool needs. */
    public VisorHeight visorRequest() {
        return visor;
    }

    /** True in the hand-off window (and the mouth case): run the roller. */
    public boolean rollerOn() {
        return roller;
    }

    /** True while the drive should seat on S3 (left side on the wall). */
    public boolean wantSeat() {
        return wantSeat;
    }

    /** True while the drive should hold the seat pose on Pinpoint. */
    public boolean holdPosition() {
        return holdPosition;
    }

    /** True when the tool is out of its stow (it then owns the visor and roller). */
    public boolean active() {
        return state != State.STOWED;
    }

    /** Last block, stow, abort, or fault reason ("" if none). */
    public String reason() {
        return reason;
    }

    public int pulls() {
        return pulls;
    }

    public boolean faulted() {
        return state == State.FAULT;
    }
}
