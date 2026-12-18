package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.drive.DriveToPose;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.localization.GyroGuard;
import org.firstinspires.ftc.teamcode.shot.ShotRules;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/**
 * The TeleOp endgame cue and forced park (decision U2; AUTO-PLANNER.md 12.3; PORT-MAP.md 6.6 row 2 and 6.7):
 * <pre>
 * teleEnd     = 120 s after the earlier clock anchor (TeleOp START; AUTO START + 38 s when M6 passes it on)
 * forcedStart = teleEnd - END_STOP_MARGIN_S - PARK_MARGIN_TELE_S - T_park_p90     ({@link ParkTimer})
 * cueStart    = forcedStart - PARK_CUE_LEAD_S
 * </pre>
 * States {@link State}: OFF (before 1:00 left, {@code DISABLE_FORCED_PARK}, or cancelled by gamepad 2 View held
 * {@code PARK_CANCEL_HOLD_S} after 1:00, U2a: the cues still fire); ARMED (1:00: the endgame cue); CUE ({@code cueStart}:
 * PARK NOW); TAKEOVER ({@code forcedStart - GUARD_LEAD_S}: the PARK ask from {@link
 * org.firstinspires.ftc.teamcode.superstructure.Requests.Source#FORCED_PARK}, lift down and shovel stowed first);
 * DRIVING ({@link DriveToPose} to the spot of {@link ParkSpotChooser}); RETARGET (a stall for
 * {@code min(STALL_S, PARK_PUSH_MAX_S)}: the spot is marked blocked, a 4 in back-off, the next spot; never a push past
 * {@code PARK_PUSH_MAX_S}); PARKED (inside 1.5 in and 4 deg, under 0.5 in/s for {@code PARK_SETTLE_S}; re-parks if
 * bumped out); STOPPED ({@code teleEnd - END_STOP_MARGIN_S}); UNAVAILABLE (no trusted pose at the takeover: the cue only,
 * re-arms if the pose returns while a park still fits).
 * <p>
 * The end cuts hold in every state (they are G404, not the park): {@link #intakeCut()} from 0:00.6 (intake and indexer
 * off, no new gate turn) and {@link #outputsCut()} from 0:00.3 (every powered output 0). Pure, allocation-free after
 * construction.
 */
public final class ForcedPark {
    /** The states (AUTO-PLANNER.md 12.3). Code order is the log order: append only. */
    public enum State { OFF, ARMED, CUE, TAKEOVER, DRIVING, RETARGET, PARKED, STOPPED, UNAVAILABLE }

    /** TeleOp length (s, Competition Manual TU13 match timing). */
    public static final double TELE_LENGTH_S = 120.0;
    /** AUTO START to TeleOp START (s): the 30 s AUTO plus the 8 s transition (Competition Manual TU13). */
    public static final double AUTO_TO_TELE_S = 38.0;
    /** The endgame begins with this much left (s). */
    public static final double ENDGAME_LEFT_S = 60.0;
    /** Intake and indexer off from this much left (s). */
    public static final double INTAKE_CUT_S = 0.6;
    /** The takeover comes this much before {@code forcedStart} (s; one loop of slack). */
    public static final double GUARD_LEAD_S = 0.1;
    /** PARKED: inside 1.5 in ... */
    public static final double PARKED_TOL_M = 0.0381;
    /** ... and 4 deg ... */
    public static final double PARKED_TOL_RAD = Math.toRadians(4.0);
    /** ... and under 0.5 in/s. */
    public static final double PARKED_SPEED_MPS = 0.0127;
    /** Bumped out of the spot by more than this: drive back (m) [TUNE]. */
    public static final double REPARK_M = 0.0762;
    /** Stall rule: the drive asked at least this power ... [TUNE] */
    public static final double STALL_POWER = 0.15;
    /** ... and the robot moves slower than this (m/s) ... [TUNE] */
    public static final double STALL_MPS = 0.05;
    /** ... for this long (s, BlockDetector's 0.3 s), or {@code PARK_PUSH_MAX_S} when that is shorter. */
    public static final double STALL_S = 0.3;
    /** RETARGET back-off (4 in). */
    public static final double BACK_OFF_M = 0.1016;
    /** RETARGET back-off time limit (s) [TUNE]. */
    public static final double BACK_OFF_S = 1.0;
    /** A spot reported taken re-targets a drive only from farther out than this (m): close in, the park finishes. */
    public static final double TAKEN_RETARGET_M = 0.3;
    /** {@link #avoiderOn} counts this long (s): the call comes after this loop's update, so it is last loop's. */
    public static final double AVOIDER_FRESH_S = 0.1;
    /** The drive to the spot: power cap, straight-in radius (m), and time limit (s) [TUNE]. */
    public static final double MAX_POWER = 0.8;
    public static final double STRAIGHT_IN_M = 0.30;
    public static final double DRIVE_TIMEOUT_S = 15.0;

    private final TuningView view;
    private final ParkTimer timer;
    private final ParkSpotChooser chooser;
    private final DriveToPose toPose;
    private final int slotMargin;
    private final int slotCueLead;
    private final int slotPushMax;
    private final int slotSettle;
    private final int slotDisable;
    private final double[] pose = new double[3];
    private final StringBuilder line = new StringBuilder(64);

    private State state = State.OFF;
    private double teleStartS = Double.NaN;
    private double autoStartS = Double.NaN;
    private double teleEndS = Double.NaN;
    private double tPark = Double.POSITIVE_INFINITY;
    private double forcedStartS = Double.NaN;
    private double cueStartS = Double.NaN;
    private boolean cancelled;
    private boolean endgameCued;
    private boolean parkNowCued;
    private int spot = ParkSpotChooser.NONE;
    private double goalX;
    private double goalY;
    private double goalH;
    private double stallS;
    private double settleS;
    private double stateS;
    private double fwd;
    private double left;
    private double turn;
    // one-loop events
    private boolean endgameEvent;
    private boolean parkNowEvent;
    private boolean takeoverEvent;
    private boolean parkedEvent;
    private boolean cancelEvent;
    private boolean retargetEvent;
    private double avoiderOnS = Double.NEGATIVE_INFINITY;

    public ForcedPark(TuningView view, ParkTimer timer, ParkSpotChooser chooser, DriveToPose toPose) {
        this.view = view;
        this.timer = timer;
        this.chooser = chooser;
        this.toPose = toPose;
        slotMargin = view.slotOf("Assist.PARK_MARGIN_TELE_S", 0);
        slotCueLead = view.slotOf("Assist.PARK_CUE_LEAD_S", 0);
        slotPushMax = view.slotOf("Assist.PARK_PUSH_MAX_S", 0);
        slotSettle = view.slotOf("Assist.PARK_SETTLE_S", 0);
        slotDisable = view.slotOf("Pit.DISABLE_FORCED_PARK", 0);
    }

    private double tuned(int s, double fallback) {
        return s >= 0 ? view.getDouble(s) : fallback;
    }

    public double marginS() {
        return tuned(slotMargin, 1.5);
    }

    public double cueLeadS() {
        return tuned(slotCueLead, 3.0);
    }

    public double pushMaxS() {
        return tuned(slotPushMax, 1.0);
    }

    public boolean disabled() {
        return slotDisable >= 0 && view.getBoolean(slotDisable);
    }

    /** A new OpMode. */
    public void reset() {
        state = State.OFF;
        teleStartS = Double.NaN;
        autoStartS = Double.NaN;
        teleEndS = Double.NaN;
        tPark = Double.POSITIVE_INFINITY;
        forcedStartS = Double.NaN;
        cueStartS = Double.NaN;
        cancelled = false;
        endgameCued = false;
        parkNowCued = false;
        spot = ParkSpotChooser.NONE;
        chooser.reset();
        avoiderOnS = Double.NEGATIVE_INFINITY;
        toPose.cancel();
        zero();
        clearEvents();
        line.setLength(0);
    }

    /** TeleOp START (s, loop time). */
    public void start(double tS) {
        teleStartS = tS;
        anchor();
    }

    /** AUTO START (s, on this OpMode's loop clock), when the AUTO hand-off passes it on (M6); NaN: none. */
    public void setAutoStart(double tS) {
        autoStartS = tS;
        anchor();
    }

    private void anchor() {
        double a = teleStartS;
        if (!Double.isNaN(autoStartS)) {
            double b = autoStartS + AUTO_TO_TELE_S;
            a = Double.isNaN(a) ? b : Math.min(a, b);
        }
        teleEndS = Double.isNaN(a) ? Double.NaN : a + TELE_LENGTH_S;
    }

    /** The driver held gamepad 2 View long enough: cancel for this match (only once 1:00 is left; U2a). */
    public boolean cancel(double tS) {
        if (cancelled || Double.isNaN(teleEndS) || teleEndS - tS > ENDGAME_LEFT_S) {
            return false;
        }
        cancelled = true;
        cancelEvent = true;
        return true;
    }

    private void clearEvents() {
        endgameEvent = false;
        parkNowEvent = false;
        takeoverEvent = false;
        parkedEvent = false;
        cancelEvent = false;
        retargetEvent = false;
    }

    private void zero() {
        fwd = 0.0;
        left = 0.0;
        turn = 0.0;
    }

    private void enter(State s) {
        state = s;
        stateS = 0.0;
        stallS = 0.0;
        settleS = 0.0;
    }

    /**
     * One loop (step 7, after the cancel check).
     *
     * @param s            last loop's state (pose and {@code s.sup})
     * @param alliance     our alliance
     * @param pickedPark   the gamepad 2 park pick (0..2) or -1
     * @param poseKnown    {@code Assists.poseBlock(s) == NONE}
     */
    public void update(RobotState s, Alliance alliance, int pickedPark, boolean poseKnown, double tS, double dtS) {
        int keepCancel = cancelEvent ? 1 : 0;
        clearEvents();
        cancelEvent = keepCancel == 1;
        zero();
        if (Double.isNaN(teleEndS)) {
            return;
        }
        double dt = Double.isNaN(dtS) ? 0.0 : Math.max(0.0, dtS);
        stateS += dt;
        double leftS = teleEndS - tS;
        SuperState sup = s.sup;
        double key = Assists.liftKey(sup);
        boolean liftUp = sup.lift != SuperState.Lift.DOWN;
        boolean shovelOut = Assists.shovelOut(sup);
        boolean flowerActive = sup.shovel == SuperState.Shovel.DOCK || sup.shovel == SuperState.Shovel.SEAT
                || sup.shovel == SuperState.Shovel.DRAIN || sup.shovel == SuperState.Shovel.HOLD
                || sup.shovel == SuperState.Shovel.BACK_OFF;
        // the guard: re-chosen only in ARMED, CUE (and OFF and UNAVAILABLE, for the cue), and RETARGET
        boolean choose = state == State.OFF || state == State.ARMED || state == State.CUE
                || state == State.UNAVAILABLE;
        if (choose && leftS <= ENDGAME_LEFT_S + cueLeadS()) {
            chooser.choose(alliance, s.xM, s.yM, s.vxMPerS, s.vyMPerS, key, sup.liftM, liftUp, shovelOut,
                    flowerActive, pickedPark, tS);
            spot = chooser.spot();
            tPark = spot != ParkSpotChooser.NONE ? chooser.time() : fallbackTime(s, alliance, key, sup, liftUp,
                    shovelOut, flowerActive);
            forcedStartS = teleEndS - ShotRules.END_STOP_MARGIN_S - marginS() - tPark;
            cueStartS = forcedStartS - cueLeadS();
        }
        // the cues fire in every state (OFF by switch or cancel included)
        if (!endgameCued && leftS <= ENDGAME_LEFT_S) {
            endgameCued = true;
            endgameEvent = true;
        }
        if (endgameCued && !parkNowCued && !Double.isNaN(cueStartS) && tS >= cueStartS) {
            parkNowCued = true;
            parkNowEvent = true;
        }
        // the end: STOPPED in every state
        if (leftS <= ShotRules.END_STOP_MARGIN_S) {
            if (state != State.STOPPED) {
                enter(State.STOPPED);
                toPose.cancel();
            }
            buildLine(leftS);
            return;
        }
        if (cancelled || disabled()) {
            if (state != State.OFF) {
                toPose.cancel();
                enter(State.OFF);
            }
            buildLine(leftS);
            return;
        }
        switch (state) {
            case OFF:
                if (leftS <= ENDGAME_LEFT_S) {
                    enter(State.ARMED);
                }
                break;
            case ARMED:
                if (tS >= cueStartS) {
                    enter(State.CUE);
                }
                break;
            default:
                break;
        }
        if ((state == State.CUE || state == State.ARMED) && tS >= forcedStartS - GUARD_LEAD_S) {
            if (!poseKnown) {
                enter(State.UNAVAILABLE);
            } else {
                takeoverEvent = true;
                enter(State.TAKEOVER);
            }
        }
        if (state == State.UNAVAILABLE && poseKnown && tS + tPark <= teleEndS - ShotRules.END_STOP_MARGIN_S) {
            takeoverEvent = true;
            enter(State.TAKEOVER);
        }
        if (!poseKnown && (state == State.DRIVING || state == State.RETARGET || state == State.PARKED
                || state == State.TAKEOVER)) {
            // G24: no pose-driven move on a bad pose; the cue only until it returns
            toPose.cancel();
            enter(State.UNAVAILABLE);
        }
        switch (state) {
            case TAKEOVER: {
                setGoal(alliance);
                boolean liftOk = sup.lift == SuperState.Lift.DOWN || sup.ehLost
                        || sup.rangeLatched(SuperState.Mech.LIFT) || sup.lift == SuperState.Lift.ZERO_UNKNOWN;
                boolean shovelOk = !Assists.shovelOut(sup);
                if (atSpot(s)) {
                    enter(State.PARKED);
                    parkedEvent = true;
                    holdGoal();
                } else if (liftOk && shovelOk) {
                    enter(State.DRIVING);
                    driveGoal();
                }
                break;
            }
            case DRIVING:
                stepDrive(s, key, dt);
                if (state == State.DRIVING && stalled(s, dt) && !heldBeside(s, alliance, tS)) {
                    chooser.markBlocked(spot, tS);
                    retargetEvent = true;
                    enter(State.RETARGET);
                    backOffGoal(s);
                    break;
                }
                if (settled(s, dt)) {
                    enter(State.PARKED);
                    parkedEvent = true;
                }
                break;
            case RETARGET:
                stepDrive(s, key, dt);
                if (toPose.done() || stateS >= BACK_OFF_S) {
                    chooser.choose(alliance, s.xM, s.yM, s.vxMPerS, s.vyMPerS, key, sup.liftM, liftUp, shovelOut,
                            false, pickedPark, tS);
                    spot = chooser.spot();
                    setGoal(alliance);
                    enter(State.DRIVING);
                    driveGoal();
                }
                break;
            case PARKED:
                stepDrive(s, key, dt);
                if (StrictMath.hypot(s.xM - goalX, s.yM - goalY) > REPARK_M) {
                    enter(State.DRIVING);
                    driveGoal();
                }
                break;
            default:
                break;
        }
        buildLine(leftS);
    }

    private double fallbackTime(RobotState s, Alliance alliance, double key, SuperState sup, boolean liftUp,
                                boolean shovelOut, boolean flowerActive) {
        ParkSpots.fallback(alliance, pose);
        return timer.pTime(s.xM, s.yM, s.vxMPerS, s.vyMPerS, pose[0], pose[1], key, sup.liftM, liftUp, shovelOut,
                flowerActive);
    }

    private void setGoal(Alliance alliance) {
        if (spot != ParkSpotChooser.NONE) {
            ParkSpots.pose(alliance, spot, chooser.headingIdx(), pose);
        } else {
            ParkSpots.fallback(alliance, pose);
        }
        goalX = pose[0];
        goalY = pose[1];
        goalH = pose[2];
        approach = ParkSpots.approachRad(alliance);
    }

    private double approach;

    private void driveGoal() {
        toPose.setGoal(goalX, goalY, goalH, approach, STRAIGHT_IN_M, PARKED_TOL_M, PARKED_TOL_RAD, DRIVE_TIMEOUT_S,
                MAX_POWER);
    }

    private void holdGoal() {
        driveGoal();
    }

    private void backOffGoal(RobotState s) {
        double dx = goalX - s.xM;
        double dy = goalY - s.yM;
        double d = StrictMath.hypot(dx, dy);
        double ux = d > 1e-6 ? dx / d : StrictMath.cos(s.headingRad);
        double uy = d > 1e-6 ? dy / d : StrictMath.sin(s.headingRad);
        toPose.setGoal(s.xM - ux * BACK_OFF_M, s.yM - uy * BACK_OFF_M, s.headingRad, Double.NaN, 0.0, 0.02,
                Math.toRadians(10.0), BACK_OFF_S, 0.5);
    }

    private void stepDrive(RobotState s, double key, double dt) {
        toPose.step(s.xM, s.yM, s.headingRad, s.vxMPerS, s.vyMPerS, key, dt);
        fwd = toPose.forward();
        left = toPose.left();
        turn = toPose.turn();
    }

    private boolean stalled(RobotState s, double dt) {
        double cmd = StrictMath.hypot(fwd, left);
        double v = StrictMath.hypot(s.vxMPerS, s.vyMPerS);
        if (cmd >= STALL_POWER && !(v >= STALL_MPS)) {
            stallS += dt;
        } else {
            stallS = 0.0;
        }
        return stallS >= Math.min(STALL_S, pushMaxS());
    }

    private boolean atSpot(RobotState s) {
        return StrictMath.hypot(s.xM - goalX, s.yM - goalY) <= PARKED_TOL_M
                && Math.abs(FieldFrames.wrapRad(s.headingRad - goalH)) <= PARKED_TOL_RAD
                && StrictMath.hypot(s.vxMPerS, s.vyMPerS) < PARKED_SPEED_MPS;
    }

    private boolean settled(RobotState s, double dt) {
        if (atSpot(s)) {
            settleS += dt;
        } else {
            settleS = 0.0;
        }
        return settleS >= tuned(slotSettle, 0.3);
    }

    private void buildLine(double leftS) {
        line.setLength(0);
        switch (state) {
            case ARMED:
                line.append("ENDGAME: auto park at ");
                clock(teleEndS - forcedStartS);
                break;
            case CUE:
                line.append("AUTO PARK IN ").append((int) Math.ceil(Math.max(0.0, forcedStartS - (teleEndS - leftS))));
                break;
            case TAKEOVER:
            case DRIVING:
            case RETARGET:
                line.append("AUTO PARK: sticks off");
                break;
            case PARKED:
                line.append("AUTO PARK: parked");
                break;
            case UNAVAILABLE:
                line.append("AUTO PARK off: position unknown, park now");
                break;
            case STOPPED:
                line.append("END: all stopped");
                break;
            default:
                if (cancelled) {
                    line.append("AUTO PARK cancelled: park by hand");
                } else if (disabled() && endgameCued) {
                    line.append("AUTO PARK off (DISABLE_FORCED_PARK)");
                }
                break;
        }
    }

    private void clock(double s) {
        if (Double.isNaN(s) || Double.isInfinite(s)) {
            line.append("-:--");
            return;
        }
        double v = Math.max(0.0, s);
        int m = (int) (v / 60.0);
        line.append(m).append(':');
        double sec = v - 60.0 * m;
        if (sec < 10.0) {
            line.append('0');
        }
        GyroGuard.appendFixed(line, sec, 1);
    }

    /**
     * A robot stands on park spot {@code spot} ({@link ParkSpots#LOW}, MID, HIGH), from the autonomous TeleOp's world
     * tracks (AUTONOMY-BENCHMARK.md 2 item 3): the spot is marked blocked, so the chooser picks another spot in our
     * LOADING ZONE, and a drive to it farther than {@link #TAKEN_RETARGET_M} out re-targets the stall's way.
     */
    public void spotTaken(int spot, RobotState s, double tS) {
        chooser.markBlocked(spot, tS);
        if (state == State.DRIVING && spot == this.spot
                && StrictMath.hypot(s.xM - goalX, s.yM - goalY) > TAKEN_RETARGET_M) {
            retargetEvent = true;
            enter(State.RETARGET);
            backOffGoal(s);
        }
    }

    /**
     * The autonomous TeleOp drives this loop with the rule avoider on (AUTONOMOUS mode only; TeleOpDrive's gating).
     * While it is on, a stall close to the spot with the robot already partly in our LOADING ZONE is the avoider
     * holding us beside a robot: the park stays there (still in the zone) instead of backing out to re-target.
     */
    public void avoiderOn(double tS) {
        avoiderOnS = tS;
    }

    private boolean heldBeside(RobotState s, Alliance alliance, double tS) {
        return tS - avoiderOnS <= AVOIDER_FRESH_S && ParkSpots.partlyInZone(alliance, s.xM, s.yM)
                && StrictMath.hypot(s.xM - goalX, s.yM - goalY) <= TAKEN_RETARGET_M;
    }

    /** The forced park owns the drive, the lift, and the shovel this loop (it asks PARK from FORCED_PARK). */
    public boolean active() {
        return state == State.TAKEOVER || state == State.DRIVING || state == State.RETARGET || state == State.PARKED;
    }

    /** Parked and holding: fire is allowed again from the spot ({@code Requests.parkedAtSpot}). */
    public boolean parked() {
        return state == State.PARKED;
    }

    /** Intake and indexer off, no new gate turn (0:00.6 left). */
    public boolean intakeCut(double tS) {
        return !Double.isNaN(teleEndS) && teleEndS - tS <= INTAKE_CUT_S;
    }

    /** Every powered output 0 (0:00.3 left, G404). */
    public boolean outputsCut(double tS) {
        return !Double.isNaN(teleEndS) && teleEndS - tS <= ShotRules.END_STOP_MARGIN_S;
    }

    public State state() {
        return state;
    }

    public double teleEndS() {
        return teleEndS;
    }

    public double forcedStartS() {
        return forcedStartS;
    }

    public double cueStartS() {
        return cueStartS;
    }

    /** The p90 park time of the last guard run (s). */
    public double tParkS() {
        return tPark;
    }

    public int spot() {
        return spot;
    }

    public boolean cancelled() {
        return cancelled;
    }

    /** The endgame line for the Driver Station (empty: none). Valid until the next update. */
    public CharSequence line() {
        return line;
    }

    public double goalX() {
        return goalX;
    }

    public double goalY() {
        return goalY;
    }

    public double goalHeading() {
        return goalH;
    }

    public double forward() {
        return active() ? fwd : 0.0;
    }

    public double left() {
        return active() ? left : 0.0;
    }

    public double turn() {
        return active() ? turn : 0.0;
    }

    // events (one loop each)
    public boolean endgameEvent() {
        return endgameEvent;
    }

    public boolean parkNowEvent() {
        return parkNowEvent;
    }

    public boolean takeoverEvent() {
        return takeoverEvent;
    }

    public boolean parkedEvent() {
        return parkedEvent;
    }

    public boolean cancelEvent() {
        return cancelEvent;
    }

    public boolean retargetEvent() {
        return retargetEvent;
    }
}
