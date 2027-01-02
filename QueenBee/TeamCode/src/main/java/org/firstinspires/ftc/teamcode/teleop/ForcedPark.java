package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.drive.DriveToPose;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.localization.GyroGuard;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.shot.ShotRules;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The TeleOp endgame cue and forced park. <pre> teleEnd = 120 s after TeleOp START
 * forcedStart = teleEnd - END_STOP_MARGIN_S - PARK_MARGIN_TELE_S - the p90 park time ({@link ParkTimer}) cueStart =
 * forcedStart - PARK_CUE_LEAD_S </pre> The end cuts ({@link #intakeCut}, {@link #outputsCut}) are G404, not the park:
 * they hold in every state, also when the park is disabled or cancelled.
 */
public final class ForcedPark {
    /** Margin before the latest safe park start. */
    private static final double PARK_MARGIN_TELE_S = 1.5;
    /** PARK NOW cue this long before the takeover. */
    private static final double PARK_CUE_LEAD_S = 3.0;
    private static final double PARK_SETTLE_S = 0.3;

    /**
     * <ul>
     * <li>TAKEOVER: PARK asked; the shovel stows and the lift comes down (or its wait ends) before DRIVING.</li>
     * <li>RETARGET: stalled; the spot is marked blocked, a back-off, then the next spot.</li>
     * <li>PUSHING: a partner leaves no free spot; slowly sideways into the zone beside it ({@link ParkPush}).</li>
     * <li>UNAVAILABLE: no trusted pose; the cue only, until the pose returns while a park still fits. Standing in the zone
     * it is PARKED instead.</li>
     * <li>YIELD: a robot moves toward us or our spot: stop, step out of its path if the floor is free, hold, then park
     * again ({@link #robotSeen}).</li>
     * </ul> Code order is the log order: append only.
     */
    public enum State { OFF, ARMED, CUE, TAKEOVER, DRIVING, RETARGET, PARKED, STOPPED, UNAVAILABLE, PUSHING, YIELD }

    /**
     * A robot seen this fast is moving: about twice the speed a robot track calls still (0.08 m/s). A standing robot's
     * track reached 0.17 at the wall in the sim, hence YIELD_MOVE_M too. VERIFY.
     */
    public static final double YIELD_MPS = 0.15;
    /**
     * Its path closes the gap when within this long it comes beside us with less than this free: more than the camera and
     * pose errors together ({@link ParkSpots#BESIDE_GAP_M}).
     */
    private static final double YIELD_LOOK_S = 1.0;
    private static final double YIELD_REACH_M = 2.0 * StaticKeepOuts.HALF_SIDE_M + ParkSpots.BESIDE_GAP_M;
    /** The longest gap between two sightings of one approach (s). */
    private static final double YIELD_GAP_S = 0.1;
    /** How far the robot must really come before we move (m): in the sim a standing one's track drifted 0.04 at the
     * wall, a leaving one's 0.12 to 0.30. VERIFY */
    private static final double YIELD_MOVE_M = 0.08;
    /** The way is clear when no robot has closed on us this long (s). */
    private static final double YIELD_CLEAR_S = 0.5;
    /** The step out of its path (m). */
    private static final double YIELD_STEP_M = 0.3;

    public static final double TELE_LENGTH_S = 120.0;
    /** The endgame begins with this much left. */
    public static final double ENDGAME_LEFT_S = 60.0;
    /** Intake and indexer off from this much left. */
    public static final double INTAKE_CUT_S = 0.6;
    /** The takeover comes this much before {@code forcedStart}: one loop of slack. */
    public static final double GUARD_LEAD_S = 0.1;
    public static final double PARKED_TOL_M = 0.0381;
    public static final double PARKED_TOL_RAD = Math.toRadians(4.0);
    public static final double PARKED_SPEED_MPS = 0.0127;
    /** Bumped farther than this from the spot: drive back. */
    public static final double REPARK_M = 0.0762;
    /** Stalled: asked for at least this power, but slower than STALL_MPS for STALL_S. */
    public static final double STALL_POWER = 0.15;
    public static final double STALL_MPS = 0.05;
    public static final double STALL_S = 0.3;
    /** 4 in */
    public static final double BACK_OFF_M = 0.1016;
    /** Back-off time limit. */
    public static final double BACK_OFF_S = 1.0;
    /** A spot reported taken re-targets a drive only from farther out than this; close in, the park finishes. */
    public static final double TAKEN_RETARGET_M = 0.3;
    /** A robot this near (center to center) can hold us: the avoider lets us move only around or away (m). */
    public static final double HELD_NEAR_M = 0.8;
    /** With one that near, the takeover comes this much sooner, for the way around it (s). VERIFY */
    public static final double AROUND_S = 3.0;
    private static final double AROUND_STEP_M = 0.5;
    private static final double AROUND_GAIN_M = 0.1;
    /** {@link #avoiderOn} counts this long: its call comes after this loop's update. */
    public static final double AVOIDER_FRESH_S = 0.1;
    public static final double MAX_POWER = 0.8;
    public static final double STRAIGHT_IN_M = 0.30;
    public static final double DRIVE_TIMEOUT_S = 15.0;
    /** The drive command is ramped to 0 by this long before the outputs are cut: the chassis lags it (s). */
    public static final double STOP_LEAD_S = 0.15;
    /** A robot reported within its own side of the last report is the same one, still there (m, 18 in). */
    public static final double SAME_ROBOT_M = 18.0 * 0.0254;
    /** Another robot replaces the reported one only after that one is unseen this long (s). */
    private static final double GONE_S = 0.5;
    /** Flat against a field wall, a turn jams the corner into it: first this far off the wall (m), then the turn. */
    public static final double WALL_TURN_GAP_M = 0.05;
    /** Closer to the spot than this the turn never waits (m). */
    private static final double WALL_TURN_NEAR_M = 0.5;
    /** Against a wall before a turn, at least this much of the drive points off it. */
    private static final double WALL_OFF_SHARE = 0.2;
    /** The turn ramps to 0 over this long (s). */
    public static final double TURN_RAMP_S = 0.3;
    /** The longest TAKEOVER wait for the lift; then the park drives under the lift-up caps, around the HIVE (s). */
    public static final double LIFT_WAIT_S = 2.0;

    private final TuningView view;
    private final ParkTimer timer;
    private final ParkSpotChooser chooser;
    private final DriveToPose toPose;
    private final int slotDisable;
    private boolean benchOpMode;
    private final double[] pose = new double[3];
    private final StringBuilder line = new StringBuilder(64);

    private State state = State.OFF;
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
    private double approach;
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
    private boolean retargetEvent;
    private double avoiderOnS = Double.NEGATIVE_INFINITY;
    /** The last robot reported on a park spot. */
    private double takenX;
    private double takenY;
    private double takenAtS = Double.NEGATIVE_INFINITY;
    private boolean takenOpponent;
    private final ParkPush push = new ParkPush();
    private boolean replan;
    private double closingFromX = Double.NaN;
    private double closingFromY;
    private double nearX = Double.NaN;
    private double nearY;
    private boolean nearReported;
    private int arounds;
    private double aroundBestM = Double.POSITIVE_INFINITY;
    private double closingS = Double.NEGATIVE_INFINITY;

    public ForcedPark(TuningView view, ParkTimer timer, ParkSpotChooser chooser, DriveToPose toPose) {
        this.view = view;
        this.timer = timer;
        this.chooser = chooser;
        this.toPose = toPose;
        slotDisable = view.slotOf("Pit.DISABLE_FORCED_PARK", 0);
    }

    /**
     * QB Manual TeleOp, the test OpMode: nothing drives unordered, so never a forced park. For a match in MANUAL with
     * the park, QB TeleOp picks MANUAL in INIT.
     */
    public ForcedPark benchOpMode(boolean on) {
        benchOpMode = on;
        return this;
    }

    public boolean disabled() {
        return benchOpMode || slotDisable >= 0 && view.getBoolean(slotDisable);
    }

    /** A new OpMode. */
    public void reset() {
        state = State.OFF;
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
        takenAtS = Double.NEGATIVE_INFINITY;
        takenOpponent = false;
        push.clear();
        replan = false;
        closingFromX = Double.NaN;
        nearX = Double.NaN;
        arounds = 0;
        aroundBestM = Double.POSITIVE_INFINITY;
        closingS = Double.NEGATIVE_INFINITY;
        toPose.cancel();
        zero();
        clearEvents();
        line.setLength(0);
    }

    /** TeleOp START on the loop clock. */
    public void start(double tS) {
        teleEndS = tS + TELE_LENGTH_S;
    }

    /** Cancels the park for this match; only once 1:00 is left. */
    public boolean cancel(double tS) {
        if (cancelled || Double.isNaN(teleEndS) || teleEndS - tS > ENDGAME_LEFT_S) {
            return false;
        }
        cancelled = true;
        return true;
    }

    private void clearEvents() {
        endgameEvent = false;
        parkNowEvent = false;
        takeoverEvent = false;
        parkedEvent = false;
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

    public void update(RobotState s, Alliance alliance, int pickedPark, boolean poseKnown, double tS, double dtS) {
        // nobody reporting robots since the last loop: none is near
        if (!nearReported) {
            nearX = Double.NaN;
        }
        nearReported = false;
        clearEvents();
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
        // the park time is estimated again only until the takeover
        boolean choose = state == State.OFF || state == State.ARMED || state == State.CUE
                || state == State.UNAVAILABLE;
        if (choose && leftS <= ENDGAME_LEFT_S + PARK_CUE_LEAD_S) {
            chooser.choose(alliance, s.xM, s.yM, s.vxMPerS, s.vyMPerS, key, sup.liftM, liftUp, shovelOut,
                    flowerActive, pickedPark, tS);
            spot = chooser.spot();
            push.unpick(); // nothing moves yet: the side follows the latest sighting
            if (besideSeenPartner(tS)) {
                push.plan(alliance, takenX, takenY, s, spot);
                tPark = push.time(timer, s, key, sup.liftM, liftUp, shovelOut, flowerActive);
            } else if (spot != ParkSpotChooser.NONE) {
                push.clear();
                tPark = chooser.time() + (Double.isNaN(nearX) ? 0.0 : AROUND_S);
            } else if (pushable(tS)) {
                push.plan(alliance, takenX, takenY, s);
                tPark = push.time(timer, s, key, sup.liftM, liftUp, shovelOut, flowerActive);
            } else {
                tPark = fallbackTime(s, alliance, key, sup, liftUp, shovelOut, flowerActive);
            }
            forcedStartS = teleEndS - ShotRules.END_STOP_MARGIN_S - PARK_MARGIN_TELE_S - tPark;
            cueStartS = forcedStartS - PARK_CUE_LEAD_S;
        }
        // the cues fire in every state, also when disabled or cancelled
        if (!endgameCued && leftS <= ENDGAME_LEFT_S) {
            endgameCued = true;
            endgameEvent = true;
        }
        if (endgameCued && !parkNowCued && !Double.isNaN(cueStartS) && tS >= cueStartS) {
            parkNowCued = true;
            parkNowEvent = true;
        }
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
        if (state == State.OFF && leftS <= ENDGAME_LEFT_S) {
            enter(State.ARMED);
        } else if (state == State.ARMED && tS >= cueStartS) {
            enter(State.CUE);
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
        if (!poseKnown && active()) {
            // no pose-driven move on a bad pose
            toPose.cancel();
            if (!standingInZone(s, alliance)) {
                enter(State.UNAVAILABLE);
            } else if (state != State.PARKED) {
                enter(State.PARKED);
                parkedEvent = true;
            }
            buildLine(leftS);
            return;
        }
        switch (state) {
            case TAKEOVER: {
                if (spot != ParkSpotChooser.NONE && chooser.blocked(spot, tS)) {
                    chooser.choose(alliance, s.xM, s.yM, s.vxMPerS, s.vyMPerS, key, sup.liftM, liftUp, shovelOut,
                            flowerActive, pickedPark, tS);
                    spot = chooser.spot();
                }
                setGoal(alliance, s, tS);
                boolean liftOk = sup.lift == SuperState.Lift.DOWN || sup.ehLost || stateS >= LIFT_WAIT_S
                        || sup.rangeLatched(SuperState.Mech.LIFT) || sup.lift == SuperState.Lift.ZERO_UNKNOWN;
                boolean shovelOk = !Assists.shovelOut(sup);
                if (atSpot(s)) {
                    push.clear();
                    enter(State.PARKED);
                    parkedEvent = true;
                    driveGoal(s);
                } else if (liftOk && shovelOk) {
                    enter(State.DRIVING);
                    driveGoal(s);
                }
                break;
            }
            case DRIVING:
                if (replan) {
                    chooser.choose(alliance, s.xM, s.yM, s.vxMPerS, s.vyMPerS, key, sup.liftM, liftUp, shovelOut,
                            false, pickedPark, tS);
                    spot = chooser.spot();
                    push.clear();
                    setGoal(alliance, s, tS);
                    driveGoal(s);
                } else if (push.on() && push.nextLeg(s)) {
                    driveLeg(s);
                }
                if (push.on() && push.staged(s)) {
                    toPose.cancel();
                    enter(State.PUSHING);
                    push.begin();
                    stepPush(s, alliance, key, dt, leftS);
                    break;
                }
                stepDrive(s, key, dt, leftS);
                if (stalled(s, dt) && !heldBeside(s, alliance, tS)) {
                    if (!push.on() && !Double.isNaN(nearX) && tS - avoiderOnS <= AVOIDER_FRESH_S
                            && StrictMath.hypot(s.xM - goalX, s.yM - goalY) > HELD_NEAR_M) {
                        // held by a robot far from the spot, which is not blocked: step around it, then on
                        double toGo = StrictMath.hypot(s.xM - goalX, s.yM - goalY);
                        if (toGo < aroundBestM - AROUND_GAIN_M) {
                            aroundBestM = toGo;
                            arounds = 0;
                        }
                        // two tries to the spot's side, one to the other, then the spot is blocked after all: time is short
                        if (arounds < 3) {
                            enter(State.RETARGET);
                            stepAround(s, arounds++ < 2 ? 1.0 : -1.0);
                            break;
                        }
                    }
                    arounds = 0;
                    aroundBestM = Double.POSITIVE_INFINITY;
                    chooser.markBlocked(spot, tS);
                    if (push.on() && tS - takenAtS >= GONE_S) {
                        // blocked beside a partner we no longer see: it is not where we think, so a spot again
                        push.clear();
                        takenAtS = Double.NEGATIVE_INFINITY;
                    } else if (push.on()) {
                        push.widen();
                    }
                    retargetEvent = true;
                    enter(State.RETARGET);
                    backOffGoal(s);
                    break;
                }
                if (!push.on() && settled(s, dt)) {
                    enter(State.PARKED);
                    parkedEvent = true;
                }
                break;
            case PUSHING:
                stepPush(s, alliance, key, dt, leftS);
                break;
            case RETARGET:
                stepDrive(s, key, dt, leftS);
                // seen on the way with no spot free: straight to its side, no back-off
                boolean goBeside = !push.on() && pushable(tS) && chooser.allBlocked(tS);
                if (goBeside || toPose.done() || stateS >= BACK_OFF_S) {
                    if (!push.on() || replan) {
                        chooser.choose(alliance, s.xM, s.yM, s.vxMPerS, s.vyMPerS, key, sup.liftM, liftUp, shovelOut,
                                false, pickedPark, tS);
                        spot = chooser.spot();
                    }
                    setGoal(alliance, s, tS);
                    enter(State.DRIVING);
                    driveGoal(s);
                }
                break;
            case YIELD: {
                stepDrive(s, key, dt, leftS);
                boolean clear = tS - closingS >= YIELD_CLEAR_S;
                boolean in = standingInZone(s, alliance);
                // out of the zone, PARK comes first once only the way back is left
                boolean must = !in && leftS <= parkAgainLeftS(s, alliance, key, sup, liftUp, shovelOut, flowerActive);
                if (clear && !in || must || clear && leftS > parkAgainLeftS(s, alliance, key, sup, liftUp, shovelOut,
                        flowerActive)) {
                    chooser.unblock(); // the reports mark a spot again if a robot is still on it
                    takenAtS = Double.NEGATIVE_INFINITY;
                    chooser.choose(alliance, s.xM, s.yM, s.vxMPerS, s.vyMPerS, key, sup.liftM, liftUp, shovelOut,
                            false, pickedPark, tS);
                    spot = chooser.spot();
                    setGoal(alliance, s, tS);
                    enter(State.DRIVING);
                    driveGoal(s);
                }
                break;
            }
            case PARKED:
                stepDrive(s, key, dt, leftS);
                if (push.on()) {
                    break; // one push only: never back at the partner
                }
                if (StrictMath.hypot(s.xM - goalX, s.yM - goalY) > REPARK_M) {
                    enter(State.DRIVING);
                    driveGoal(s);
                }
                break;
            default:
                break;
        }
        buildLine(leftS);
    }

    /** The robots on the field, every loop: remembers the nearest one that can hold us where we are (x, y). */
    public void robotsAt(WorldView w, double x, double y) {
        nearReported = true;
        nearX = Double.NaN;
        double near = HELD_NEAR_M;
        for (int i = 0; i < w.robotCount(); i++) {
            double d = StrictMath.hypot(w.robotXM(i) - x, w.robotYM(i) - y);
            if (d < near) {
                near = d;
                nearX = w.robotXM(i);
                nearY = w.robotYM(i);
            }
        }
    }

    /**
     * A robot seen at (x, y) moving at (vx, vy), field frame. One whose path closes on us, or on where we are headed,
     * makes the park give way.
     */
    public void robotSeen(double x, double y, double vx, double vy, WorldView others, Alliance alliance, RobotState s,
                          double tS) {
        if (!(state == State.DRIVING || state == State.RETARGET || state == State.PUSHING || state == State.PARKED
                || state == State.YIELD) || !(StrictMath.hypot(vx, vy) >= YIELD_MPS)) {
            return;
        }
        boolean us = closes(x, y, vx, vy, s.xM, s.yM);
        if (!us && (state == State.PARKED || !closes(x, y, vx, vy, goalX, goalY))) {
            return;
        }
        if (tS - closingS > YIELD_GAP_S || Double.isNaN(closingFromX)) {
            closingFromX = x;
            closingFromY = y;
        }
        closingS = tS;
        if (state == State.YIELD || StrictMath.hypot(x - closingFromX, y - closingFromY) < YIELD_MOVE_M
                || teleEndS - tS <= ShotRules.END_STOP_MARGIN_S + PARK_MARGIN_TELE_S) {
            return;
        }
        push.clear();
        takenAtS = Double.NEGATIVE_INFINITY;
        double holdX = s.xM;
        double holdY = s.yM;
        if (us) {
            double v = StrictMath.hypot(vx, vy);
            double side = -vy * (s.xM - x) + vx * (s.yM - y) < 0.0 ? -1.0 : 1.0;
            double awayX = s.xM - side * vy / v * YIELD_STEP_M;
            double awayY = s.yM + side * vx / v * YIELD_STEP_M;
            // only with a trusted pose, onto free floor, and never out of the zone from a park
            if (s.poseValid && s.loc.trust != Trust.LOST && stepClear(s.xM, s.yM, awayX, awayY, others)
                    && (!ParkSpots.partlyInZone(alliance, s.xM, s.yM)
                    || ParkSpots.partlyInZone(alliance, awayX, awayY))) {
                holdX = awayX;
                holdY = awayY;
            }
        }
        toPose.setGoal(holdX, holdY, s.headingRad, Double.NaN, 0.0, PARKED_TOL_M, PARKED_TOL_RAD, DRIVE_TIMEOUT_S,
                MAX_POWER);
        enter(State.YIELD);
    }

    /** The straight step clears the walls, the HIVE, the FLOWERs, and every tracked robot. */
    private static boolean stepClear(double x0, double y0, double x1, double y1, WorldView others) {
        if (!StaticKeepOuts.insideField(x1, y1, StaticKeepOuts.HALF_SIDE_M)
                || StaticKeepOuts.segmentHitsHive(x0, y0, x1, y1, StaticKeepOuts.HALF_DIAGONAL_M)) {
            return false;
        }
        for (int f = 0; f < WorldView.FLOWERS; f++) {
            if (nears(x0, y0, x1, y1, StaticKeepOuts.flowerX(f), StaticKeepOuts.flowerY(f),
                    StaticKeepOuts.HALF_DIAGONAL_M + FieldConfig.FLOWER_RING_RADIUS_M)) {
                return false;
            }
        }
        for (int i = Math.min(others.robotCount(), WorldView.MAX_ROBOTS) - 1; i >= 0; i--) {
            if (nears(x0, y0, x1, y1, others.robotXM(i), others.robotYM(i), YIELD_REACH_M)) {
                return false;
            }
        }
        return true;
    }

    /** The step from (x0, y0) to (x1, y1) gets within {@code reach} of (px, py), closer than it starts. */
    private static boolean nears(double x0, double y0, double x1, double y1, double px, double py, double reach) {
        double dx = x1 - x0;
        double dy = y1 - y0;
        double t = Math.max(0.0, Math.min(1.0, ((px - x0) * dx + (py - y0) * dy) / (dx * dx + dy * dy)));
        double d = StrictMath.hypot(x0 + t * dx - px, y0 + t * dy - py);
        return d < reach && d < StrictMath.hypot(x0 - px, y0 - py) - 1e-6;
    }

    /** The robot at (x, y) moving at (vx, vy) comes within reach of (px, py) within the look-ahead. */
    private static boolean closes(double x, double y, double vx, double vy, double px, double py) {
        double toward = vx * (px - x) + vy * (py - y);
        if (!(toward > 0.0)) {
            return false;
        }
        double t = Math.min(YIELD_LOOK_S, toward / (vx * vx + vy * vy));
        return Math.max(Math.abs(x + vx * t - px), Math.abs(y + vy * t - py)) < YIELD_REACH_M;
    }

    /** With this much left, a robot at rest out of the zone has to start back now (s). */
    private double parkAgainLeftS(RobotState s, Alliance alliance, double key, SuperState sup, boolean liftUp,
                                  boolean shovelOut, boolean flowerActive) {
        return ShotRules.END_STOP_MARGIN_S + PARK_MARGIN_TELE_S
                + fallbackTime(s, alliance, key, sup, liftUp, shovelOut, flowerActive);
    }

    private double fallbackTime(RobotState s, Alliance alliance, double key, SuperState sup, boolean liftUp,
                                boolean shovelOut, boolean flowerActive) {
        ParkSpots.fallback(alliance, pose);
        return timer.pTime(s.xM, s.yM, s.vxMPerS, s.vyMPerS, pose[0], pose[1], key, sup.liftM, liftUp, shovelOut,
                flowerActive);
    }

    /** A robot that may be pushed (not an opponent) stands in the zone. */
    private boolean pushable(double tS) {
        return !takenOpponent && (push.on() || tS - takenAtS < ParkSpotChooser.BLOCK_HOLD_S);
    }

    /** The free low or high spot is next to a partner: the straight way in would cut across its front. */
    private boolean besideSeenPartner(double tS) {
        return (spot == ParkSpots.LOW || spot == ParkSpots.HIGH) && !takenOpponent
                && tS - takenAtS < ParkSpotChooser.BLOCK_HOLD_S;
    }

    private void setGoal(Alliance alliance, RobotState s, double tS) {
        replan = false;
        approach = ParkSpots.approachRad(alliance);
        if (spot == ParkSpotChooser.NONE && pushable(tS) || besideSeenPartner(tS)) {
            push.plan(alliance, takenX, takenY, s, spot);
            goalX = push.goalX();
            goalY = push.goalY();
            goalH = push.goalH();
            return;
        }
        push.clear();
        if (spot != ParkSpotChooser.NONE) {
            ParkSpots.pose(alliance, spot, chooser.headingIdx(), pose);
        } else if (tS - takenAtS < ParkSpotChooser.BLOCK_HOLD_S) {
            ParkSpots.beside(alliance, takenX, takenY, s.yM, s.headingRad, pose);
        } else {
            ParkSpots.fallback(alliance, pose);
        }
        goalX = pose[0];
        goalY = pose[1];
        goalH = pose[2];
    }

    private void driveLeg(RobotState s) {
        // the approach along the leg itself: braking allows for the chassis lag
        toPose.setGoal(push.wayX(), push.wayY(), goalH,
                StrictMath.atan2(push.wayY() - s.yM, push.wayX() - s.xM), 0.0, 0.02, PARKED_TOL_RAD, DRIVE_TIMEOUT_S,
                push.leg() == ParkPush.LANE ? ParkPush.LANE_POWER : MAX_POWER);
    }

    /** The push, then the hold where it ended: on the spot, or as far in as the partner let us. */
    private void stepPush(RobotState s, Alliance alliance, double key, double dt, double leftS) {
        push.step(s, dt);
        double c = StrictMath.cos(s.headingRad);
        double sn = StrictMath.sin(s.headingRad);
        fwd = c * push.powerX() + sn * push.powerY();
        left = -sn * push.powerX() + c * push.powerY();
        turn = push.turn();
        endCap(key, leftS);
        if (push.done() && ParkSpots.partlyInZone(alliance, s.xM, s.yM)) {
            if (!push.reached()) {
                goalX = s.xM;
                goalY = s.yM;
                goalH = s.headingRad;
            }
            toPose.setGoal(goalX, goalY, goalH, Double.NaN, 0.0, PARKED_TOL_M, PARKED_TOL_RAD, DRIVE_TIMEOUT_S,
                    ParkPush.HOLD_POWER);
            enter(State.PARKED);
            parkedEvent = true;
        }
    }

    private void driveGoal(RobotState s) {
        if (push.on()) {
            push.nextLeg(s);
            driveLeg(s);
            return;
        }
        toPose.setGoal(goalX, goalY, goalH, approach, STRAIGHT_IN_M, PARKED_TOL_M, PARKED_TOL_RAD, DRIVE_TIMEOUT_S,
                MAX_POWER);
    }

    private void backOffGoal(RobotState s) {
        double dx = toPose.goalX() - s.xM;
        double dy = toPose.goalY() - s.yM;
        double d = StrictMath.hypot(dx, dy);
        double ux = d > 1e-6 ? dx / d : StrictMath.cos(s.headingRad);
        double uy = d > 1e-6 ? dy / d : StrictMath.sin(s.headingRad);
        toPose.setGoal(s.xM - ux * BACK_OFF_M, s.yM - uy * BACK_OFF_M, s.headingRad, Double.NaN, 0.0, 0.02,
                Math.toRadians(10.0), BACK_OFF_S, 0.5);
    }

    private void stepDrive(RobotState s, double key, double dt, double leftS) {
        toPose.step(s.xM, s.yM, s.headingRad, s.vxMPerS, s.vyMPerS, key, dt);
        fwd = toPose.forward();
        left = toPose.left();
        turn = toPose.turn();
        if (state == State.DRIVING) {
            leaveWall(s);
        }
        if (push.on() && (state == State.DRIVING || state == State.RETARGET)) {
            capWallward(s);
        }
        endCap(key, leftS);
    }

    /** Against a field wall, far from the spot, and not at its heading: off the wall first, and the turn waits. */
    private void leaveWall(RobotState s) {
        if (!(StrictMath.hypot(goalX - s.xM, goalY - s.yM) > WALL_TURN_NEAR_M)
                || Math.abs(FieldFrames.wrapRad(goalH - s.headingRad)) <= PARKED_TOL_RAD) {
            return;
        }
        double c = StrictMath.cos(s.headingRad);
        double sn = StrictMath.sin(s.headingRad);
        double near = StaticKeepOuts.HALF_SIDE_M * (Math.abs(c) + Math.abs(sn)) + WALL_TURN_GAP_M;
        double px = c * fwd - sn * left;
        double py = sn * fwd + c * left;
        double off = WALL_OFF_SHARE * StrictMath.hypot(px, py);
        double lo = FieldFrames.WALL_LOW_M + near;
        double hi = FieldFrames.WALL_HIGH_M - near;
        boolean atX = s.xM < lo || s.xM > hi;
        boolean atY = s.yM < lo || s.yM > hi;
        if (!atX && !atY) {
            return;
        }
        if (atX) {
            px = s.xM < lo ? Math.max(px, off) : Math.min(px, -off);
        }
        if (atY) {
            py = s.yM < lo ? Math.max(py, off) : Math.min(py, -off);
        }
        fwd = c * px + sn * py;
        left = -sn * px + c * py;
        turn = 0.0;
    }

    /** Takes the power toward the wall above {@link ParkPush#wallwardCap} off the command. */
    private void capWallward(RobotState s) {
        double ux = StrictMath.cos(approach - s.headingRad);
        double uy = StrictMath.sin(approach - s.headingRad);
        double over = fwd * ux + left * uy - push.wallwardCap(s);
        if (over > 0.0) {
            fwd -= over * ux;
            left -= over * uy;
        }
    }

    private void endCap(double key, double leftS) {
        // G404: never faster than the robot can still brake from before the end, even short of the spot
        double brakeS = Math.max(0.0, leftS - ShotRules.END_STOP_MARGIN_S - STOP_LEAD_S);
        double cap = timer.accel(key) * brakeS / AccelCaps.FULL_POWER_SPEED_MPS;
        double n = StrictMath.hypot(fwd, left);
        if (n > cap) {
            fwd *= cap / n;
            left *= cap / n;
        }
        double turnCap = DriveToPose.MAX_TURN * brakeS / TURN_RAMP_S;
        turn = Math.max(-turnCap, Math.min(turnCap, turn));
    }

    /**
     * Standing in the zone: the PARK counts. With the position lost the robot stays there at zero power; the sticks back
     * this late could still have it moving at 0:00.
     */
    private static boolean standingInZone(RobotState s, Alliance alliance) {
        return ParkSpots.partlyInZone(alliance, s.xM, s.yM)
                && StrictMath.hypot(s.vxMPerS, s.vyMPerS) < STALL_MPS;
    }

    private boolean stalled(RobotState s, double dt) {
        double cmd = StrictMath.hypot(fwd, left);
        double v = StrictMath.hypot(s.vxMPerS, s.vyMPerS);
        if (cmd >= STALL_POWER && !(v >= STALL_MPS)) {
            stallS += dt;
        } else {
            stallS = 0.0;
        }
        return stallS >= STALL_S;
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
        return settleS >= PARK_SETTLE_S;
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
            case PUSHING:
                line.append(push.done() ? "AUTO PARK: blocked by a robot" : "AUTO PARK: pushing in");
                break;
            case PARKED:
                line.append("AUTO PARK: parked");
                break;
            case YIELD:
                line.append("AUTO PARK: giving a robot way");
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
                    line.append(benchOpMode ? "AUTO PARK off in QB Manual: park by hand"
                            : "AUTO PARK off (DISABLE_FORCED_PARK)");
                }
                break;
        }
    }

    private void clock(double s) {
        if (!Double.isFinite(s)) {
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

    /** The endgame is on and the outputs are not cut yet: a robot on a park spot matters. */
    public boolean watching() {
        return state != State.OFF && state != State.STOPPED;
    }

    /**
     * A robot at (x, y) is seen on park spot {@code spot}: marks it blocked and re-targets a drive to it.
     * @param opponent never pushed: the park stands beside it
     */
    public void spotTaken(int spot, double x, double y, boolean opponent, RobotState s, double tS) {
        chooser.markBlocked(spot, tS);
        boolean same = StrictMath.hypot(x - takenX, y - takenY) <= SAME_ROBOT_M;
        double unseenS = tS - takenAtS;
        // two tracks of opponents in one loop (one robot split in two, or two robots): stay clear of the nearer one
        boolean again = opponent && takenOpponent && tS == takenAtS;
        boolean farther = again && Math.abs(y - s.yM) >= Math.abs(takenY - s.yM);
        if ((same || unseenS >= GONE_S || again) && !farther) {
            // once driving, the first look, from farthest out, is the best: close in the camera sees only a part
            if (!same || !active() || unseenS >= ParkSpotChooser.BLOCK_HOLD_S && !push.on()) {
                takenX = x;
                takenY = y;
            }
            if (active() && same) {
                push.refine(x, y, s, tS);
                if (push.wrongSide()) {
                    takenY = push.partnerFieldY();
                }
            }
            replan |= push.on() && active() && (!same || opponent && !takenOpponent || push.wrongSide());
            if (state == State.PUSHING && same && opponent) {
                enter(State.DRIVING); // an opponent after all: off it
                replan = true;
            }
            // one robot seen twice, or its opponent track dropped: a second report never makes it pushable
            takenOpponent = opponent || same && takenOpponent;
            takenAtS = tS;
        }
        // on the way in beside that robot already: no back-off
        if (state == State.DRIVING && spot == this.spot && !push.on()
                && StrictMath.hypot(s.xM - goalX, s.yM - goalY) > TAKEN_RETARGET_M) {
            retargetEvent = true;
            enter(State.RETARGET);
            backOffGoal(s);
        }
    }

    /**
     * The autonomous TeleOp drives this loop with the rule avoider on. Then a stall close to the spot, already partly
     * in our LOADING ZONE, is the avoider holding us beside a robot: the park stays there instead of re-targeting.
     */
    public void avoiderOn(double tS) {
        avoiderOnS = tS;
    }

    /** A step past the near robot on the spot's side, leaning away: the avoider holds any move toward it. */
    private void stepAround(RobotState s, double turnSide) {
        double d = Math.max(1e-6, StrictMath.hypot(s.xM - nearX, s.yM - nearY));
        double ax = (s.xM - nearX) / d;
        double ay = (s.yM - nearY) / d;
        double side = -ay * (goalX - s.xM) + ax * (goalY - s.yM) >= 0.0 ? turnSide : -turnSide;
        double ux = -ay * side + 0.4 * ax;
        double uy = ax * side + 0.4 * ay;
        double un = StrictMath.hypot(ux, uy);
        toPose.setGoal(s.xM + ux / un * AROUND_STEP_M, s.yM + uy / un * AROUND_STEP_M, s.headingRad, Double.NaN, 0.0,
                0.05, Math.toRadians(10.0), BACK_OFF_S, MAX_POWER);
    }

    private boolean heldBeside(RobotState s, Alliance alliance, double tS) {
        return !push.on() && tS - avoiderOnS <= AVOIDER_FRESH_S && ParkSpots.partlyInZone(alliance, s.xM, s.yM)
                && StrictMath.hypot(s.xM - goalX, s.yM - goalY) <= TAKEN_RETARGET_M;
    }

    /** The forced park owns the drive, the lift, and the shovel this loop. */
    public boolean active() {
        return state == State.TAKEOVER || state == State.DRIVING || state == State.RETARGET || state == State.PARKED
                || state == State.PUSHING || state == State.YIELD;
    }

    /** Lining up beside a partner or pushing it: the avoider must not hold the drive off. */
    public boolean besidePartner(RobotState s) {
        return active() && push.near(s);
    }

    public boolean parked() {
        return state == State.PARKED;
    }

    /** Intake and indexer off, no new gate turn. */
    public boolean intakeCut(double tS) {
        return !Double.isNaN(teleEndS) && teleEndS - tS <= INTAKE_CUT_S;
    }

    /** Every powered output 0 (G404). */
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

    public double tParkS() {
        return tPark;
    }

    public int spot() {
        return spot;
    }

    public boolean cancelled() {
        return cancelled;
    }

    /** The endgame line for the Driver Station (empty: none), valid until the next update. */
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

    public boolean retargetEvent() {
        return retargetEvent;
    }
}
