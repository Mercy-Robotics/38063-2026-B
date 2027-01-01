package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.drive.DriveToPose;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;

/**
 * The park when a partner leaves no spot free: into the lane on its roomier side, then slowly sideways to Plow or
 * Phigh, which moves the partner only as far as our footprint needs. Planned for RED, flipped for BLUE. SI.
 */
final class ParkPush {
    /** Sideways speed, contact included (m/s). */
    static final double PUSH_MPS = 0.22;
    /** The most drive power while pushing. */
    static final double PUSH_MAX_POWER = 0.4;
    /** The power climbs this fast while the robot is much slower than asked, and drops this fast near the speed (per s). */
    private static final double POWER_RISE_PER_S = 0.8;
    private static final double POWER_FALL_PER_S = 4.0;
    /** Faster than this the push lets go (m/s). */
    private static final double LET_GO_MPS = 0.3;
    /** No {@link #PROGRESS_M} of progress for this long: the partner does not move (s). */
    static final double NO_PROGRESS_S = 0.7;
    private static final double PROGRESS_M = 0.01;
    /** The longest push, under the 3 s of a PIN (G421) (s). */
    static final double PUSH_MAX_S = 2.5;
    private static final double REACHED_M = 0.02;
    /** The most power that holds the place after the push: the push speed on a free floor. */
    static final double HOLD_POWER = DriveToPose.KS_POWER + PUSH_MPS / AccelCaps.FULL_POWER_SPEED_MPS;
    /** Partners closer to the zone's middle than this count as centered: the nearer side wins (m). */
    static final double TIE_M = 0.03;
    /** The lane's gap to the partner, more than the camera and pose errors together (m). */
    static final double LANE_GAP_M = 0.11;
    /** A lane that stalls is moved out by one gap, up to this gap (m). */
    private static final double LANE_GAP_MAX_M = 0.22;
    /** The power in the lane. */
    static final double LANE_POWER = 0.5;
    /** The gap when passing in front of the partner (m). */
    private static final double FRONT_GAP_M = 0.15;
    /** On a free spot: the gap left to the partner, and the most the spot moves out for it (m). */
    private static final double FREE_GAP_M = 0.04;
    private static final double FREE_SHIFT_MAX_M = 0.08;
    private static final double LANE_HEADING_RAD = Math.toRadians(8.0);
    private static final double STAGED_M = 0.03;
    /** The push starts this far short of the lane's end, already in the zone: it finishes the way in too (m). */
    private static final double STAGED_SHORT_M = 0.12;
    private static final double STAGED_MPS = 0.35;
    /** Brake first when rolling at the partner too fast to stop short of it at this rate (m/s^2). */
    private static final double BRAKE_MPS2 = 1.7;
    /** In front of the partner: the speed limit's braking rate (m/s^2) and the gap it stops at (m). */
    private static final double CREEP_MPS2 = 0.8;
    private static final double FRONT_STOP_M = 0.08;
    /** Partner reports from farther than this refine the lane, each by this share. */
    private static final double REFINE_M = 0.7;
    private static final double REFINE_SHARE = 0.1;
    private static final double REFINE_STEP_M = 0.04;
    /** The other side must stay the roomier one for this long: one bad look does not switch sides (s). */
    private static final double SWITCH_S = 0.5;
    private static final double SIDE_POWER_X = 0.15;
    private static final double MAX_TURN = 0.3;
    /** Within this distance of the partner the drive is ours, not the avoider's (m). */
    private static final double NEAR_M = 1.0;
    private static final double PARTNER_HALF_M = 0.5 * 18.0 * 0.0254;
    /** Center to center when touching side to side (m). */
    private static final double REACH_M = PARTNER_HALF_M + StaticKeepOuts.HALF_SIDE_M;

    /** The way in: out from the wall, across to the lane's mouth, down the lane. */
    static final int OUT = 0;
    static final int MOUTH = 1;
    static final int LANE = 2;

    private final double[] pose = new double[3];
    private boolean on;
    private Alliance alliance = Alliance.RED;
    private int side = ParkSpotChooser.NONE;
    private double gap = LANE_GAP_M;
    private int leg = -1;
    // RED frame
    private double partnerX;
    private double partnerY;
    private double seenY;
    private double rightSideS;
    private double lookS;
    private double mouthX;
    private double laneX;
    private double laneY;
    // field frame
    private double goalX;
    private double goalY;
    private double goalH;
    private double wayX;
    private double wayY;
    // the push
    private double boost;
    private double best;
    private double noProgressS;
    private double pushS;
    private boolean done;
    private boolean reached;
    private double powerX;
    private double powerY;
    private double turn;

    void clear() {
        on = false;
        side = ParkSpotChooser.NONE;
        gap = LANE_GAP_M;
        leg = -1;
        done = false;
        reached = false;
    }

    /** The next plan picks its side afresh. */
    void unpick() {
        side = ParkSpotChooser.NONE;
    }

    /** Plans the way in beside a robot at (px, py); a side once picked stays unless the other is clearly roomier. */
    void plan(Alliance a, double px, double py, RobotState s) {
        plan(a, px, py, s, ParkSpotChooser.NONE);
    }

    /** The same, or to the free spot {@code freeSpot} (LOW or HIGH) beside that robot, without a push. */
    void plan(Alliance a, double px, double py, RobotState s, int freeSpot) {
        boolean blue = a == Alliance.BLUE;
        alliance = a;
        partnerX = red(px);
        partnerY = red(py);
        seenY = partnerY;
        rightSideS = Double.NaN;
        double off = offMiddle(partnerY);
        int roomier = off > 0.0 ? ParkSpots.LOW : ParkSpots.HIGH;
        if (freeSpot != ParkSpotChooser.NONE) {
            side = freeSpot;
        } else if (side == ParkSpotChooser.NONE) {
            side = Math.abs(off) > TIE_M ? roomier : red(s.yM) < partnerY ? ParkSpots.LOW : ParkSpots.HIGH;
        } else if (Math.abs(off) > 2.0 * TIE_M) {
            side = roomier;
        }
        double c = StrictMath.cos(s.headingRad);
        ParkSpots.pose(a, side, (blue ? -c : c) >= 0.0 ? 0 : 1, pose);
        goalX = pose[0];
        goalY = pose[1];
        goalH = pose[2];
        laneX = red(goalX);
        if (freeSpot != ParkSpotChooser.NONE) {
            double most = REACH_M + FREE_GAP_M;
            double y = red(goalY);
            goalY = red(side == ParkSpots.LOW ? Math.max(y - FREE_SHIFT_MAX_M, Math.min(y, partnerY - most))
                    : Math.min(y + FREE_SHIFT_MAX_M, Math.max(y, partnerY + most)));
        }
        setLaneY();
        mouthX = Math.max(laneX + ForcedPark.STRAIGHT_IN_M, partnerX + REACH_M + FRONT_GAP_M);
        on = true;
        leg = -1;
        done = false;
        reached = false;
    }

    private void setLaneY() {
        double half = StaticKeepOuts.HALF_SIDE_M;
        double apart = REACH_M + gap;
        double spotY = red(goalY);
        laneY = side == ParkSpots.LOW ? Math.max(FieldFrames.WALL_LOW_M + half, Math.min(spotY, partnerY - apart))
                : Math.min(FieldFrames.WALL_HIGH_M - half, Math.max(spotY, partnerY + apart));
    }

    /** How far a RED-frame y is above the zone's middle (m). */
    private static double offMiddle(double y) {
        return y - 0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M);
    }

    /** The partner moved: the other side is the roomier one by more than the camera and pose errors. */
    boolean wrongSide() {
        return on && lookS - rightSideS >= SWITCH_S;
    }

    /** One more look at the same partner on the way in: averaged in, and the lane follows until we are in it. */
    void refine(double px, double py, RobotState s, double tS) {
        double d = StrictMath.hypot(px - s.xM, py - s.yM);
        if (!on || d < REFINE_M || leg == LANE && d < NEAR_M) {
            return;
        }
        seenY += REFINE_SHARE * (red(py) - seenY);
        if (d >= NEAR_M) {
            lookS = tS; // closer in, the looks are too far off to switch sides
        }
        if (Double.isNaN(rightSideS) || (side == ParkSpots.LOW ? -1.0 : 1.0) * offMiddle(seenY) <= LANE_GAP_M) {
            rightSideS = tS;
        }
        if (leg != LANE && Math.abs(seenY - partnerY) > REFINE_STEP_M) {
            partnerY = seenY;
            setLaneY();
            leg = -1;
        }
    }

    double partnerFieldY() {
        return red(seenY);
    }

    private double red(double v) {
        return alliance == Alliance.BLUE ? FieldFrames.SIZE_M - v : v;
    }

    /** Moves on to the next leg when it is clear of the partner; true when the waypoint changed. */
    boolean nextLeg(RobotState s) {
        double x = red(s.xM);
        double y = red(s.yM);
        int next = OUT;
        double vToWall = alliance == Alliance.BLUE ? s.vxMPerS : -s.vxMPerS;
        boolean closing = vToWall > 0.0 && Math.abs(y - partnerY) < REACH_M
                && x - partnerX - REACH_M < vToWall * vToWall / (2.0 * BRAKE_MPS2);
        if (closing) {
            next = OUT;
        } else if (Math.abs(FieldFrames.wrapRad(s.headingRad - goalH)) <= LANE_HEADING_RAD && clear(x, y, laneX, laneY)) {
            next = LANE;
        } else if (clear(x, y, mouthX, laneY)) {
            next = MOUTH;
        }
        if (next <= leg) {
            return false;
        }
        leg = next;
        wayX = red(leg == LANE ? laneX : mouthX);
        wayY = leg == OUT ? s.yM : red(laneY);
        return true;
    }

    private boolean clear(double x0, double y0, double x1, double y1) {
        double r = REACH_M + 0.5 * gap;
        return !ParkTimer.segmentHitsBox(x0, y0, x1, y1, partnerX - r, partnerY - r, partnerX + r, partnerY + r);
    }

    /** Lined up in the lane and slow: the push may start. */
    boolean staged(RobotState s) {
        return leg == LANE && red(s.xM) - laneX <= STAGED_SHORT_M && Math.abs(s.yM - wayY) <= STAGED_M
                && Math.abs(FieldFrames.wrapRad(s.headingRad - goalH)) <= LANE_HEADING_RAD
                && StrictMath.hypot(s.vxMPerS, s.vyMPerS) <= STAGED_MPS;
    }

    /** The most power toward the wall now (1: no limit): in front of the partner the robot can always stop short. */
    double wallwardCap(RobotState s) {
        double ahead = red(s.xM) - partnerX - REACH_M;
        if (leg == LANE || Math.abs(red(s.yM) - partnerY) >= REACH_M + 0.5 * gap || ahead < -REACH_M) {
            return 1.0;
        }
        double room = Math.max(0.0, ahead - FRONT_STOP_M);
        return Math.min(1.0, StrictMath.sqrt(2.0 * CREEP_MPS2 * room) / AccelCaps.FULL_POWER_SPEED_MPS);
    }

    /** The lane was blocked: plan the next one farther from the partner. */
    void widen() {
        gap = Math.min(LANE_GAP_MAX_M, gap + LANE_GAP_M);
    }

    void begin() {
        boost = 0.0;
        best = Double.POSITIVE_INFINITY;
        noProgressS = 0.0;
        pushS = 0.0;
        done = false;
        reached = false;
    }

    /** One loop of the push; field-frame powers. The power rises only while the robot is slower than asked. */
    void step(RobotState s, double dt) {
        powerX = 0.0;
        powerY = 0.0;
        turn = 0.0;
        double left = Math.abs(goalY - s.yM);
        if (left < best - PROGRESS_M) {
            best = left;
            noProgressS = 0.0;
        } else {
            noProgressS += dt;
        }
        pushS += dt;
        reached |= left <= REACHED_M;
        done |= reached || noProgressS >= NO_PROGRESS_S || pushS >= PUSH_MAX_S;
        if (done) {
            return;
        }
        double dir = Math.signum(goalY - s.yM);
        double v = s.vyMPerS * dir;
        double want = Math.min(PUSH_MPS, DriveToPose.KP_POS * left);
        if (!(v >= 0.5 * want)) {
            boost += POWER_RISE_PER_S * dt;
        } else if (v > 0.8 * want) {
            boost = Math.max(0.0, boost - POWER_FALL_PER_S * dt);
        }
        double full = AccelCaps.FULL_POWER_SPEED_MPS;
        double base = DriveToPose.KS_POWER + want / full;
        boost = Math.min(boost, PUSH_MAX_POWER - base);
        powerY = v <= LET_GO_MPS ? dir * (base + boost) : 0.0; // an unknown speed also lets go
        powerX = clamp(DriveToPose.KP_POS * (goalX - s.xM) / full, SIDE_POWER_X);
        double n = StrictMath.hypot(powerX, powerY);
        if (n > PUSH_MAX_POWER) {
            powerX *= PUSH_MAX_POWER / n;
            powerY *= PUSH_MAX_POWER / n;
        }
        turn = clamp(DriveToPose.KP_HEADING * FieldFrames.wrapRad(goalH - s.headingRad), MAX_TURN);
    }

    private static double clamp(double v, double most) {
        return Math.max(-most, Math.min(most, v));
    }

    /** The p90 time of the whole park (s). */
    double time(ParkTimer timer, RobotState s, double liftKey, double liftM, boolean liftUp, boolean shovelOut,
                boolean flowerActive) {
        double t = timer.pTime(s.xM, s.yM, s.vxMPerS, s.vyMPerS, red(mouthX), red(laneY), liftKey, liftM, liftUp,
                shovelOut, flowerActive);
        double lane = (mouthX - laneX) / (LANE_POWER * AccelCaps.FULL_POWER_SPEED_MPS) + ParkTimer.PARK_SETTLE_S;
        return t + ParkTimer.TIME_P90_FACTOR * lane + Math.abs(red(goalY) - laneY) / PUSH_MPS + NO_PROGRESS_S;
    }

    boolean on() {
        return on;
    }

    /** Close to the partner on purpose. */
    boolean near(RobotState s) {
        return on && StrictMath.hypot(s.xM - red(partnerX), s.yM - red(partnerY)) <= NEAR_M;
    }

    int leg() {
        return leg;
    }

    double wayX() {
        return wayX;
    }

    double wayY() {
        return wayY;
    }

    double goalX() {
        return goalX;
    }

    double goalY() {
        return goalY;
    }

    double goalH() {
        return goalH;
    }

    boolean done() {
        return done;
    }

    boolean reached() {
        return reached;
    }

    double powerX() {
        return powerX;
    }

    double powerY() {
        return powerY;
    }

    double turn() {
        return turn;
    }
}
