package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.ParkSpots;

/**
 * Picks the TeleOp park spot (AUTO-PLANNER.md 12.3 "How the spot is picked"; M5-PLAN.md G12 and G13): one of
 * {@link ParkSpots}' Plow, Pmid, and Phigh with two headings each.
 * <ol>
 *   <li>A spot picked on gamepad 2 ({@code TargetPicker}), if it is free.</li>
 *   <li>Otherwise the free spot and heading with the lowest {@link ParkTimer} time from the predicted pose, switching
 *   from the current choice only for a {@link #SWITCH_GAIN} better time. Not free: the partner's declared park spot
 *   ({@link #setPartnerSpot}, empty in TeleOp until M6 passes it on), a spot marked blocked in the last
 *   {@link #BLOCK_HOLD_S} ({@link #markBlocked}: a stall or a short wall reading near it), and a spot with balls on it
 *   ({@link #setBallsOn}, G411; the webcam detector is a later milestone).</li>
 *   <li>None free (the M7 {@code ParkSpotSearch} goes here): the nearest of the three that is not blocked; all blocked:
 *   {@link #NONE}, and the forced park drives to {@link ParkSpots#fallback}.</li>
 * </ol>
 * Pure, allocation-free after construction. Field frame F, SI.
 */
public final class ParkSpotChooser {
    /** No spot. */
    public static final int NONE = -1;
    /** A blocked mark lasts this long (s, AUTO-PLANNER.md 12.3). */
    public static final double BLOCK_HOLD_S = 3.0;
    /** Switch only for a choice this much better (5%, AUTO-PLANNER.md 17.1). */
    public static final double SWITCH_GAIN = 0.05;

    private final ParkTimer timer;
    private final double[] blockedAt = new double[ParkSpots.COUNT];
    private final boolean[] ballsOn = new boolean[ParkSpots.COUNT];
    private final double[] pose = new double[3];
    private int partnerSpot = NONE;
    private int spot = NONE;
    private int headingIdx;
    private double time = Double.POSITIVE_INFINITY;
    private boolean picked;

    public ParkSpotChooser(ParkTimer timer) {
        this.timer = timer;
        reset();
    }

    /** A new OpMode: nothing blocked, no choice. */
    public void reset() {
        for (int i = 0; i < ParkSpots.COUNT; i++) {
            blockedAt[i] = Double.NEGATIVE_INFINITY;
            ballsOn[i] = false;
        }
        partnerSpot = NONE;
        spot = NONE;
        headingIdx = 0;
        time = Double.POSITIVE_INFINITY;
        picked = false;
    }

    /** The partner's declared park spot ({@link ParkSpots#LOW}, MID, HIGH), or {@link #NONE}. */
    public void setPartnerSpot(int s) {
        partnerSpot = s;
    }

    /** Balls seen on a spot (G411: no park on a pile). */
    public void setBallsOn(int s, boolean on) {
        if (s >= 0 && s < ParkSpots.COUNT) {
            ballsOn[s] = on;
        }
    }

    /** Marks a spot blocked at {@code tS} (a stall on the way, a short wall reading near it, a robot on it). */
    public void markBlocked(int s, double tS) {
        if (s >= 0 && s < ParkSpots.COUNT) {
            blockedAt[s] = tS;
        }
    }

    /** True while a spot's blocked mark stands. */
    public boolean blocked(int s, double tS) {
        return tS - blockedAt[s] < BLOCK_HOLD_S;
    }

    /** True when a spot may be chosen in step 1 or 2. */
    public boolean free(int s, double tS) {
        return s != partnerSpot && !blocked(s, tS) && !ballsOn[s];
    }

    /**
     * Chooses (or keeps) the spot from the robot's state.
     *
     * @param pickedSpot the gamepad 2 park pick ({@link ParkSpots#LOW}, MID, HIGH) or {@link #NONE}
     * @return the spot, or {@link #NONE} when every spot is blocked
     */
    public int choose(Alliance alliance, double x, double y, double vx, double vy, double liftKey, double liftM,
                      boolean liftUp, boolean shovelOut, boolean flowerActive, int pickedSpot, double tS) {
        picked = false;
        if (pickedSpot >= 0 && pickedSpot < ParkSpots.COUNT && free(pickedSpot, tS)) {
            int h = bestHeading(alliance, pickedSpot, x, y, vx, vy, liftKey, liftM, liftUp, shovelOut, flowerActive);
            spot = pickedSpot;
            headingIdx = h;
            picked = true;
            return spot;
        }
        int bestS = NONE;
        int bestH = 0;
        double bestT = Double.POSITIVE_INFINITY;
        double keepT = Double.POSITIVE_INFINITY;
        for (int s = 0; s < ParkSpots.COUNT; s++) {
            if (!free(s, tS)) {
                continue;
            }
            for (int h = 0; h < ParkSpots.HEADINGS; h++) {
                ParkSpots.pose(alliance, s, h, pose);
                double t = timer.pTime(x, y, vx, vy, pose[0], pose[1], liftKey, liftM, liftUp, shovelOut,
                        flowerActive);
                if (s == spot && h == headingIdx) {
                    keepT = t;
                }
                if (t < bestT) {
                    bestT = t;
                    bestS = s;
                    bestH = h;
                }
            }
        }
        if (bestS != NONE) {
            // hysteresis: keep the current free choice unless the new one is SWITCH_GAIN better
            if (spot != NONE && keepT < Double.POSITIVE_INFINITY && bestT > (1.0 - SWITCH_GAIN) * keepT) {
                time = keepT;
                return spot;
            }
            spot = bestS;
            headingIdx = bestH;
            time = bestT;
            return spot;
        }
        // step 3: the nearest of the three that is not blocked (the partner's spot and a pile allowed)
        double bestD = Double.POSITIVE_INFINITY;
        for (int s = 0; s < ParkSpots.COUNT; s++) {
            if (blocked(s, tS)) {
                continue;
            }
            for (int h = 0; h < ParkSpots.HEADINGS; h++) {
                ParkSpots.pose(alliance, s, h, pose);
                double d = StrictMath.hypot(pose[0] - x, pose[1] - y);
                if (d < bestD) {
                    bestD = d;
                    bestS = s;
                    bestH = h;
                }
            }
        }
        spot = bestS;
        headingIdx = bestH;
        time = Double.POSITIVE_INFINITY;
        if (spot != NONE) {
            ParkSpots.pose(alliance, spot, headingIdx, pose);
            time = timer.pTime(x, y, vx, vy, pose[0], pose[1], liftKey, liftM, liftUp, shovelOut, flowerActive);
        }
        return spot;
    }

    private int bestHeading(Alliance alliance, int s, double x, double y, double vx, double vy, double liftKey,
                            double liftM, boolean liftUp, boolean shovelOut, boolean flowerActive) {
        int best = 0;
        double bestT = Double.POSITIVE_INFINITY;
        for (int h = 0; h < ParkSpots.HEADINGS; h++) {
            ParkSpots.pose(alliance, s, h, pose);
            double t = timer.pTime(x, y, vx, vy, pose[0], pose[1], liftKey, liftM, liftUp, shovelOut, flowerActive);
            if (t < bestT) {
                bestT = t;
                best = h;
            }
        }
        time = bestT;
        return best;
    }

    /** The chosen spot, or {@link #NONE}. */
    public int spot() {
        return spot;
    }

    /** The chosen heading index (0 or 1, {@link ParkSpots#pose}). */
    public int headingIdx() {
        return headingIdx;
    }

    /** The p90 time to the chosen spot (s; infinite when none). */
    public double time() {
        return time;
    }

    /** The choice came from the gamepad 2 pick. */
    public boolean picked() {
        return picked;
    }
}
