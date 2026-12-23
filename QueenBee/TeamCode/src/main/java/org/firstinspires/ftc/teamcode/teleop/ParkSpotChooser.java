package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.ParkSpots;

/**
 * Picks the TeleOp park spot and heading: the gamepad 2 pick if it is free, else the free one with the lowest
 * {@link ParkTimer} time, else the nearest that is not marked blocked. Field frame F, SI.
 */
public final class ParkSpotChooser {
    public static final int NONE = -1;
    /** A blocked mark lasts this long (s). */
    public static final double BLOCK_HOLD_S = 3.0;
    /** Switch only for a choice this much better (fraction). */
    public static final double SWITCH_GAIN = 0.05;

    private final ParkTimer timer;
    private final double[] blockedAt = new double[ParkSpots.COUNT];
    private final boolean[] ballsOn = new boolean[ParkSpots.COUNT];
    private final double[] pose = new double[3];
    private int partnerSpot = NONE;
    private int spot = NONE;
    private int headingIdx;
    private double time = Double.POSITIVE_INFINITY;

    public ParkSpotChooser(ParkTimer timer) {
        this.timer = timer;
        reset();
    }

    /** A new OpMode. */
    public void reset() {
        for (int i = 0; i < ParkSpots.COUNT; i++) {
            blockedAt[i] = Double.NEGATIVE_INFINITY;
            ballsOn[i] = false;
        }
        partnerSpot = NONE;
        spot = NONE;
        headingIdx = 0;
        time = Double.POSITIVE_INFINITY;
    }

    /** The partner's declared park spot, or {@link #NONE}. */
    public void setPartnerSpot(int s) {
        partnerSpot = s;
    }

    /** Balls seen on a spot (G411: no park on a pile). */
    public void setBallsOn(int s, boolean on) {
        if (s >= 0 && s < ParkSpots.COUNT) {
            ballsOn[s] = on;
        }
    }

    /** A stall on the way, or a robot on the spot. */
    public void markBlocked(int s, double tS) {
        if (s >= 0 && s < ParkSpots.COUNT) {
            blockedAt[s] = tS;
        }
    }

    public boolean blocked(int s, double tS) {
        return tS - blockedAt[s] < BLOCK_HOLD_S;
    }

    public boolean free(int s, double tS) {
        return s != partnerSpot && !blocked(s, tS) && !ballsOn[s];
    }

    /**
     * @param pickedSpot the gamepad 2 pick, or {@link #NONE}
     * @return the spot, or {@link #NONE} when every spot is blocked
     */
    public int choose(Alliance alliance, double x, double y, double vx, double vy, double liftKey, double liftM,
                      boolean liftUp, boolean shovelOut, boolean flowerActive, int pickedSpot, double tS) {
        if (pickedSpot >= 0 && pickedSpot < ParkSpots.COUNT && free(pickedSpot, tS)) {
            spot = pickedSpot;
            headingIdx = bestHeading(alliance, pickedSpot, x, y, vx, vy, liftKey, liftM, liftUp, shovelOut,
                    flowerActive);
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
            // keep the current free choice unless the new one is SWITCH_GAIN better
            if (spot != NONE && keepT < Double.POSITIVE_INFINITY && bestT > (1.0 - SWITCH_GAIN) * keepT) {
                time = keepT;
                return spot;
            }
            spot = bestS;
            headingIdx = bestH;
            time = bestT;
            return spot;
        }
        // none free: the nearest that is not blocked, even the partner's spot or a pile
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

    public int spot() {
        return spot;
    }

    public int headingIdx() {
        return headingIdx;
    }

    /** The p90 time to the chosen spot (s; infinite when none). */
    public double time() {
        return time;
    }
}
