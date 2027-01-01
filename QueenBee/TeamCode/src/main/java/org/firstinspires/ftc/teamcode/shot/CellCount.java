package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.RuleGuards;

/**
 * How many more balls our up CELL needs, from the robot's own shots: a volley ends with the ball that should tip it, and
 * the rest are held for the CELL that comes up next. Weights in thirds of a POLLEN (a NECTAR is 5/3). Every ball counts
 * as made; when no TIP follows, one more is allowed, which covers misses, a partner's balls, and a wrong count.
 */
public final class CellCount {
    public static final int TIP_THIRDS = 24;
    public static final int POLLEN_THIRDS = 3;
    public static final int NECTAR_THIRDS = 5;
    /** The 3 staged NECTAR. */
    public static final int STAGED_THIRDS = 15;
    /**
     * From a full CELL's last landing until a TIP has most often shown (s): 3.9 s from the release to a settled HIVE in the
     * films, less the flight and the end of the swing. Later it is more likely a miss: back to this CELL, and wait there. MEASURE
     */
    public static final double TIP_LIKELY_S = 1.8;
    /** From the last release until a ball can go into the other CELL (s, films). MEASURE */
    public static final double NEXT_CELL_S = 3.9;
    /** A mid-tip window this long is a real swing, not a bad frame (s) [est]. */
    public static final double SWING_SURE_S = 0.4;

    /** The pre-loads are one burst: the last one goes with the rest when it follows this soon (s), well before the swing. */
    public static final double BURST_S = 1.0;

    /**
     * With no tag to show a TIP, the count alone decides: one POLLEN more than tips it for sure, and a ball of unknown type is
     * a POLLEN. One miss then does not turn the belief to the wrong CELL, which would cost every later ball.
     */
    private static final int BLIND_MARGIN_THIRDS = POLLEN_THIRDS;

    private boolean blind;
    private int preloads;
    private int thirds = STAGED_THIRDS;
    /** False until the first TIP of an OpMode that took over a CELL with unknown balls in it. */
    private boolean counted = true;
    private double lastReleaseS = Double.NEGATIVE_INFINITY;
    private double showsByS = Double.NEGATIVE_INFINITY;
    private double likelyByS = Double.NEGATIVE_INFINITY;
    private int lastSide = -1;
    private double midTipSinceS = Double.NaN;
    private boolean flipped;

    /** A new OpMode with {@code inCell} thirds in the up CELL; below 0: nothing is known to be in it. */
    public void reset(int inCell) {
        thirds = Math.max(0, inCell);
        counted = inCell >= 0;
        preloads = inCell == STAGED_THIRDS ? RuleGuards.MAX_CONTROL : 0;
        lastReleaseS = Double.NEGATIVE_INFINITY;
        showsByS = Double.NEGATIVE_INFINITY;
        likelyByS = Double.NEGATIVE_INFINITY;
        lastSide = -1;
        midTipSinceS = Double.NaN;
        flipped = false;
    }

    /** One of our balls left toward the up CELL. */
    public void fired(BallType piece, double releaseS, double flightS) {
        boolean nectar = piece != null && piece.isNectar();
        // an untyped ball that would fill it as NECTAR may have: wait for the tags instead of wasting the next one
        boolean maybe = !blind && (piece == null || piece == BallType.UNKNOWN) && thirds + NECTAR_THIRDS >= TIP_THIRDS;
        thirds += nectar || maybe ? NECTAR_THIRDS : POLLEN_THIRDS;
        preloads--;
        lastReleaseS = releaseS;
        showsByS = releaseS + HiveModel.TIP_WAIT_S;
        likelyByS = releaseS + flightS + TIP_LIKELY_S;
    }

    /** {@link #update(double, boolean, boolean, double)} with the tags in view. */
    public void update(double tS, boolean audUp, boolean midTip) {
        update(tS, audUp, midTip, tS);
    }

    /** The HIVE this loop: the side the tags say is up, their mid-tip window, and when they last showed that side. */
    public void update(double tS, boolean audUp, boolean midTip, double seenS) {
        int side = audUp ? 1 : 0;
        if (lastSide >= 0 && side != lastSide) {
            thirds = 0;
            counted = true;
            flipped = true;
        }
        lastSide = side;
        if (!midTip) {
            midTipSinceS = Double.NaN;
            flipped = false;
        } else if (Double.isNaN(midTipSinceS)) {
            midTipSinceS = tS;
        }
        // out of sight, twice the wait: a held ball must not wait for a frame that never comes
        if (full() && !midTip && (seenS >= showsByS || tS >= showsByS + HiveModel.TIP_WAIT_S)) {
            thirds = TIP_THIRDS - 1; // no TIP: any one ball fills it again
        }
    }

    /** True while no tag can show a TIP (a dead Limelight). */
    public void blind(boolean b) {
        blind = b;
    }

    /** A TIP by the count alone: the CELL is full, and the other one has come up since the last release. */
    public boolean tippedByCount(double tS) {
        return full() && tS >= lastReleaseS + NEXT_CELL_S;
    }

    /** Enough balls are in it or in the air: a TIP is due. */
    public boolean full() {
        return thirds >= (blind ? TIP_THIRDS + BLIND_MARGIN_THIRDS : TIP_THIRDS);
    }

    /** The CELL may tip from here on: 7 POLLEN equivalents, the least that did, or any ball into an unknown CELL. */
    public boolean mayTip() {
        return !counted || thirds >= TIP_THIRDS - POLLEN_THIRDS;
    }

    /**
     * Another ball would be wasted. In TELEOP's last seconds a full CELL takes one anyway: no other CELL comes up in
     * time, so a held ball is worth nothing, and one that stays in scores.
     */
    public boolean hold(double tS, boolean teleop, double timeLeftS) {
        boolean burst = preloads > 0 && tS - lastReleaseS < BURST_S;
        return full() && !burst && !(teleop && tS + timeLeftS < lastReleaseS + NEXT_CELL_S);
    }

    /** Aim at the CELL that is down now: it is the next one up. */
    public boolean aimAtOther(double tS, boolean hold) {
        return !flipped && (hold && tS < likelyByS || tS - midTipSinceS >= SWING_SURE_S);
    }

    /** The tags have confirmed this swing's TIP. */
    public boolean flipped() {
        return flipped;
    }

    /** What the next OpMode starts with: unknown when a TIP is due or under way, or balls were never counted. */
    public int carry() {
        return counted && !full() && Double.isNaN(midTipSinceS) ? thirds : -1;
    }

    public int thirds() {
        return thirds;
    }
}
