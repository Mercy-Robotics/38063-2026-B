package org.firstinspires.ftc.teamcode.nav;

import org.firstinspires.ftc.teamcode.auto.plan.SpillFallZone;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

/**
 * G409 in TeleOp: while our CELL's balls fall, the robot may drive through where they land but does not stop there. From
 * our HIVE seen to move until {@link #HOLD_S} after the tags show the other CELL up. The strip is on the tipping side,
 * as wide as the HIVE frame and the balls' scatter, from the HIVE's middle to the wall; the way out is sideways. Field
 * frame. Only what the robot knows: the tags. No allocation.
 */
public final class SpillKeepOut {
    /** A ball's fall from the CELL's lip, and a margin [est]: the balls leave as the other CELL comes up. */
    static final double HOLD_S = Math.sqrt(2.0 * FieldConfig.HIVE_CELL_LIP_Z_M / 9.81) + 0.2;
    /** A mid-tip shorter than this is the tags' glitch, not a swing (s). */
    static final double SWING_S = 0.4;
    /** Half the width the balls fall in: half the frame and their sideways drift (m). */
    static final double FALL_HALF_M = 0.5 * FieldConfig.HIVE_FRAME_WIDTH_M + 0.30;
    /** The shovel swung out reaches this far past the front of the footprint (m). */
    static final double SHOVEL_M = 0.18;
    /** The robot's center this far past the HIVE's middle cannot meet a falling ball (m). */
    static final double SIDE_M = 0.30;

    private double midSinceS = Double.NaN;
    private double flipS = Double.NaN;
    private boolean red = true;
    private boolean audience;
    private boolean upBefore;
    private double untilS = Double.NEGATIVE_INFINITY;
    private boolean on;
    private boolean stay;

    /** Each loop. */
    public void update(double tS, boolean redAlliance, boolean upAudience, boolean midTip) {
        red = redAlliance;
        midSinceS = !midTip ? Double.NaN : Double.isNaN(midSinceS) ? tS : midSinceS;
        if (!on && !midTip) {
            upBefore = upAudience;
            flipS = Double.NaN;
        } else if (upAudience != upBefore && Double.isNaN(flipS)) {
            flipS = tS;
        }
        if (tS - midSinceS >= SWING_S) {
            audience = upBefore; // the tags may flip in the very loop the swing is seen
            untilS = (Double.isNaN(flipS) ? tS : flipS) + HOLD_S;
        }
        on = tS <= untilS;
    }

    public boolean on() {
        return on;
    }

    /** What runs now is about to end, or must not be pushed: it may stay this loop. */
    public void stay(boolean s) {
        stay = s;
    }

    /** The CELL that spills is the audience one; read only while {@link #on}. */
    public boolean audience() {
        return audience;
    }

    private double centerX() {
        return red ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M;
    }

    /** How far past the HIVE's middle toward the tipping side. */
    private double out(double y) {
        return (audience ? -1.0 : 1.0) * (y - FieldConfig.FIELD_SIZE_M / 2.0);
    }

    /** The |x - center| the robot's center needs at heading h: its footprint, and the shovel when it points inward. */
    private double half(double x, double h) {
        double inward = Math.signum(centerX() - x) * StrictMath.cos(h);
        return FALL_HALF_M + SpillFallZone.HALF_X_M + SHOVEL_M * Math.max(0.0, inward);
    }

    /** The robot at (x, y, h) would be under the falling balls. */
    public boolean covers(double x, double y, double h) {
        return on && out(y) > -SIDE_M && Math.abs(x - centerX()) < half(x, h);
    }

    /** A ball lying at (x, y) cannot be fetched now. */
    public boolean coversBall(double x, double y) {
        return on && out(y) > -SIDE_M && Math.abs(x - centerX()) < FALL_HALF_M + SpillFallZone.HALF_Y_M;
    }

    /**
     * The sideways direction (-1 or 1) a robot at (x, y, h) leaves in, or 0. It leaves only when it would stop there:
     * it holds, or its goal is under the balls too.
     */
    int wayOut(double x, double y, double h, boolean holds, double goalX, double goalY) {
        if (stay || !covers(x, y, h) || !holds && !covers(goalX, goalY, h)) {
            return 0;
        }
        return x < centerX() ? -1 : 1;
    }
}
