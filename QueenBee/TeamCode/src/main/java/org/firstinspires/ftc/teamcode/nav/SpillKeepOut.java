package org.firstinspires.ftc.teamcode.nav;

import org.firstinspires.ftc.teamcode.auto.plan.SpillFallZone;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

/**
 * G409 in TeleOp: from our count having the up CELL full, or our HIVE seen to move, until {@link SpillFallZone#FALL_S}
 * after, the footprint (shovel included) stays out of where that CELL's balls fall: a strip as wide as the HIVE frame
 * and the balls' scatter, from its middle to the wall on that side. The way out is sideways; toward the wall there is
 * none. Field frame. Only what the robot knows: its own count and the tags. No allocation.
 */
public final class SpillKeepOut {
    /** The shovel swung out reaches this far past the front of the footprint (m). */
    static final double SHOVEL_M = 0.18;
    /** The robot's center this far past the HIVE's middle cannot meet a falling ball (m). */
    static final double SIDE_M = 0.30;
    /** The chassis needs this long to stop a move toward the zone (s). */
    static final double LOOK_S = 0.4;
    /** The power of the way out for a robot already under it. */
    static final double ESCAPE = 0.9;
    /** Half the width the balls fall in: half the frame and their sideways drift (m). */
    static final double FALL_HALF_M = 0.5 * FieldConfig.HIVE_FRAME_WIDTH_M + 0.30;

    /** A mid-tip shorter than this is the tags' glitch, not a swing (s); a real one lasts until the CELL is down. */
    static final double SWING_S = 0.4;
    private double midSinceS = Double.NaN;
    private boolean red = true;
    private boolean audience;
    private boolean upBefore;
    private double untilS = Double.NEGATIVE_INFINITY;
    private boolean on;

    /** Each loop. {@code tipDue}: the count says the next ball down tips it, or already did. */
    public void update(double tS, boolean redAlliance, boolean upAudience, boolean midTip, boolean tipDue) {
        red = redAlliance;
        midSinceS = !midTip ? Double.NaN : Double.isNaN(midSinceS) ? tS : midSinceS;
        tipDue &= !"false".equals(System.getProperty("ko.due"));
        if (tS - midSinceS >= SWING_S || tipDue) {
            if (!on) {
                audience = upBefore; // the tags may flip in the very loop the swing is seen
            }
            untilS = tS + SpillFallZone.FALL_S;
        }
        on = tS <= untilS;
        if (!on && !midTip) {
            upBefore = upAudience;
        }
    }

    public boolean on() {
        return on;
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
     * Keeps the field-frame drive powers {@code v} out: under it, straight out sideways; about to enter, only along its
     * edge. True when {@code v} changed.
     */
    boolean steer(double x, double y, double h, double speedMps, double[] v) {
        if (!on) {
            return false;
        }
        double dx = x - centerX();
        double way = dx < 0.0 ? -1.0 : 1.0;
        double beside = Math.abs(dx) - half(x, h);
        double before = -SIDE_M - out(y);
        if (beside < 0.0 && before < 0.0) {
            v[0] = way * ESCAPE;
            v[1] = 0.0;
            return true;
        }
        if (before < 0.0) {
            double in = -v[0] * way;
            if (in > 0.0 && beside <= Math.max(speedMps, in) * LOOK_S) {
                v[0] = 0.0;
                return true;
            }
        } else if (beside < 0.0) {
            double in = (audience ? -1.0 : 1.0) * v[1];
            if (in > 0.0 && before <= Math.max(speedMps, in) * LOOK_S) {
                v[1] = 0.0;
                return true;
            }
        }
        return false;
    }
}
