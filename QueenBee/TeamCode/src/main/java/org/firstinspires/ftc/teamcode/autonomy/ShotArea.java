package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;

/**
 * Where a still robot can score: a sector in front of the up CELL's opening, sampled at INIT. Its limits are the shot
 * solver's map (every spot in it is a make by the solver, at any heading: ShotAreaTest). The turret aims, so the
 * heading is free. Allocation-free after construction.
 */
public final class ShotArea {
    /** Robot center to aim point (m). The release point is 0.1 m nearer at most; the solver starts at 0.60 m. */
    static final double MIN_M = 0.85;
    static final double MAX_M = 1.525;
    private static final double STEP_M = 0.075;
    /** Off the CELL's axis, at the robot center (rad); 7 deg under the solver's 65 for the turret's offset. */
    static final double MAX_BEARING_RAD = Math.toRadians(55.0);
    private static final double STEP_RAD = Math.toRadians(5.0);
    /** Past these the shot is a little less sure; each costs up to this much time (s). */
    private static final double SURE_BEARING_RAD = Math.toRadians(35.0);
    private static final double SURE_M = 1.2;
    private static final double RISK_S = 0.2;

    private static final int RANGES = 1 + (int) Math.round((MAX_M - MIN_M) / STEP_M);
    private static final int BEARINGS = 1 + (int) Math.round(2 * MAX_BEARING_RAD / STEP_RAD);
    public static final int COUNT = RANGES * BEARINGS;

    private final double[] range = new double[COUNT];
    private final double[] bearing = new double[COUNT];
    private final double[] dx = new double[COUNT];
    private final double[] dy = new double[COUNT];
    private double aimX;
    private double aimY;
    private double outRad;

    public ShotArea() {
        int i = 0;
        for (int r = 0; r < RANGES; r++) {
            for (int b = 0; b < BEARINGS; b++, i++) {
                range[i] = MIN_M + r * STEP_M;
                bearing[i] = -MAX_BEARING_RAD + b * STEP_RAD;
                dx[i] = range[i] * StrictMath.cos(bearing[i]);
                dy[i] = range[i] * StrictMath.sin(bearing[i]);
            }
        }
    }

    /** The CELL to score in, by its aim point (F): it faces away from the HIVE's middle. */
    public void aim(double aimXM, double aimYM) {
        aimX = aimXM;
        aimY = aimYM;
        outRad = aimYM < FieldFrames.HALF_M ? -0.5 * Math.PI : 0.5 * Math.PI;
    }

    public double x(int i) {
        double c = StrictMath.cos(outRad);
        double s = StrictMath.sin(outRad);
        return aimX + c * dx[i] - s * dy[i];
    }

    public double y(int i) {
        double c = StrictMath.cos(outRad);
        double s = StrictMath.sin(outRad);
        return aimY + s * dx[i] + c * dy[i];
    }

    /** From the CELL's axis, signed (rad). */
    public double bearingRad(int i) {
        return bearing[i];
    }

    /** The time a miss is worth at spot {@code i} (s). */
    public double riskS(int i) {
        return risk(range[i], Math.abs(bearing[i]));
    }

    private static double risk(double r, double b) {
        return RISK_S * Math.max(0.0, (b - SURE_BEARING_RAD) / (MAX_BEARING_RAD - SURE_BEARING_RAD))
                + RISK_S * Math.max(0.0, (r - SURE_M) / (MAX_M - SURE_M));
    }

    /** The risk of shooting from (x, y) itself, or NaN outside the sector: "right here" needs no drive. */
    public double riskHereS(double x, double y) {
        double ex = x - aimX;
        double ey = y - aimY;
        double r = StrictMath.hypot(ex, ey);
        double b = Math.abs(FieldFrames.wrapRad(StrictMath.atan2(ey, ex) - outRad));
        return r >= MIN_M && r <= MAX_M && b <= MAX_BEARING_RAD ? risk(r, b) : Double.NaN;
    }

    /** The robot's footprint fits: in the field and off the HIVE and every FLOWER. */
    public static boolean fits(double x, double y) {
        return ShotSpots.isClear(x, y);
    }
}
