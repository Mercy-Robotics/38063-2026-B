package org.firstinspires.ftc.teamcode.sim.auto;

import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.auto.plan.SpillFallZone;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The AUTO referee of the task-level sim (manual 10.5): LEAVE, PARK, the TIPs with the late credit (released in time,
 * completed in the transition), and the fouls G402, G407, G409, and G417. RED frame, meters, seconds.
 */
public final class AutoReferee {
    public static final double AUTO_END_S = 30.0;
    /** The AUTO-to-TeleOp transition ends here (a TIP that completes before it is an AUTO TIP). */
    public static final double TRANSITION_END_S = 38.0;
    public static final int LEAVE_PTS = 3;
    public static final int PARK_PTS = 5;
    public static final int TIP_PTS = 20;
    /** The robot's half widths (m). */
    public static final double HALF_X = QbConfig.Size.EXTENT_FRONT_M;
    public static final double HALF_Y = QbConfig.Size.EXTENT_LEFT_M;
    /** Off the wall by this much counts as not touching (m). */
    public static final double WALL_CLEAR_M = 0.005;
    public static final int MAX_TIPS = 8;

    private final double lateReleaseS;
    private boolean left;
    private boolean parked;
    private int tipCount;
    private final double[] tipReleaseS = new double[MAX_TIPS];
    private final double[] tipCompleteS = new double[MAX_TIPS];
    private int g402;
    private int g407;
    private int g417;
    private int g409;
    /** Movement allowed inside a fall window before it counts (m, rad): pose noise, not a move. */
    public static final double FALL_MOVE_M = 0.02;
    public static final double FALL_TURN_RAD = StrictMath.toRadians(5.0);
    private double fallW0 = Double.NaN;
    private double fallW1 = Double.NaN;
    private boolean fallAud;
    private boolean fallFlagged;
    private double anchorX = Double.NaN;
    private double anchorY;
    private double anchorH;
    private boolean overCenter;
    private boolean onFrame;
    private boolean partnerParks;

    public AutoReferee(double lateReleaseS) {
        this.lateReleaseS = lateReleaseS;
    }

    public void partnerParks(boolean on) {
        partnerParks = on;
    }

    public void pose(double x, double y) {
        boolean over = x + HALF_X > PlanField.HALF_M;
        if (over && !overCenter) {
            g402++;
        }
        overCenter = over;
        boolean frame = x + HALF_X > PlanField.FRAME_X_MIN && x - HALF_X < PlanField.FRAME_X_MAX
                && y + HALF_Y > PlanField.FRAME_Y_MIN && y - HALF_Y < PlanField.FRAME_Y_MAX;
        if (frame && !onFrame) {
            g417++;
        }
        onFrame = frame;
    }

    /** A TIP's fall window (s of AUTO, from the tipping ball's landing) and the tipping CELL. */
    public void fallWindow(double w0, double w1, boolean audienceCell) {
        fallW0 = w0;
        fallW1 = w1;
        fallAud = audienceCell;
        fallFlagged = false;
    }

    /**
     * {@link #pose(double, double)} plus G409: in a fall window, a move from where the robot stood at its start that is
     * inside the keep-out counts once. Standing still is allowed.
     */
    public void pose(double tS, double x, double y, double h) {
        pose(x, y);
        if (Double.isNaN(fallW0) || tS <= fallW0 + 1e-9) {
            anchorX = x;
            anchorY = y;
            anchorH = h;
            return;
        }
        if (tS >= fallW1 - 1e-9 || fallFlagged || Double.isNaN(anchorX)) {
            return;
        }
        double moved = StrictMath.hypot(x - anchorX, y - anchorY);
        double turned = Math.abs(StrictMath.IEEEremainder(h - anchorH, 2.0 * StrictMath.PI));
        if ((moved > FALL_MOVE_M || turned > FALL_TURN_RAD) && SpillFallZone.footprintInside(fallAud, x, y, h)) {
            g409++;
            fallFlagged = true;
        }
    }

    /** The controlled count after a pickup. */
    public void held(int n) {
        if (n > 4) {
            g407++;
        }
    }

    /** A ball launched at a CELL that is not up (G417.D). */
    public void shotAtDownCell() {
        g417++;
    }

    /** A TIP: its tipping ball's release and its completion (s of AUTO). */
    public void tip(double releaseS, double completeS) {
        if (tipCount < MAX_TIPS) {
            tipReleaseS[tipCount] = releaseS;
            tipCompleteS[tipCount] = completeS;
            tipCount++;
        }
    }

    /** The pose at the end of AUTO. */
    public void end(double x, double y) {
        double s = PlanField.SIZE_M;
        left = x - HALF_X > WALL_CLEAR_M && y - HALF_Y > WALL_CLEAR_M && x + HALF_X < s - WALL_CLEAR_M
                && y + HALF_Y < s - WALL_CLEAR_M;
        parked = inLoadingZone(x, y);
    }

    /** The robot's footprint overlaps the red LOADING ZONE. */
    public static boolean inLoadingZone(double x, double y) {
        return x - HALF_X < FieldConfig.ZONE_LOADING_RED_X_MAX_M && x + HALF_X > FieldConfig.ZONE_LOADING_RED_X_MIN_M
                && y - HALF_Y < FieldConfig.ZONE_LOADING_RED_Y_MAX_M && y + HALF_Y > FieldConfig.ZONE_LOADING_RED_Y_MIN_M;
    }

    /** Completed in AUTO, or by the late credit. */
    public int autoTips() {
        int n = 0;
        for (int i = 0; i < tipCount; i++) {
            if (tipCompleteS[i] <= AUTO_END_S + 1e-9) {
                n++;
            }
        }
        return n + lateTips();
    }

    public int lateTips() {
        int n = 0;
        for (int i = 0; i < tipCount; i++) {
            if (tipCompleteS[i] > AUTO_END_S + 1e-9 && tipReleaseS[i] <= lateReleaseS + 1e-9
                    && tipCompleteS[i] <= TRANSITION_END_S) {
                n++;
            }
        }
        return n;
    }

    public int tips() {
        return tipCount;
    }

    public boolean left() {
        return left;
    }

    public boolean parked() {
        return parked;
    }

    public int g402() {
        return g402;
    }

    public int g407() {
        return g407;
    }

    public int g417() {
        return g417;
    }

    public int g409() {
        return g409;
    }

    public int ourPoints() {
        return (left ? LEAVE_PTS : 0) + (parked ? PARK_PTS : 0) + TIP_PTS * autoTips();
    }

    /** Ours plus the partner's LEAVE and PARK. */
    public int alliancePoints() {
        return ourPoints() + (partnerParks ? LEAVE_PTS + PARK_PTS : 0);
    }
}
