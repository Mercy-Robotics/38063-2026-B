package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.shot.ShotTarget;

/**
 * The believed tilt state of each HIVE (LOCALIZATION.md 8.1 and 8.7; ARCHITECTURE.md 21; M3-PLAN.md G9): the part
 * localization needs. Up-cell aim, fill, tip detection, and the fall window come with M4 and M5, which report a TIP
 * through {@link #reportTip}.
 * <ul>
 *   <li><b>State</b> per HIVE ({@link TagMap#HIVE_RED}, {@link TagMap#HIVE_BLUE}): AUD UP or REAR UP, with a confidence:
 *       {@link #UNKNOWN} (no state), {@link #ASSUMED} (a start or preset value nobody has seen yet), or
 *       {@link #CONFIRMED} (tag frames fit it). {@code TagUpdate} uses a HIVE's tags only when it is CONFIRMED
 *       ({@code HIVE_STATE_UNKNOWN} otherwise).</li>
 *   <li><b>Fits</b> ({@link #reportFit}): for each HIVE with tags in a frame, {@code TagUpdate} reports which tilt
 *       state its tags fit (8.7). A state is CONFIRMED, or changed, only after {@code confirmFrames} frames that fit it in
 *       a row spanning at least {@code confirmS} (the StarterBot's rule: 3 frames over 0.15 s [est]). A frame that fits
 *       the other state or neither is a disagreement.</li>
 *   <li><b>Mid-tip window</b> ({@link #midTip}): opens on a disagreement with a CONFIRMED state or on a TIP report, and
 *       closes {@code tipWindowS} after the last opening event (swing about 0.6 s plus settle about 1.5 s [VERIFY]).
 *       {@code TagUpdate} refuses that HIVE's tags inside it ({@code TAG_ON_MOVING_CELL}). A TIP report also drops the
 *       state to ASSUMED with the other state believed, so the next frames must confirm it.</li>
 * </ul>
 * <b>Shot target (M4, SHOT-PHYSICS.md 7.1 and 7.4):</b> {@link #target} hands the solver our alliance's up CELL in the
 * believed tilt state (never the opponent's CELL, G417): the aim point from {@code FieldConfig} ({@code HIVE_AIM_Z_M},
 * {@code HIVE_AIM_OUT_M}) moved {@code AIM_BIAS_LONG_M} into the opening, the outward normal
 * {@code 90 deg - hive.cellOpeningTilt} above horizontal pointing away from the pivot plane, the pentagon from the CELL
 * keys, and the frame legs as obstacles (G7: legs only, no signs). The target is not valid while the state is UNKNOWN
 * or inside the mid-tip window ({@code HIVE_TIPPING}). {@link #tagToAim} is the tag-to-aim offset of 7.4, derived from
 * the same aim point so both aim paths meet.
 * <p>
 * Updated in step 6 (game logic); step 5 reads the previous loop's state (LOCALIZATION.md 4), which the confirmation
 * makes safe. Times are on the loop clock's base (ns). Pure Java, allocation-free. The limits come from the caller
 * ({@link #setLimits}, from the step-3 tuning view), so this class reads no tunable itself.
 */
public final class HiveModel {
    /** Confidence levels. */
    public static final double UNKNOWN = 0.0;
    public static final double ASSUMED = 0.5;
    public static final double CONFIRMED = 1.0;

    /** {@link #reportFit} answers. */
    public static final int FIT_AUD_UP = 0;
    public static final int FIT_REAR_UP = 1;
    public static final int FIT_NEITHER = 2;

    /** Default limits [est]: 3 frames over 0.15 s confirm (StarterBot HiveTracker); window 0.6 s swing plus 1.5 s settle. */
    public static final int DEFAULT_CONFIRM_FRAMES = 3;
    public static final double DEFAULT_CONFIRM_S = 0.15;
    public static final double DEFAULT_TIP_WINDOW_S = 2.1;

    private static final int HIVES = 2;

    private final boolean[] audUp = new boolean[HIVES];
    private final double[] confidence = new double[HIVES];
    private final boolean[] windowOpen = new boolean[HIVES];
    private final long[] windowEndNs = new long[HIVES];
    private final int[] candidate = {-1, -1};
    private final int[] candidateFrames = new int[HIVES];
    private final long[] candidateFirstNs = new long[HIVES];
    private final long[] tipCount = new long[HIVES];

    /** Target ids: {@code hive * 2 + cell} ({@link TagMap} indices). */
    public static int cellTargetId(int hive, int cell) {
        return hive * 2 + cell;
    }

    /**
     * The legs' height (m): from the tiles to the pivot [VERIFY on a real HIVE: the manual gives the pivot height, not
     * the leg top].
     */
    public static final double LEG_TOP_Z_M = FieldConfig.HIVE_PIVOT_Z_M;

    private ShotParams shot;
    private double aimZM = FieldConfig.HIVE_AIM_Z_M;
    private double aimOutM = FieldConfig.HIVE_AIM_OUT_M;
    private long latestNs = Long.MIN_VALUE;

    private int confirmFrames = DEFAULT_CONFIRM_FRAMES;
    private long confirmNs = secondsToNs(DEFAULT_CONFIRM_S);
    private long tipWindowNs = secondsToNs(DEFAULT_TIP_WINDOW_S);

    /** Sets the confirmation and window limits (each loop, from the tuning view; values below 1 frame or 0 s clamp). */
    public void setLimits(int confirmFrames, double confirmS, double tipWindowS) {
        this.confirmFrames = Math.max(1, confirmFrames);
        this.confirmNs = secondsToNs(Math.max(0.0, confirmS));
        this.tipWindowNs = secondsToNs(Math.max(0.0, tipWindowS));
    }

    /** A new OpMode: every HIVE UNKNOWN, no window. */
    public void reset() {
        for (int h = 0; h < HIVES; h++) {
            audUp[h] = false;
            confidence[h] = UNKNOWN;
            windowOpen[h] = false;
            windowEndNs[h] = 0L;
            candidate[h] = -1;
            candidateFrames[h] = 0;
            candidateFirstNs[h] = 0L;
            tipCount[h] = 0L;
        }
    }

    /**
     * Sets an ASSUMED state (the coach preset or the start figure before any frame; a hand-off). It never overrides a
     * CONFIRMED state: frames win.
     */
    public void assume(int hive, boolean audUpState) {
        if (!validHive(hive) || confidence[hive] >= CONFIRMED) {
            return;
        }
        audUp[hive] = audUpState;
        confidence[hive] = ASSUMED;
    }

    /**
     * One frame's tilt-state fit for one HIVE (8.7): {@link #FIT_AUD_UP}, {@link #FIT_REAR_UP}, or {@link #FIT_NEITHER}.
     *
     * @param nowNs the frame's capture time (or the loop time), on the loop clock's base
     */
    public void reportFit(int hive, int fit, long nowNs) {
        noteTime(nowNs);
        if (!validHive(hive)) {
            return;
        }
        if (fit != FIT_AUD_UP && fit != FIT_REAR_UP) {
            candidate[hive] = -1;
            candidateFrames[hive] = 0;
            if (confidence[hive] >= CONFIRMED) {
                openWindow(hive, nowNs);
            }
            return;
        }
        boolean fitsAudUp = fit == FIT_AUD_UP;
        if (confidence[hive] >= CONFIRMED && fitsAudUp == audUp[hive]) {
            candidate[hive] = -1; // agrees with the confirmed state
            candidateFrames[hive] = 0;
            return;
        }
        if (confidence[hive] >= CONFIRMED) {
            openWindow(hive, nowNs); // fits the other state: the HIVE may be tipping
        }
        if (candidate[hive] != fit) {
            candidate[hive] = fit;
            candidateFrames[hive] = 0;
            candidateFirstNs[hive] = nowNs;
        }
        candidateFrames[hive]++;
        if (candidateFrames[hive] >= confirmFrames && nowNs - candidateFirstNs[hive] >= confirmNs) {
            audUp[hive] = fitsAudUp;
            confidence[hive] = CONFIRMED;
            candidate[hive] = -1;
            candidateFrames[hive] = 0;
        }
    }

    /**
     * A TIP of that HIVE (M5's tip detection, or the AUTO tip model): opens the mid-tip window and believes the other
     * state, ASSUMED until frames confirm it.
     */
    public void reportTip(int hive, long nowNs) {
        noteTime(nowNs);
        if (!validHive(hive)) {
            return;
        }
        tipCount[hive]++;
        openWindow(hive, nowNs);
        if (confidence[hive] > UNKNOWN) {
            audUp[hive] = !audUp[hive];
            confidence[hive] = ASSUMED;
        }
        candidate[hive] = -1;
        candidateFrames[hive] = 0;
    }

    /** The believed state: true for AUD UP. Meaningless while {@link #confidence} is UNKNOWN. */
    public boolean audUp(int hive) {
        return validHive(hive) && audUp[hive];
    }

    /** {@link #UNKNOWN}, {@link #ASSUMED}, or {@link #CONFIRMED}. */
    public double confidence(int hive) {
        return validHive(hive) ? confidence[hive] : UNKNOWN;
    }

    /** True when the state is CONFIRMED (tags of this HIVE may feed the pose). */
    public boolean confident(int hive) {
        return confidence(hive) >= CONFIRMED;
    }

    /** True inside the mid-tip window at {@code nowNs}. */
    public boolean midTip(int hive, long nowNs) {
        return validHive(hive) && windowOpen[hive] && nowNs < windowEndNs[hive];
    }

    /** TIP reports received (log and tests). */
    public long tips(int hive) {
        return validHive(hive) ? tipCount[hive] : 0L;
    }

    // ------------------------------------------------------------------------------------------------- shot target

    /**
     * The shot values the target carries (aim bias, entry and descent limits, arrival speed, approach limit): the robot
     * binds its loop's {@code ShotParams} here ({@code Robot} at construction and {@code ShotStep} every loop, so a
     * Kinetic edit reaches the target on the loop it lands, G14). Unbound (tests only), the target falls back to
     * {@code ShotParams.defaults()}.
     */
    public void setShotParams(ShotParams params) {
        this.shot = params;
    }

    /**
     * Overrides the aim point's height and distance out from the pivot plane (m); the defaults are {@code hive.aimZ} and
     * {@code hive.aimOut}. Tests and a FieldLab-measured tilt only (7.1: one definition, never a second constant).
     */
    public void setAim(double aimZM, double aimOutM) {
        this.aimZM = aimZM;
        this.aimOutM = aimOutM;
    }

    /** {@link #target(Alliance, long, ShotTarget)} at the latest time this model has seen. */
    public boolean target(Alliance alliance, ShotTarget out) {
        return target(alliance, latestNs, out);
    }

    /**
     * Our alliance's up CELL in the believed tilt state (7.1), into {@code out}. Returns {@code out.valid}: false with
     * the geometry still filled while mid-tip (the gate shows {@code HIVE_TIPPING}), false and cleared when the state
     * is UNKNOWN or the alliance is null. Allocation-free.
     */
    public boolean target(Alliance alliance, long nowNs, ShotTarget out) {
        noteTime(nowNs);
        out.clear();
        if (alliance == null) {
            return false;
        }
        int hive = alliance == Alliance.RED ? TagMap.HIVE_RED : TagMap.HIVE_BLUE;
        if (confidence[hive] <= UNKNOWN) {
            return false;
        }
        ShotParams p = params();
        boolean aud = audUp[hive];
        int cell = aud ? TagMap.CELL_AUDIENCE : TagMap.CELL_REAR;
        double s = FieldConfig.FIELD_SIZE_M;
        double pivotY = 0.5 * s;
        double sign = aud ? -1.0 : 1.0; // the CELL's side of the pivot plane
        double hx = hiveX(hive);
        double tilt = FieldConfig.HIVE_CELL_OPENING_TILT_RAD; // opening plane from horizontal
        double elev = 0.5 * Math.PI - tilt; // the outward normal above horizontal
        double ce = StrictMath.cos(elev);
        double se = StrictMath.sin(elev);
        out.kind = ShotTarget.KIND_HIVE_CELL;
        out.id = cellTargetId(hive, cell);
        out.normal.set(0.0, sign * ce, se);
        out.widthAxis.set(1.0, 0.0, 0.0);
        // up the opening plane, toward the pivot plane: the normal turned 90 deg about the width axis
        out.heightAxis.set(0.0, -sign * se, ce);
        // aim point (7.1), moved AIM_BIAS_LONG_M into the opening along -n
        double ay = pivotY + sign * aimOutM;
        out.aim.set(hx, ay, aimZM);
        out.aim.addScaled(out.normal, -p.aimBiasLongM);
        // lip point: the opening's bottom edge at hive.cellLipZ, in the plane through the unbiased aim point
        double up = (aimZM - FieldConfig.HIVE_CELL_LIP_Z_M) / out.heightAxis.z;
        out.origin.set(hx, ay - up * out.heightAxis.y, FieldConfig.HIVE_CELL_LIP_Z_M);
        double hw = 0.5 * FieldConfig.HIVE_CELL_OPENING_WIDTH_M;
        out.addPolyPoint(-hw, 0.0);
        out.addPolyPoint(hw, 0.0);
        out.addPolyPoint(hw, FieldConfig.HIVE_CELL_OPENING_SIDE_M);
        out.addPolyPoint(0.0, FieldConfig.HIVE_CELL_OPENING_PEAK_M);
        out.addPolyPoint(-hw, FieldConfig.HIVE_CELL_OPENING_SIDE_M);
        // obstacles: the four frame legs as vertical capsules (G7); the leg's half-diagonal covers its square section
        double lx = 0.5 * FieldConfig.HIVE_FRAME_WIDTH_M;
        double ly = 0.5 * FieldConfig.HIVE_FRAME_DEPTH_M;
        double r = 0.5 * FieldConfig.HIVE_LEG_SIZE_M * Math.sqrt(2.0);
        for (int i = 0; i < 4; i++) {
            double x = hx + ((i & 1) == 0 ? -lx : lx);
            double y = pivotY + ((i & 2) == 0 ? -ly : ly);
            out.addObstacle(x, y, 0.0, x, y, LEG_TOP_Z_M, r);
        }
        out.approachLimitRad = p.approachLimitRad;
        out.descentMinRad = p.descentMinRad;
        out.descentMaxRad = p.descentMaxRad;
        out.betaMinRad = p.betaMinRad;
        out.arriveMaxMps = p.arriveMaxMps;
        out.valid = !midTip(hive, nowNs);
        return out.valid;
    }

    /**
     * The tag-to-aim offset of 7.4 for our up CELL: the biased aim point minus the up CELL's tag plate center
     * ({@code hive.tagRowUp}, centered on the HIVE axis), in the CELL's own frame (out from the pivot plane, lateral
     * along +x, up), into {@code out}. Derived from the live aim point each call, never a typed constant. False (and
     * {@code out} zeroed) when the state is UNKNOWN.
     */
    public boolean tagToAim(Alliance alliance, Vec3 out) {
        out.zero();
        if (alliance == null) {
            return false;
        }
        int hive = alliance == Alliance.RED ? TagMap.HIVE_RED : TagMap.HIVE_BLUE;
        if (confidence[hive] <= UNKNOWN) {
            return false;
        }
        double tilt = FieldConfig.HIVE_CELL_OPENING_TILT_RAD;
        double elev = 0.5 * Math.PI - tilt;
        double bias = params().aimBiasLongM;
        // the bias moves the aim along -n: back toward the pivot plane by cos(elev), down by sin(elev)
        double out0 = aimOutM - bias * StrictMath.cos(elev) - FieldConfig.HIVE_TAG_ROW_UP_OUT_M;
        double up = aimZM - bias * StrictMath.sin(elev) - FieldConfig.HIVE_TAG_ROW_UP_Z_M;
        out.set(out0, 0.0, up);
        return true;
    }

    /**
     * The tag-to-aim offset turned into the field frame for our up CELL (the out axis is -y on the audience side, +y on
     * the rear side). False when the state is UNKNOWN.
     */
    public boolean tagToAimField(Alliance alliance, Vec3 out) {
        if (!tagToAim(alliance, out)) {
            return false;
        }
        int hive = alliance == Alliance.RED ? TagMap.HIVE_RED : TagMap.HIVE_BLUE;
        double o = out.x;
        out.set(0.0, audUp[hive] ? -o : o, out.z);
        return true;
    }

    /** The HIVE's axis x in frame F (m). */
    public static double hiveX(int hive) {
        return hive == TagMap.HIVE_BLUE ? FieldConfig.HIVE_BLUE_CENTER_X_M : FieldConfig.HIVE_RED_CENTER_X_M;
    }

    private ShotParams params() {
        if (shot == null) {
            shot = ShotParams.defaults();
        }
        return shot;
    }

    private void noteTime(long nowNs) {
        if (nowNs > latestNs) {
            latestNs = nowNs;
        }
    }

    private void openWindow(int hive, long nowNs) {
        windowOpen[hive] = true;
        windowEndNs[hive] = nowNs + tipWindowNs;
    }

    private static boolean validHive(int hive) {
        return hive == TagMap.HIVE_RED || hive == TagMap.HIVE_BLUE;
    }

    private static long secondsToNs(double s) {
        return Math.round(s * 1e9);
    }
}
