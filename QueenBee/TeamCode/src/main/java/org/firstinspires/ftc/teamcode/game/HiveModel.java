package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.shot.ShotTarget;

/**
 * The believed tilt state of each HIVE (AUD UP or REAR UP), with a confidence: tags feed the pose only once frames have
 * CONFIRMED the state. A disagreement opens the mid-tip window, which refuses that HIVE's tags and shots until it has
 * settled; frames that then confirm the other state count as a TIP. {@link #target} hands the solver our own up CELL
 * (never the opponent's, G417). Times are loop-clock ns. The limits come from the caller, not from the tunables.
 */
public final class HiveModel {
    public static final double UNKNOWN = 0.0;
    public static final double ASSUMED = 0.5;
    public static final double CONFIRMED = 1.0;

    public static final int FIT_AUD_UP = 0;
    public static final int FIT_REAR_UP = 1;
    public static final int FIT_NEITHER = 2;

    /** Three frames over 0.15 s confirm; the window is a 0.6 s swing plus 1.5 s to settle (est). */
    public static final int DEFAULT_CONFIRM_FRAMES = 3;
    public static final double DEFAULT_CONFIRM_S = 0.15;
    public static final double DEFAULT_TIP_WINDOW_S = 2.1;

    /** Frames that fit the confirmed state for this long end the mid-tip window early: the CELL has come to rest [est]. */
    public static final double SETTLED_S = 0.3;

    /**
     * From our last release until the tags may say "no TIP" (s): at its tipping weight a real HIVE creeps first, and the
     * films settle 3.9 to 6.5 s after the release, the last part of it with the other CELL plainly up. MEASURE
     */
    public static final double TIP_WAIT_S = 5.5;
    /** After a ball that may tip the CELL lands, its HIVE may be moving unseen for this long (s) [est]. */
    public static final double MAY_TIP_S = 3.5;
    /** The HIVE's tags gone for this long mean it went over, when our shots made a TIP due or a swing was seen (s). */
    public static final double GONE_S = 0.2;
    /** The same with no state known yet, as at the TELEOP start: the other CELL is taken to be up until a tag tells (s). */
    public static final double GONE_UNKNOWN_S = 0.5;
    /** Tags face away from about level on; the CELL rests this long after (s). MEASURE */
    public static final double GONE_TO_REST_S = 1.3;

    private static final int HIVES = 2;

    private final boolean[] audUp = new boolean[HIVES];
    private final double[] confidence = new double[HIVES];
    private final boolean[] windowOpen = new boolean[HIVES];
    private final long[] windowEndNs = new long[HIVES];
    private final int[] candidate = {-1, -1};
    private final int[] candidateFrames = new int[HIVES];
    private final long[] candidateFirstNs = new long[HIVES];
    private final long[] tipCount = new long[HIVES];
    /** The first of the unbroken run of frames that fit the confirmed state. */
    private final long[] agreeFirstNs = new long[HIVES];
    private final int[] agreeFrames = new int[HIVES];
    /** The last frame that fit the confirmed state. */
    private final long[] agreeLastNs = {Long.MIN_VALUE, Long.MIN_VALUE};
    private final long[] mayTipFromNs = {Long.MAX_VALUE, Long.MAX_VALUE};
    private final long[] mayTipToNs = {Long.MIN_VALUE, Long.MIN_VALUE};
    private final int[] goneFrames = new int[HIVES];
    private final long[] goneFirstNs = new long[HIVES];
    private final long[] goneLastNs = new long[HIVES];

    public static int cellTargetId(int hive, int cell) {
        return hive * 2 + cell;
    }

    /** The leg top is taken as the pivot height; VERIFY on a real HIVE. */
    public static final double LEG_TOP_Z_M = FieldConfig.HIVE_PIVOT_Z_M;

    private ShotParams shot;
    private long latestNs = Long.MIN_VALUE;

    private int confirmFrames = DEFAULT_CONFIRM_FRAMES;
    private long confirmNs = secondsToNs(DEFAULT_CONFIRM_S);
    private long tipWindowNs = secondsToNs(DEFAULT_TIP_WINDOW_S);

    public void setLimits(int confirmFrames, double confirmS, double tipWindowS) {
        this.confirmFrames = Math.max(1, confirmFrames);
        this.confirmNs = secondsToNs(Math.max(0.0, confirmS));
        this.tipWindowNs = secondsToNs(Math.max(0.0, tipWindowS));
    }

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
            goneFrames[h] = 0;
            agreeLastNs[h] = Long.MIN_VALUE;
            mayTipFromNs[h] = Long.MAX_VALUE;
            mayTipToNs[h] = Long.MIN_VALUE;
        }
    }

    /** Sets an ASSUMED state; it never overrides a CONFIRMED one. */
    public void assume(int hive, boolean audUpState) {
        if (!validHive(hive) || confidence[hive] >= CONFIRMED) {
            return;
        }
        audUp[hive] = audUpState;
        confidence[hive] = ASSUMED;
    }

    /** One of our balls lands at {@code landNs} that may tip this HIVE: its tags are no fix until it has shown a TIP or not. */
    public void expectTip(int hive, long landNs) {
        if (!validHive(hive)) {
            return;
        }
        if (landNs > mayTipToNs[hive]) {
            mayTipFromNs[hive] = landNs;
        }
        mayTipToNs[hive] = landNs + secondsToNs(MAY_TIP_S);
    }

    /** Our own shots may have set this HIVE moving, whatever its tags show. */
    public boolean mayTip(int hive, long nowNs) {
        return validHive(hive) && nowNs >= mayTipFromNs[hive] && nowNs <= mayTipToNs[hive];
    }

    /**
     * A frame without one tag of this HIVE, from where the believed state would show them plainly and the other state shows
     * none: every tag faces the raised side. Enough of these are a TIP when one was due or seen to start; alone they are not,
     * because the view may be blocked. With no state known, {@code shownUp} is the one that would show tags.
     */
    public void reportGone(int hive, boolean shownUp, long nowNs) {
        noteTime(nowNs);
        if (!validHive(hive)) {
            return;
        }
        boolean known = confidence[hive] > UNKNOWN;
        if (known && !midTip(hive, nowNs) && nowNs < mayTipFromNs[hive]) {
            goneFrames[hive] = 0;
            return;
        }
        if (goneFrames[hive] == 0 || nowNs - goneLastNs[hive] > secondsToNs(GONE_S)) {
            goneFrames[hive] = 0;
            goneFirstNs[hive] = nowNs;
        }
        goneFrames[hive]++;
        goneLastNs[hive] = nowNs;
        if (goneFrames[hive] < confirmFrames || nowNs - goneFirstNs[hive] < secondsToNs(known ? GONE_S : GONE_UNKNOWN_S)) {
            return;
        }
        if (!known) {
            assume(hive, !shownUp);
            return;
        }
        if (confidence[hive] >= CONFIRMED) {
            turnedOver(hive);
        }
        audUp[hive] = !audUp[hive];
        confidence[hive] = CONFIRMED;
        windowOpen[hive] = true;
        windowEndNs[hive] = goneFirstNs[hive] + secondsToNs(GONE_TO_REST_S);
        goneFrames[hive] = 0;
        candidate[hive] = -1;
        candidateFrames[hive] = 0;
        agreeFrames[hive] = 0;
    }

    /**
     * A TIP by our count alone, when no tag can show it: enough balls went in, and the other CELL has come up since. The
     * state is ASSUMED from here on, and the window stays open for {@code restS} more.
     */
    public void countedTip(int hive, long nowNs, double restS) {
        noteTime(nowNs);
        if (!validHive(hive) || confidence[hive] <= UNKNOWN) {
            return;
        }
        turnedOver(hive);
        audUp[hive] = !audUp[hive];
        confidence[hive] = ASSUMED;
        windowOpen[hive] = true;
        windowEndNs[hive] = nowNs + secondsToNs(restS);
    }

    private void turnedOver(int hive) {
        tipCount[hive]++;
        mayTipFromNs[hive] = Long.MAX_VALUE;
        mayTipToNs[hive] = Long.MIN_VALUE;
    }

    /**
     * One frame's fit for one HIVE: {@link #FIT_AUD_UP}, {@link #FIT_REAR_UP}, or {@link #FIT_NEITHER}.
     * @param nowNs the frame's capture time
     */
    public void reportFit(int hive, int fit, long nowNs) {
        noteTime(nowNs);
        if (!validHive(hive)) {
            return;
        }
        goneFrames[hive] = 0;
        if (fit != FIT_AUD_UP && fit != FIT_REAR_UP) {
            candidate[hive] = -1;
            candidateFrames[hive] = 0;
            agreeFrames[hive] = 0;
            if (confidence[hive] >= CONFIRMED) {
                openWindow(hive, nowNs);
            }
            return;
        }
        boolean fitsAudUp = fit == FIT_AUD_UP;
        if (confidence[hive] >= CONFIRMED && fitsAudUp == audUp[hive]) {
            candidate[hive] = -1; // agrees with the confirmed state
            agreeLastNs[hive] = nowNs;
            if (nowNs > mayTipToNs[hive]) {
                mayTipFromNs[hive] = Long.MAX_VALUE; // no TIP came
            }
            candidateFrames[hive] = 0;
            if (agreeFrames[hive]++ == 0) {
                agreeFirstNs[hive] = nowNs;
            } else if (agreeFrames[hive] >= confirmFrames && nowNs - agreeFirstNs[hive] >= secondsToNs(SETTLED_S)) {
                windowOpen[hive] = false;
            }
            return;
        }
        agreeFrames[hive] = 0;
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
            if (confidence[hive] >= CONFIRMED) {
                turnedOver(hive);
            }
            audUp[hive] = fitsAudUp;
            confidence[hive] = CONFIRMED;
            agreeLastNs[hive] = nowNs;
            candidate[hive] = -1;
            candidateFrames[hive] = 0;
        }
    }

    /** How long ago the tags last showed the confirmed state (s); infinite when they never did. */
    public double seenAgeS(int hive, long nowNs) {
        return confident(hive) && agreeLastNs[hive] != Long.MIN_VALUE ? (nowNs - agreeLastNs[hive]) * 1e-9
                : Double.POSITIVE_INFINITY;
    }

    public boolean audUp(int hive) {
        return validHive(hive) && audUp[hive];
    }

    public double confidence(int hive) {
        return validHive(hive) ? confidence[hive] : UNKNOWN;
    }

    /** CONFIRMED: this HIVE's tags may feed the pose. */
    public boolean confident(int hive) {
        return confidence(hive) >= CONFIRMED;
    }

    public boolean midTip(int hive, long nowNs) {
        return validHive(hive) && windowOpen[hive] && nowNs < windowEndNs[hive];
    }

    /** TIPs seen: frames confirmed the other state. */
    public long tips(int hive) {
        return validHive(hive) ? tipCount[hive] : 0L;
    }

    /** The loop's shot values, so a Kinetic edit reaches the target on the loop it lands. Defaults when unset. */
    public void setShotParams(ShotParams params) {
        this.shot = params;
    }

    /** At the latest time this model has seen. */
    public boolean target(Alliance alliance, ShotTarget out) {
        return target(alliance, latestNs, out);
    }

    /**
     * Our alliance's up CELL in the believed state. False with the geometry still filled while mid-tip; false and
     * cleared when the state is UNKNOWN.
     */
    public boolean target(Alliance alliance, long nowNs, ShotTarget out) {
        noteTime(nowNs);
        out.clear();
        if (alliance == null) {
            return false;
        }
        int hive = hiveOf(alliance);
        if (confidence[hive] <= UNKNOWN) {
            out.aim.set(hiveX(hive), 0.5 * FieldConfig.FIELD_SIZE_M, FieldConfig.HIVE_AIM_Z_M); // where to look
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
        // up the opening plane: the normal turned 90 deg about the width axis
        out.heightAxis.set(0.0, -sign * se, ce);
        // moved AIM_BIAS_LONG_M into the opening along the normal
        double ay = pivotY + sign * FieldConfig.HIVE_AIM_OUT_M;
        out.aim.set(hx, ay, FieldConfig.HIVE_AIM_Z_M);
        out.aim.addScaled(out.normal, -p.aimBiasLongM);
        // the opening's bottom edge, in the plane through the unbiased aim point
        double up = (FieldConfig.HIVE_AIM_Z_M - FieldConfig.HIVE_CELL_LIP_Z_M) / out.heightAxis.z;
        out.origin.set(hx, ay - up * out.heightAxis.y, FieldConfig.HIVE_CELL_LIP_Z_M);
        double hw = 0.5 * FieldConfig.HIVE_CELL_OPENING_WIDTH_M;
        out.addPolyPoint(-hw, 0.0);
        out.addPolyPoint(hw, 0.0);
        out.addPolyPoint(hw, FieldConfig.HIVE_CELL_OPENING_SIDE_M);
        out.addPolyPoint(0.0, FieldConfig.HIVE_CELL_OPENING_PEAK_M);
        out.addPolyPoint(-hw, FieldConfig.HIVE_CELL_OPENING_SIDE_M);
        // the four frame legs as vertical capsules; the half-diagonal covers the square section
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
     * The biased aim point minus the up CELL's tag row center, in the CELL's own frame (out from the pivot plane,
     * lateral along +x, up). False when the state is UNKNOWN.
     */
    public boolean tagToAim(Alliance alliance, Vec3 out) {
        out.zero();
        if (alliance == null) {
            return false;
        }
        if (confidence[hiveOf(alliance)] <= UNKNOWN) {
            return false;
        }
        double tilt = FieldConfig.HIVE_CELL_OPENING_TILT_RAD;
        double elev = 0.5 * Math.PI - tilt;
        double bias = params().aimBiasLongM;
        double out0 = FieldConfig.HIVE_AIM_OUT_M - bias * StrictMath.cos(elev) - FieldConfig.HIVE_TAG_ROW_UP_OUT_M;
        double up = FieldConfig.HIVE_AIM_Z_M - bias * StrictMath.sin(elev) - FieldConfig.HIVE_TAG_ROW_UP_Z_M;
        out.set(out0, 0.0, up);
        return true;
    }

    /** {@link #tagToAim} in the field frame. */
    public boolean tagToAimField(Alliance alliance, Vec3 out) {
        if (!tagToAim(alliance, out)) {
            return false;
        }
        double o = out.x;
        out.set(0.0, audUp[hiveOf(alliance)] ? -o : o, out.z);
        return true;
    }

    public static double hiveX(int hive) {
        return hive == TagMap.HIVE_BLUE ? FieldConfig.HIVE_BLUE_CENTER_X_M : FieldConfig.HIVE_RED_CENTER_X_M;
    }

    private static int hiveOf(Alliance alliance) {
        return alliance == Alliance.RED ? TagMap.HIVE_RED : TagMap.HIVE_BLUE;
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
