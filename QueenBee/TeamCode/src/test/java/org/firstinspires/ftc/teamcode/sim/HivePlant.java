package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;

/**
 * The two HIVEs' tilt states and 16 AprilTags, computed independently from the {@code FieldConfig} rows so a {@code
 * game/TagMap} mistake shows as a disagreement. HIVE 0 is red, 1 blue (half-turn images); ids 30-37 red, 38-45
 * blue. A TIP swings over {@link #SWING_S}, then wobbles for {@link #SETTLE_S} [est]. With balls on, a CELL tips at
 * 8 POLLEN-equivalents (NECTAR 5/3) [VERIFY].
 */
final class HivePlant implements Hives {
    static final int RED = 0;
    static final int BLUE = 1;
    static final double SWING_S = 0.6;                         // [est, FL-11]
    static final double SETTLE_S = 1.5;                        // [est, FL-11]
    static final double WOBBLE_DEG = 2.0;                      // [est]
    static final double WOBBLE_PERIOD_S = 0.5;                 // [est]
    static final double WOBBLE_TAU_S = 0.4;                    // [est]
    static final int MAX_TIPS = 8;
    /** Tag face tilt from straight down toward the raised CELL [MEASURE], 0 by default. */
    static final double TAG_FACE_TILT_RAD = FieldConfig.HIVE_TAG_FACE_TILT_RAD;

    private static final int[] FIRSTS = {FieldConfig.TAG_ID_FIRST_RED_REAR, FieldConfig.TAG_ID_FIRST_RED_AUDIENCE,
            FieldConfig.TAG_ID_FIRST_BLUE_AUDIENCE, FieldConfig.TAG_ID_FIRST_BLUE_REAR};

    /** NECTAR in each starting up CELL (manual 10.3.1). */
    static final int START_NECTAR = 3;
    /** Tip threshold in thirds of a POLLEN: a POLLEN is 3, a NECTAR 5 [VERIFY]. */
    static final int TIP_THIRDS = 24;
    static final int POLLEN_THIRDS = 3;
    static final int NECTAR_THIRDS = 5;

    private final boolean[] startAudUp = new boolean[2];
    private final long[][] tipNs = new long[2][MAX_TIPS];
    private final int[] tips = new int[2];
    /** CELL contents [hive][0 audience, 1 rear][0 POLLEN, 1 red NECTAR, 2 blue NECTAR]. */
    private final int[][][] cell = new int[2][2][3];
    private final int[] ballTips = new int[2];

    HivePlant(boolean redAudUp, boolean blueAudUp) {
        startAudUp[RED] = redAudUp;
        startAudUp[BLUE] = blueAudUp;
        cell[RED][redAudUp ? 0 : 1][1] = START_NECTAR;
        cell[BLUE][blueAudUp ? 0 : 1][2] = START_NECTAR;
    }

    private org.firstinspires.ftc.teamcode.sim.ball.AirPhysics live;

    @Override
    public void attach(org.firstinspires.ftc.teamcode.sim.ball.AirPhysics a) {
        live = a;
    }

    @Override
    public boolean addToUpCell(int hive, int piece, Alliance color, long tNs, Spill spill) {
        int side = audUpAt(hive, tNs) ? 0 : 1;
        int[] c = cell[hive][side];
        c[piece == 0 ? 0 : color == Alliance.RED ? 1 : 2]++;
        int thirds = POLLEN_THIRDS * c[0] + NECTAR_THIRDS * (c[1] + c[2]);
        if (thirds < TIP_THIRDS || tips[hive] >= MAX_TIPS || movingAt(hive, tNs)) {
            return false;
        }
        tip(hive, tNs);
        ballTips[hive]++;
        int p = c[0];
        int r = c[1];
        int b = c[2];
        c[0] = 0;
        c[1] = 0;
        c[2] = 0;
        if (spill != null) {
            spill.spill(hive, side == 0, p, r, b, tNs);
        }
        return true;
    }

    @Override
    public int upCellCount(int hive, long tNs) {
        if (live != null) {
            int[] in = new int[3];
            live.contents(hive, live.audUp(hive), in);
            return in[0] + in[1] + in[2];
        }
        int[] c = cell[hive][audUpAt(hive, tNs) ? 0 : 1];
        return c[0] + c[1] + c[2];
    }

    @Override
    public int tipsBy(int hive) {
        return live != null ? live.tips(hive) : ballTips[hive];
    }

    @Override
    public void cellContents(int hive, boolean audience, long tNs, int[] out) {
        if (live != null) {
            live.contents(hive, audience, out);
            return;
        }
        int[] c = cell[hive][audience ? 0 : 1];
        out[0] = c[0];
        out[1] = c[1];
        out[2] = c[2];
    }

    /**
     * Tip state: +1 settled AUD UP, -1 REAR UP; during a TIP the tags' profile, then a wobble off the stop that
     * never passes 1.
     */
    @Override
    public double tipStateAt(int hive, long tNs) {
        if (live != null) {
            return live.state(hive, tNs);
        }
        int n = tipsStarted(hive, tNs);
        boolean audUpBefore = n == 0 ? startAudUp[hive] : ((n - 1) % 2 == 0) == startAudUp[hive];
        double from = audUpBefore ? 1.0 : -1.0;
        if (n == 0) {
            return from;
        }
        double to = -from;
        double since = (tNs - tipNs[hive][n - 1]) * 1e-9;
        if (since < SWING_S) {
            double u = since / SWING_S;
            return from + (to - from) * (u * u * (3.0 - 2.0 * u));
        }
        if (since < SWING_S + SETTLE_S) {
            double w = since - SWING_S;
            double bounce = StrictMath.toRadians(WOBBLE_DEG) * StrictMath.exp(-w / WOBBLE_TAU_S)
                    * Math.abs(StrictMath.sin(2.0 * StrictMath.PI * w / WOBBLE_PERIOD_S)) / HALF_SWING_RAD;
            return to - to * Math.min(1.0, bounce);
        }
        return to;
    }

    /** Schedules a TIP starting at {@code atNs} (sim clock); add tips in time order. */
    void tip(int hive, long atNs) {
        tipNs[hive][tips[hive]++] = atNs;
    }

    /** The HIVE a tag id belongs to, or -1 for an id outside 30 to 45. */
    static int hiveOf(int id) {
        if (id >= FieldConfig.TAG_ID_FIRST_RED_REAR && id < FieldConfig.TAG_ID_FIRST_RED_REAR + 4
                || id >= FieldConfig.TAG_ID_FIRST_RED_AUDIENCE && id < FieldConfig.TAG_ID_FIRST_RED_AUDIENCE + 4) {
            return RED;
        }
        if (id >= FieldConfig.TAG_ID_FIRST_BLUE_AUDIENCE && id < FieldConfig.TAG_ID_FIRST_BLUE_AUDIENCE + 4
                || id >= FieldConfig.TAG_ID_FIRST_BLUE_REAR && id < FieldConfig.TAG_ID_FIRST_BLUE_REAR + 4) {
            return BLUE;
        }
        return -1;
    }

    /** True for a tag on an audience CELL. */
    static boolean audienceCell(int id) {
        return id >= FieldConfig.TAG_ID_FIRST_RED_AUDIENCE && id < FieldConfig.TAG_ID_FIRST_RED_AUDIENCE + 4
                || id >= FieldConfig.TAG_ID_FIRST_BLUE_AUDIENCE && id < FieldConfig.TAG_ID_FIRST_BLUE_AUDIENCE + 4;
    }

    /** The tag's index (0 to 3) in its CELL, in id order. */
    static int slot(int id) {
        for (int f : FIRSTS) {
            if (id >= f && id < f + 4) {
                return id - f;
            }
        }
        return -1;
    }

    /** Tips of {@code hive} whose swing started at or before {@code tNs}. */
    private int tipsStarted(int hive, long tNs) {
        int n = 0;
        while (n < tips[hive] && tipNs[hive][n] <= tNs) {
            n++;
        }
        return n;
    }

    /** The settled state at {@code tNs}: true for AUD UP. A state counts once its swing ends. */
    @Override
    public boolean audUpAt(int hive, long tNs) {
        if (live != null) {
            return live.audUp(hive);
        }
        int n = tipsStarted(hive, tNs);
        if (n > 0 && tNs < tipNs[hive][n - 1] + (long) (SWING_S * 1e9)) {
            n--;
        }
        return (n % 2 == 0) == startAudUp[hive];
    }

    /** True while {@code hive} swings or settles (the window {@code TAG_ON_MOVING_CELL} must cover). */
    @Override
    public boolean movingAt(int hive, long tNs) {
        if (live != null) {
            return live.moving(hive);
        }
        int n = tipsStarted(hive, tNs);
        return n > 0 && tNs < tipNs[hive][n - 1] + (long) ((SWING_S + SETTLE_S) * 1e9);
    }

    /** Tag center and face normal (team frame, m) at {@code tNs}; false for an unknown id. */
    boolean tagPose(int id, long tNs, double[] center, double[] normal) {
        int hive = hiveOf(id);
        if (hive < 0) {
            return false;
        }
        boolean aud = audienceCell(id);
        int n = live != null ? 0 : tipsStarted(hive, tNs);
        // The state before the last started tip (the start state flipped n - 1 times) and after it.
        boolean audUpBefore = n == 0 ? startAudUp[hive] || live != null : ((n - 1) % 2 == 0) == startAudUp[hive];
        boolean audUpAfter = n == 0 && live == null ? audUpBefore : !audUpBefore;
        double s = live != null ? 0.5 - 0.5 * live.state(hive, tNs) : n == 0 ? 0.0 : 1.0;
        double wobble = 0.0;
        if (n > 0) {
            double since = (tNs - tipNs[hive][n - 1]) * 1e-9;
            if (since < SWING_S) {
                double u = since / SWING_S;
                s = u * u * (3.0 - 2.0 * u);
            } else if (since < SWING_S + SETTLE_S) {
                double w = since - SWING_S;
                wobble = StrictMath.toRadians(WOBBLE_DEG) * StrictMath.exp(-w / WOBBLE_TAU_S)
                        * StrictMath.sin(2.0 * StrictMath.PI * w / WOBBLE_PERIOD_S);
            }
        }
        // In the pivot's y-z plane: (side, height) of this CELL's tag row before and after.
        double side = aud ? -1.0 : 1.0;
        boolean upBefore = aud == audUpBefore;
        boolean upAfter = aud == audUpAfter;
        double y0 = side * (upBefore ? FieldConfig.HIVE_TAG_ROW_UP_OUT_M : FieldConfig.HIVE_TAG_ROW_DOWN_OUT_M);
        double z0 = (upBefore ? FieldConfig.HIVE_TAG_ROW_UP_Z_M : FieldConfig.HIVE_TAG_ROW_DOWN_Z_M)
                - FieldConfig.HIVE_PIVOT_Z_M;
        double y1 = side * (upAfter ? FieldConfig.HIVE_TAG_ROW_UP_OUT_M : FieldConfig.HIVE_TAG_ROW_DOWN_OUT_M);
        double z1 = (upAfter ? FieldConfig.HIVE_TAG_ROW_UP_Z_M : FieldConfig.HIVE_TAG_ROW_DOWN_Z_M)
                - FieldConfig.HIVE_PIVOT_Z_M;
        double r0 = StrictMath.hypot(y0, z0);
        double r1 = StrictMath.hypot(y1, z1);
        double a0 = StrictMath.atan2(z0, y0);
        double a1 = StrictMath.atan2(z1, y1);
        double da = a1 - a0;
        if (da > StrictMath.PI) {
            da -= 2.0 * StrictMath.PI;
        } else if (da < -StrictMath.PI) {
            da += 2.0 * StrictMath.PI;
        }
        double a = a0 + s * da + wobble;
        double r = r0 + s * (r1 - r0);
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        double rowX = hive == RED ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M;
        int k = slot(id);
        double along = k == 0 ? -FieldConfig.TAG_OFFSET_ALONG_OUTER_M : k == 1 ? -FieldConfig.TAG_OFFSET_ALONG_INNER_M
                : k == 2 ? FieldConfig.TAG_OFFSET_ALONG_INNER_M : FieldConfig.TAG_OFFSET_ALONG_OUTER_M;
        center[0] = rowX + (aud ? along : -along);
        center[1] = mid + r * StrictMath.cos(a);
        center[2] = FieldConfig.HIVE_PIVOT_Z_M + r * StrictMath.sin(a);
        // Normal angle in the y-z plane: -90 deg is straight down, tipped toward the raised CELL (audience = -y).
        double nBefore = -StrictMath.PI / 2.0 + (audUpBefore ? -TAG_FACE_TILT_RAD : TAG_FACE_TILT_RAD);
        double nAfter = -StrictMath.PI / 2.0 + (audUpAfter ? -TAG_FACE_TILT_RAD : TAG_FACE_TILT_RAD);
        // Mid-swing the plates turn with the CELLs (half the row's swing at the middle) [est].
        double na = nBefore + s * (nAfter - nBefore) + (live != null ? 0.0 : 0.5 * da * StrictMath.sin(StrictMath.PI * s)) + wobble;
        // where the frame really stands
        double u = center[0] - mid;
        double v = center[1] - mid;
        center[0] = SimTruth.fieldX(u, v);
        center[1] = SimTruth.fieldY(u, v);
        center[2] += SimTruth.pivotZ - FieldConfig.HIVE_PIVOT_Z_M;
        normal[0] = -SimTruth.frameSin * StrictMath.cos(na);
        normal[1] = SimTruth.frameCos * StrictMath.cos(na);
        normal[2] = StrictMath.sin(na);
        return true;
    }
}
