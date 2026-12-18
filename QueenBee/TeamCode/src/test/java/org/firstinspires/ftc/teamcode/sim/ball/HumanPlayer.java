package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;

/**
 * The human players' NECTAR (TEST-PLAN.md 6.5; manual 10.1, G426, G427): each alliance has 5 NECTAR in its ALLIANCE
 * AREA; one may be entered for each TIP of the alliance's own HIVE, and all that remain from 1:00 left. An entered
 * NECTAR is set down at rest inside the alliance's LOADING ZONE ({@code FieldConfig} zone, the blue one the half-turn
 * image of the red one) after the player's reaction time [est].
 */
public final class HumanPlayer {
    /** NECTAR per ALLIANCE AREA (manual 10.3.1). */
    public static final int AREA_NECTAR = 5;
    /** Time from the trigger to the ball on the tile (s) [est]. */
    public static final double REACTION_S = 3.0;
    /** Time between two entries of the 1:00 batch (s) [est]. */
    public static final double BATCH_GAP_S = 1.5;

    /** NECTAR still in each area (RED, BLUE). */
    public final int[] inArea = {AREA_NECTAR, AREA_NECTAR};
    /** Entries owed (by TIPs or the 1:00 batch) and the time the next may go (ns). */
    private final int[] owed = new int[2];
    private final long[] nextNs = new long[2];
    private final int[] tipsSeen = new int[2];
    private boolean batchDone;
    /** Entries made so far per alliance. */
    public final int[] entered = new int[2];
    /** On (a scenario may turn the human players off). */
    public boolean enabled = true;

    /** One check per physics step. {@code place} receives each entered NECTAR. */
    void step(long nowNs, MatchTimeline clock, Hives hives, Place place) {
        if (!enabled) {
            return;
        }
        for (int a = 0; a < 2; a++) {
            int tips = hives.tipsBy(a);
            while (tipsSeen[a] < tips) {
                tipsSeen[a]++;
                owe(a, nowNs);
            }
        }
        if (!batchDone && clock.teleopNs != MatchTimeline.UNSET
                && clock.leftS(nowNs) <= MatchTimeline.FLOWER_OPENS_LEFT_S && !clock.ended(nowNs)) {
            batchDone = true;
            for (int a = 0; a < 2; a++) {
                while (owed[a] < inArea[a]) {
                    owe(a, nowNs);
                }
            }
        }
        for (int a = 0; a < 2; a++) {
            if (owed[a] > 0 && inArea[a] > 0 && nowNs >= nextNs[a]) {
                Alliance al = a == 0 ? Alliance.RED : Alliance.BLUE;
                double[] p = slot(al, entered[a]);
                if (place.place(al, p[0], p[1], nowNs)) {
                    owed[a]--;
                    inArea[a]--;
                    entered[a]++;
                    nextNs[a] = nowNs + (long) (BATCH_GAP_S * 1e9);
                }
            }
        }
    }

    private void owe(int a, long nowNs) {
        if (owed[a] >= inArea[a]) {
            return;
        }
        owed[a]++;
        long at = nowNs + (long) (REACTION_S * 1e9);
        if (nextNs[a] < at) {
            nextNs[a] = at;
        }
    }

    /** A spot inside an alliance's LOADING ZONE for entry {@code k} (spread along the zone). */
    static double[] slot(Alliance a, int k) {
        double r = 0.5 * FieldConfig.PIECE_NECTAR_DIAMETER_M;
        double x = Math.max(r, 0.5 * (FieldConfig.ZONE_LOADING_RED_X_MIN_M + FieldConfig.ZONE_LOADING_RED_X_MAX_M));
        double y0 = FieldConfig.ZONE_LOADING_RED_Y_MIN_M + r;
        double y1 = FieldConfig.ZONE_LOADING_RED_Y_MAX_M - r;
        double y = y0 + (y1 - y0) * ((k % 5) / 4.0);
        if (a == Alliance.BLUE) {
            x = FieldConfig.FIELD_SIZE_M - x;
            y = FieldConfig.FIELD_SIZE_M - y;
        }
        return new double[]{x, y};
    }

    /** Puts an entered NECTAR on the field; false when there is no free ball slot. */
    interface Place {
        boolean place(Alliance a, double x, double y, long nowNs);
    }
}
