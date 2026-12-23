package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.perception.BallTracker;
import org.firstinspires.ftc.teamcode.perception.StaticMap;

/**
 * Ball priors: tracks seeded where balls are known to be before the camera sees them. Our GARDEN's 4 POLLEN, a donor
 * partner's 4 staged pre-loads, the spill under a tipped CELL, and in TeleOp our NECTAR in the LOADING ZONE. Positions are
 * for red; blue is the half turn.
 */
public final class Priors {
    private static final int GROUP_GARDEN = 1;
    private static final int GROUP_PARTNER_DROP = 2;
    private static final int GROUP_LOADING_ZONE = 3;
    private static final int GROUP_SPILL_BASE = 10;
    /** Spill center: out from the pivot plane (y = S/2) toward the tipped side. */
    private static final double SPILL_OUT_M = 30.5 * 0.0254;
    /** Spill cluster radius, and the sigma and confidence of each of its balls. */
    private static final double SPILL_RADIUS_M = 0.30;
    private static final double SPILL_SIGMA_M = 0.125;
    private static final double SPILL_CONF = 0.35;
    private static final int SPILL_MAX = 10;
    /** NECTAR an alliance can enter in all. */
    private static final int LOADING_ZONE_NECTAR = 5;
    private static final double LOADING_CONF = 0.6;
    /** TeleOp time (s) after which every remaining NECTAR may enter (G426). */
    private static final double LOADING_ALL_AFTER_S = 60.0;

    /** The donor's staged row: the first ball and the row's direction (red). */
    private static final double DROP_X_M = 0.04;
    private static final double DROP_Y_M = 0.70;
    private static final double DROP_HEADING_RAD = StrictMath.toRadians(90.0);

    private final BallTracker tracker;
    private boolean red = true;
    private int loadingSeeded;
    // one pending spill: a TIP before it settles seeds it early
    private boolean spillPending;
    private double spillReadyS;
    private double spillX;
    private double spillY;
    private int spillPollen;
    private int spillNectar;
    private boolean spillNectarRed;
    private int spillGroup = GROUP_SPILL_BASE;

    public Priors(BallTracker tracker) {
        this.tracker = tracker;
    }

    /** Seeds the start of a match in place of every earlier prior (INIT may change the answers). */
    public void seedStart(boolean redAlliance, PartnerPreset p) {
        red = redAlliance;
        tracker.removeSource(WorldView.SOURCE_PRIOR_GARDEN);
        tracker.removeSource(WorldView.SOURCE_PRIOR_PARTNER_DROP);
        tracker.removeSource(WorldView.SOURCE_PRIOR_LOADING_ZONE);
        tracker.removeSource(WorldView.SOURCE_PRIOR_SPILL);
        loadingSeeded = 0;
        spillPending = false;
        double r = FieldConfig.PIECE_POLLEN_DIAMETER_M / 2.0;
        double d = FieldConfig.PIECE_POLLEN_DIAMETER_M;
        double gardenConf = p == PartnerPreset.P5_TAKES_GARDEN ? FlowerBelief.CLAIM_AVAIL : 1.0;
        for (int k = 0; k < 4; k++) {
            double x = FieldConfig.ZONE_GARDEN_RED_X_MIN_M + r + k * d;
            double y = FieldConfig.ZONE_GARDEN_RED_Y_MIN_M + r;
            seed(x, y, BallKind.POLLEN, gardenConf, 0.03, WorldView.SOURCE_PRIOR_GARDEN, GROUP_GARDEN,
                    WorldView.GROUP_LANE, 0.0);
        }
        if (p == PartnerPreset.P6_DONOR) {
            double cx = StrictMath.cos(DROP_HEADING_RAD);
            double sy = StrictMath.sin(DROP_HEADING_RAD);
            for (int k = 0; k < 4; k++) {
                seed(DROP_X_M + cx * k * d, DROP_Y_M + sy * k * d, BallKind.POLLEN, 0.9, 0.05,
                        WorldView.SOURCE_PRIOR_PARTNER_DROP, GROUP_PARTNER_DROP, WorldView.GROUP_LANE, 0.0);
            }
        }
    }

    /** Seeds a red-frame point for our alliance (half turn for blue). */
    private void seed(double xRed, double yRed, BallKind k, double c, double sigma, int src, int grp, int shp,
                      double tS) {
        double x = red ? xRed : StaticMap.SIZE_M - xRed;
        double y = red ? yRed : StaticMap.SIZE_M - yRed;
        tracker.addPrior(x, y, k, c, sigma, src, grp, shp, tS);
    }

    /**
     * A TIP of the red or blue HIVE, {@code audience} its up side before the tip: its spill, with that HIVE's NECTAR color,
     * is seeded at {@code readyS}.
     */
    public void onTip(boolean redHive, boolean audience, double pollen, double nectar, double readyS) {
        if (spillPending) {
            seedSpill();
        }
        spillPending = true;
        spillReadyS = readyS;
        spillX = redHive ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M;
        spillY = StaticMap.MID_M + (audience ? -SPILL_OUT_M : SPILL_OUT_M);
        spillPollen = (int) Math.round(Math.max(0.0, pollen));
        spillNectar = (int) Math.round(Math.max(0.0, nectar));
        spillNectarRed = redHive;
    }

    public void tick(double tS, boolean auto, long allianceTipsInTeleop) {
        if (spillPending && tS >= spillReadyS) {
            seedSpill();
        }
        if (!auto) {
            long allowed = tS >= LOADING_ALL_AFTER_S ? LOADING_ZONE_NECTAR
                    : Math.min(allianceTipsInTeleop, LOADING_ZONE_NECTAR);
            while (loadingSeeded < allowed) {
                double xRed = (FieldConfig.ZONE_LOADING_RED_X_MIN_M + FieldConfig.ZONE_LOADING_RED_X_MAX_M) / 2.0;
                double y0 = FieldConfig.ZONE_LOADING_RED_Y_MIN_M + 0.08;
                double yRed = y0 + loadingSeeded * 0.10;
                seed(xRed, yRed, red ? BallKind.NECTAR_RED : BallKind.NECTAR_BLUE, LOADING_CONF, 0.12,
                        WorldView.SOURCE_PRIOR_LOADING_ZONE, GROUP_LOADING_ZONE, WorldView.GROUP_CLUSTER, tS);
                loadingSeeded++;
            }
        }
    }

    private void seedSpill() {
        spillPending = false;
        int total = Math.min(SPILL_MAX, spillPollen + spillNectar);
        int grp = spillGroup;
        spillGroup = spillGroup >= GROUP_SPILL_BASE + 80 ? GROUP_SPILL_BASE : spillGroup + 1;
        for (int k = 0; k < total; k++) {
            // a sunflower layout covers the disc evenly
            double rr = SPILL_RADIUS_M * Math.sqrt((k + 0.5) / total);
            double a = k * 2.399963229728653;
            double x = spillX + rr * StrictMath.cos(a);
            double y = spillY + rr * StrictMath.sin(a);
            BallKind kind = k < spillNectar ? (spillNectarRed ? BallKind.NECTAR_RED : BallKind.NECTAR_BLUE)
                    : BallKind.POLLEN;
            if (!StaticMap.ballPossible(x, y, 0.0)) {
                continue;
            }
            tracker.addPrior(x, y, kind, SPILL_CONF, SPILL_SIGMA_M, WorldView.SOURCE_PRIOR_SPILL, grp,
                    WorldView.GROUP_CLUSTER, spillReadyS);
        }
    }
}
