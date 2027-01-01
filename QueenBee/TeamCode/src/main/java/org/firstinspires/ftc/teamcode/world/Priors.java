package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.perception.BallTracker;
import org.firstinspires.ftc.teamcode.perception.StaticMap;

/**
 * Ball priors: tracks seeded where balls are known to be before the camera sees them. Our GARDEN's 4 POLLEN, a donor
 * partner's 4 staged pre-loads or a no-show's 4 in our LOADING ZONE, and in TeleOp our NECTAR there. A spill is not seeded:
 * its balls roll up to 1.8 m, so only the camera can place them. Positions are for red; blue is the half turn.
 */
public final class Priors {
    private static final int GROUP_GARDEN = 1;
    private static final int GROUP_PARTNER_DROP = 2;
    private static final int GROUP_LOADING_ZONE = 3;
    private static final int GROUP_THEIR_GARDEN = 4;
    /** How sure the other GARDEN is still untouched at the start of TELEOP [est]. */
    private static final double THEIR_GARDEN_CONF = 0.6;
    /** NECTAR an alliance can enter in all. */
    private static final int LOADING_ZONE_NECTAR = 5;
    private static final double LOADING_CONF = 0.6;
    /** TeleOp time (s) after which every remaining NECTAR may enter (G426). */
    private static final double LOADING_ALL_AFTER_S = 60.0;

    /** The donor's staged row: the first ball and the row's direction (red). */
    private static final double DROP_X_M = 0.116;
    private static final double DROP_Y_M = 1.882;
    private static final double DROP_HEADING_RAD = 0.0;

    private final BallTracker tracker;
    private boolean red = true;
    private int loadingSeeded;
    private boolean theirGarden;

    public Priors(BallTracker tracker) {
        this.tracker = tracker;
    }

    /** Seeds the start of a match in place of every earlier prior (INIT may change the answers). */
    public void seedStart(boolean redAlliance, PartnerPreset p) {
        red = redAlliance;
        tracker.removeSource(WorldView.SOURCE_PRIOR_GARDEN);
        tracker.removeSource(WorldView.SOURCE_PRIOR_PARTNER_DROP);
        tracker.removeSource(WorldView.SOURCE_PRIOR_LOADING_ZONE);
        loadingSeeded = 0;
        theirGarden = false;
        double r = FieldConfig.PIECE_POLLEN_DIAMETER_M / 2.0;
        double d = FieldConfig.PIECE_POLLEN_DIAMETER_M;
        double gardenConf = p == PartnerPreset.P5_TAKES_GARDEN ? FlowerBelief.CLAIM_AVAIL : 1.0;
        for (int k = 0; k < 4; k++) {
            double x = FieldConfig.ZONE_GARDEN_RED_X_MIN_M + r + k * d;
            double y = FieldConfig.ZONE_GARDEN_RED_Y_MIN_M + r;
            seed(x, y, BallKind.POLLEN, gardenConf, 0.03, WorldView.SOURCE_PRIOR_GARDEN, GROUP_GARDEN,
                    WorldView.GROUP_LANE, 0.0);
        }
        if (p == PartnerPreset.P7_NO_SHOW) {
            // a robot that never came leaves its 4 POLLEN in our LOADING ZONE, against the wall
            double mid = (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M) / 2.0;
            for (int k = 0; k < 4; k++) {
                seed(FieldConfig.ZONE_LOADING_RED_X_MIN_M + r, mid + (k - 1.5) * d, BallKind.POLLEN, 0.9, 0.05,
                        WorldView.SOURCE_PRIOR_LOADING_ZONE, GROUP_LOADING_ZONE, WorldView.GROUP_LANE, 0.0);
            }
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

    static final boolean SPILL = Boolean.getBoolean("spill");
    /** A guess at a spilled ball: over the target threshold only until the camera has had time to look [fit to the sim]. */
    private static final double SPILL_CONF = 0.4;
    private static final double SPILL_SIGMA_M = 0.3;
    /** Where spilled POLLEN come to rest, from under the CELL's aim point (m): sideways, and away from the HIVE [est]. */
    private static final double[][] SPILL_AT = {{0.0, 0.3}, {-0.45, 0.2}, {0.45, 0.2}, {-0.25, 0.7}, {0.25, 0.7}};

    /**
     * Our CELL on the audience or rear side has just tipped: weak guesses where its balls come to rest. The camera removes
     * the ones that are not there.
     */
    public void spill(boolean audienceSide, double tS) {
        if (!SPILL) {
            return;
        }
        double cx = red ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M;
        double out = audienceSide ? -1.0 : 1.0;
        double cy = FieldConfig.FIELD_SIZE_M / 2.0 + out * FieldConfig.HIVE_AIM_OUT_M;
        for (double[] at : SPILL_AT) {
            tracker.addPrior(cx + at[0], cy + out * at[1], BallKind.POLLEN, SPILL_CONF, SPILL_SIGMA_M,
                    WorldView.SOURCE_PRIOR_SPILL, -1, WorldView.GROUP_SINGLE, tS);
        }
    }

    public void tick(double tS, boolean auto, long allianceTipsInTeleop) {
        if (!auto) {
            if (!theirGarden) {
                theirGarden = true; // 4 POLLEN started there, and nobody has to take them; either alliance may (10.5.3)
                double r = FieldConfig.PIECE_POLLEN_DIAMETER_M / 2.0;
                for (int k = 0; k < 4; k++) {
                    seed(StaticMap.SIZE_M - FieldConfig.ZONE_GARDEN_RED_X_MIN_M - r * (1 + 2 * k),
                            StaticMap.SIZE_M - FieldConfig.ZONE_GARDEN_RED_Y_MIN_M - r, BallKind.POLLEN, THEIR_GARDEN_CONF, 0.05,
                            WorldView.SOURCE_PRIOR_WALL_ROW, GROUP_THEIR_GARDEN, WorldView.GROUP_LANE, tS);
                }
            }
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
}
