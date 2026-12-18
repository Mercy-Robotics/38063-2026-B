package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.perception.BallTracker;
import org.firstinspires.ftc.teamcode.perception.StaticMap;

/**
 * Ball priors (AUTONOMY.md 4.1, 4.5; AUTO-PLANNER.md 4.3): tracks seeded where balls are known to be before the camera
 * sees them. Positions are game-manual values for red and the half turn for blue.
 * <ul>
 *   <li><b>GARDEN</b>: our 4 POLLEN in a line against the audience wall from the GARDEN corner (manual 10.3.1), a lane;
 *       a GARDEN the partner claims (P5) starts at {@code CLAIM_AVAIL}.</li>
 *   <li><b>Partner drop</b> (P6 donor): its 4 pre-loads in a row at the INIT spot ({@code World.P6_DROP_*}), ready at
 *       0 s, a lane.</li>
 *   <li><b>Spill</b>: after each TIP, the tipped CELL's expected POLLEN and NECTAR in a cluster under the CELL that went
 *       down (center about 30.5 in out from the pivot plane on the HIVE's axis [est]), once the spill has settled.</li>
 *   <li><b>LOADING ZONE</b> (TeleOp): one own NECTAR per alliance TIP, and every remaining one with 60 s left (G426).</li>
 * </ul>
 * Pure, allocation-free.
 */
public final class Priors {
    public static final int GROUP_GARDEN = 1;
    public static final int GROUP_PARTNER_DROP = 2;
    public static final int GROUP_LOADING_ZONE = 3;
    public static final int GROUP_SPILL_BASE = 10;
    /** Spill center: out from the pivot plane (y = S/2) toward the tipped side [est, AUTO-PLANNER.md 4.3]. */
    public static final double SPILL_OUT_M = 30.5 * 0.0254;
    /** Spill cluster radius (m) and the sigma and confidence of each spill prior [est]. */
    public static final double SPILL_RADIUS_M = 0.30;
    public static final double SPILL_SIGMA_M = 0.25;
    public static final double SPILL_CONF = 0.35;
    /** At most this many priors per spill. */
    public static final int SPILL_MAX = 10;
    /** NECTAR an alliance can enter in all (manual 10.1). */
    public static final int LOADING_ZONE_NECTAR = 5;
    public static final double LOADING_CONF = 0.6;
    /** TeleOp time (s) after which every remaining NECTAR may enter (60 s left of 120). */
    public static final double LOADING_ALL_AFTER_S = 60.0;

    private final BallTracker tracker;
    private boolean red = true;
    private int loadingSeeded;
    // A pending spill (one at a time; a second TIP before the first settles replaces it after seeding the first).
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

    /** Seeds the start of a match (GARDEN, partner drop). Removes earlier start priors (INIT may change the answers). */
    public void seedStart(boolean redAlliance, PartnerPreset p, double claimAvail, double dropXM, double dropYM,
                          double dropHeadingRad, double tS) {
        red = redAlliance;
        tracker.removeSource(WorldView.SOURCE_PRIOR_GARDEN);
        tracker.removeSource(WorldView.SOURCE_PRIOR_PARTNER_DROP);
        tracker.removeSource(WorldView.SOURCE_PRIOR_LOADING_ZONE);
        tracker.removeSource(WorldView.SOURCE_PRIOR_SPILL);
        loadingSeeded = 0;
        spillPending = false;
        double r = FieldConfig.PIECE_POLLEN_DIAMETER_M / 2.0;
        double d = FieldConfig.PIECE_POLLEN_DIAMETER_M;
        double gardenConf = p == PartnerPreset.P5_TAKES_GARDEN ? claimAvail : 1.0;
        for (int k = 0; k < 4; k++) {
            double x = FieldConfig.ZONE_GARDEN_RED_X_MIN_M + r + k * d;
            double y = FieldConfig.ZONE_GARDEN_RED_Y_MIN_M + r;
            seed(x, y, BallKind.POLLEN, gardenConf, 0.03, WorldView.SOURCE_PRIOR_GARDEN, GROUP_GARDEN,
                    WorldView.GROUP_LANE, tS);
        }
        if (p == PartnerPreset.P6_DONOR) {
            double cx = StrictMath.cos(dropHeadingRad);
            double sy = StrictMath.sin(dropHeadingRad);
            for (int k = 0; k < 4; k++) {
                seed(dropXM + cx * k * d, dropYM + sy * k * d, BallKind.POLLEN, 0.9, 0.05,
                        WorldView.SOURCE_PRIOR_PARTNER_DROP, GROUP_PARTNER_DROP, WorldView.GROUP_LANE, tS);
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
     * A TIP of HIVE {@code redHive} whose up side was the audience side ({@code audience}): its spill of about
     * {@code pollen} POLLEN and {@code nectar} NECTAR of that HIVE's color is seeded at {@code readyS}.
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

    /** Time passes: a settled spill is seeded; LOADING ZONE NECTAR appear in TeleOp. */
    public void tick(double tS, boolean auto, long allianceTipsInTeleop) {
        if (spillPending && tS >= spillReadyS) {
            seedSpill();
        }
        if (!auto) {
            long allowed = allianceTipsInTeleop;
            if (tS >= LOADING_ALL_AFTER_S) {
                allowed = LOADING_ZONE_NECTAR;
            }
            allowed = Math.min(allowed, LOADING_ZONE_NECTAR);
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
            // A sunflower layout: even cover of the disc, the same every time.
            double rr = SPILL_RADIUS_M * Math.sqrt((k + 0.5) / total);
            double a = k * 2.399963229728653;
            double x = spillX + rr * StrictMath.cos(a);
            double y = spillY + rr * StrictMath.sin(a);
            BallKind kind = k < spillNectar ? (spillNectarRed ? BallKind.NECTAR_RED : BallKind.NECTAR_BLUE)
                    : BallKind.POLLEN;
            if (!StaticMap.ballPossible(x, y, 0.0)) {
                continue;
            }
            tracker.addPrior(x, y, kind, SPILL_CONF, SPILL_SIGMA_M * 0.5, WorldView.SOURCE_PRIOR_SPILL, grp,
                    WorldView.GROUP_CLUSTER, spillReadyS);
        }
    }

    public boolean spillPending() {
        return spillPending;
    }

    public int loadingSeeded() {
        return loadingSeeded;
    }
}
