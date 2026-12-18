package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.perception.StaticMap;

/**
 * Each FLOWER's POLLEN belief (AUTONOMY.md 4.4): the expected POLLEN left ({@code pollenMean}, 0 to 4), a state (FULL,
 * PARTIAL, RELEASED, UNKNOWN), whether a camera check is fresh, and when it was last checked. Indices are relative to our
 * alliance ({@link WorldView#FLOWER_OUR_WALL} and so on); {@link #fieldIndex} maps one to the static map's index.
 * <ul>
 *   <li>Start: all four FULL with 4 POLLEN; with an unknown partner (P0) our two hold {@code P0_AVAIL} x 4 for us.</li>
 *   <li>Our pulls are exact (S2 counts): one POLLEN off per pull.</li>
 *   <li>Partner claims (P3 takes our wall FLOWER after its TIP) make that FLOWER UNKNOWN with {@code CLAIM_AVAIL} x 4.</li>
 *   <li>TeleOp: a robot at a FLOWER's retrieval side for {@code FLOWER_DWELL_S} halves its expected POLLEN; a FLOWER
 *       unchecked for {@code FLOWER_STALE_S} becomes UNKNOWN.</li>
 *   <li>A camera check sets the count and stamps it FRESH.</li>
 * </ul>
 * Pure, allocation-free.
 */
public final class FlowerBelief {
    public static final int N = WorldView.FLOWERS;
    public static final int START_POLLEN = 4;
    /** A check is FRESH this long (s). */
    public static final double FRESH_S = 5.0;
    /** P3: the partner takes our wall FLOWER by this AUTO time [est]. */
    public static final double P3_CLAIM_S = 14.0;
    /** The retrieval side: this far out from the wall along the FLOWER's normal (m), and the radius around it. */
    public static final double ACCESS_OUT_M = 0.35;
    public static final double ACCESS_RADIUS_M = 0.35;

    private final double[] mean = new double[N];
    private final FlowerState[] state = new FlowerState[N];
    private final boolean[] fresh = new boolean[N];
    private final double[] lastCheckS = new double[N];
    private final double[] lastEvidenceS = new double[N];
    private final double[] dwellS = new double[N];
    private final boolean[] checked = new boolean[N];
    private final int[] field = new int[N];
    private boolean red = true;
    private PartnerPreset partner = PartnerPreset.P0_UNKNOWN;
    private boolean claimApplied;

    public FlowerBelief() {
        reset(true, PartnerPreset.P0_UNKNOWN, 0.7);
    }

    /** The start of a match for our alliance and partner preset. */
    public void reset(boolean redAlliance, PartnerPreset p, double p0Avail) {
        red = redAlliance;
        partner = p != null ? p : PartnerPreset.P0_UNKNOWN;
        // Static map order: 0 red wall, 1 rear, 2 blue wall, 3 audience. Red's rear FLOWER's half-turn is the audience one.
        field[WorldView.FLOWER_OUR_WALL] = red ? 0 : 2;
        field[WorldView.FLOWER_OUR_REAR] = red ? 1 : 3;
        field[WorldView.FLOWER_THEIR_WALL] = red ? 2 : 0;
        field[WorldView.FLOWER_THEIR_REAR] = red ? 3 : 1;
        for (int f = 0; f < N; f++) {
            mean[f] = START_POLLEN;
            state[f] = FlowerState.FULL;
            fresh[f] = false;
            lastCheckS[f] = 0.0;
            lastEvidenceS[f] = 0.0;
            dwellS[f] = 0.0;
            checked[f] = false;
        }
        if (partner == PartnerPreset.P0_UNKNOWN) {
            mean[WorldView.FLOWER_OUR_WALL] = START_POLLEN * p0Avail;
            mean[WorldView.FLOWER_OUR_REAR] = START_POLLEN * p0Avail;
        }
        claimApplied = false;
    }

    /** The static map index ({@code StaticMap.flowerX}) of relative FLOWER {@code f}. */
    public int fieldIndex(int f) {
        return field[f];
    }

    /** The relative index of static map FLOWER {@code fieldIndex}. */
    public int relativeIndex(int fieldIndex) {
        for (int f = 0; f < N; f++) {
            if (field[f] == fieldIndex) {
                return f;
            }
        }
        return -1;
    }

    /** One POLLEN pulled by us from FLOWER {@code f} (S2 counted it). */
    public void onOurPull(int f, double tS) {
        mean[f] = Math.max(0.0, mean[f] - 1.0);
        lastEvidenceS[f] = tS;
        restate(f);
    }

    /** A camera check of FLOWER {@code f} saw {@code count} POLLEN. */
    public void onCheck(int f, int count, double tS) {
        mean[f] = Math.max(0, Math.min(START_POLLEN, count));
        checked[f] = true;
        lastCheckS[f] = tS;
        lastEvidenceS[f] = tS;
        restate(f);
    }

    /**
     * A camera check of FLOWER {@code f} saw its bottom {@code atLeast} slots all holding POLLEN (the upper slots out of
     * view): at least that many, so the mean rises to it and a RELEASED belief is wrong.
     */
    public void onCheckAtLeast(int f, int atLeast, double tS) {
        mean[f] = Math.max(mean[f], Math.min(START_POLLEN, atLeast));
        checked[f] = true;
        lastCheckS[f] = tS;
        lastEvidenceS[f] = tS;
        restate(f);
    }

    /**
     * Time passes: the partner claim (AUTO), robot dwell at the retrieval sides (TeleOp; {@code robots} may be null),
     * staleness, freshness.
     */
    public void tick(double tS, double dtS, boolean auto, WorldView robots, double dwellNeedS, double staleS,
                     double claimAvail) {
        if (auto && !claimApplied && partner == PartnerPreset.P3_TIPS_THEN_FLOWER && tS >= P3_CLAIM_S) {
            claimApplied = true;
            int f = WorldView.FLOWER_OUR_WALL;
            if (lastEvidenceS[f] < P3_CLAIM_S - 6.0) {
                mean[f] = START_POLLEN * claimAvail;
                state[f] = FlowerState.UNKNOWN;
            }
        }
        for (int f = 0; f < N; f++) {
            fresh[f] = checked[f] && tS - lastCheckS[f] <= FRESH_S;
            if (auto) {
                continue;
            }
            boolean someone = robots != null && robotAtAccess(f, robots);
            dwellS[f] = someone ? dwellS[f] + dtS : 0.0;
            if (dwellS[f] >= dwellNeedS && mean[f] > 0.0) {
                dwellS[f] = 0.0;
                mean[f] *= 0.5;
                lastEvidenceS[f] = tS;
                state[f] = mean[f] < 0.5 ? FlowerState.RELEASED : FlowerState.UNKNOWN;
            } else if (state[f] != FlowerState.RELEASED && state[f] != FlowerState.UNKNOWN
                    && tS - lastEvidenceS[f] > staleS) {
                state[f] = FlowerState.UNKNOWN;
            }
        }
    }

    private boolean robotAtAccess(int f, WorldView robots) {
        int fi = field[f];
        double ax = StaticMap.flowerX(fi);
        double ay = StaticMap.flowerY(fi);
        // The retrieval side is out from the wall along the FLOWER's normal.
        if (StaticMap.flowerOnSideWall(fi)) {
            ax += ax < StaticMap.MID_M ? ACCESS_OUT_M : -ACCESS_OUT_M;
        } else {
            ay += ay < StaticMap.MID_M ? ACCESS_OUT_M : -ACCESS_OUT_M;
        }
        for (int k = 0; k < robots.robotCount(); k++) {
            double ex = robots.robotXM(k) - ax;
            double ey = robots.robotYM(k) - ay;
            double r = ACCESS_RADIUS_M + robots.robotRadiusM(k) * 0.5;
            if (ex * ex + ey * ey <= r * r) {
                return true;
            }
        }
        return false;
    }

    private void restate(int f) {
        if (mean[f] <= 0.25) {
            state[f] = FlowerState.RELEASED;
        } else if (mean[f] >= START_POLLEN - 0.25) {
            state[f] = FlowerState.FULL;
        } else {
            state[f] = FlowerState.PARTIAL;
        }
    }

    public double pollenMean(int f) {
        return mean[f];
    }

    public FlowerState state(int f) {
        return state[f];
    }

    public boolean fresh(int f) {
        return fresh[f];
    }

    public double lastCheckS(int f) {
        return lastCheckS[f];
    }

    /** Copies the beliefs into {@code out}. */
    public void publish(WorldTable out) {
        for (int f = 0; f < N; f++) {
            out.flowerState[f] = state[f];
            out.flowerPollenMean[f] = mean[f];
            out.flowerFresh[f] = fresh[f];
            out.flowerLastCheckS[f] = lastCheckS[f];
        }
    }
}
