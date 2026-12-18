package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The hit-or-miss enumeration of a volley into the up CELL (AUTO-PLANNER.md 7.1 and 7.2) over the fill table: 31 bins of
 * thirds of a POLLEN-equivalent (a POLLEN is 3 thirds, a NECTAR {@code PlannerConfig.nectarThirds()}). The CELL's tip
 * threshold is unknown inside the ramp: it is uniform between the ramp's low end (never tips at or below) and the
 * threshold (always tips at or above), so a ball that raises the fill from a to b tips the CELL with the hazard
 * (R(b) - R(a)) / (1 - R(a)). After the tipping ball the CELL swings: later balls of the volley are lost (the fire gate
 * refuses mid-tip), so the volley pauses once the CELL is at least {@code tipPauseP} likely tipping (7.2).
 * <p>
 * Known answers (POLLEN 0.85, NECTAR 0.80; {@code VolleyModelTest}): the starting CELL (5 eq) and 3 POLLEN 0.614, and 4
 * POLLEN 0.890; an empty CELL with 4 banked POLLEN then 4 more 0.273. Reused scratch; zero allocation; one instance
 * per thread.
 */
public final class VolleyModel {
    public static final int BINS = WorldView.FILL_BINS;
    public static final int MAX_BALLS = 4;

    private final double[] m = new double[BINS];
    private final double[] n = new double[BINS];

    /** P(the CELL tips during the volley). */
    public double pTip;
    /** Balls fired (the pause rule may keep some held). */
    public int fired;
    /** Fired POLLEN and NECTAR. */
    public int firedPollen;
    public int firedNectar;
    /** P(tipped) after each fired ball (index 0 = after the first). */
    public final double[] pTipAfter = new double[MAX_BALLS];
    /** Expected fill (POLLEN-equivalents) of the untipped CELL after the volley, given no tip. */
    public double fillEqGivenNoTip;
    /** Expected balls landed in the CELL given it did not tip (banked toward the next volley). */
    public double hitsGivenNoTip;

    /** The ramp CDF at a fill (thirds). */
    static double ramp(double thirds, double low, double thr) {
        if (thirds <= low) {
            return 0.0;
        }
        if (thirds >= thr) {
            return 1.0;
        }
        return (thirds - low) / (thr - low);
    }

    /**
     * Runs a volley: up to {@code maxBalls} balls, POLLEN first then NECTAR (the planner's order when the queue order is
     * unknown), from the untipped fill pmf {@code pmfIn} (normalized or not; it is normalized here).
     *
     * @param pmfIn       fill pmf of the up CELL given it has not tipped (31 bins)
     * @param nPollen     POLLEN held
     * @param nNectar     own NECTAR held
     * @param maxBalls    the most balls that may leave (time and rules)
     * @param pHitPollen  hit chance per POLLEN (spot and motion factors included)
     * @param pHitNectar  hit chance per NECTAR
     * @param pause       apply the pause rule
     * @param pmfOut      the untipped pmf after the volley, normalized (31 bins; may not be pmfIn)
     */
    public void volley(double[] pmfIn, int nPollen, int nNectar, int maxBalls, double pHitPollen, double pHitNectar,
                       PlannerConfig cfg, boolean pause, double[] pmfOut) {
        double low = cfg.rampLowThirds();
        double thr = cfg.thresholdThirds();
        int wN = cfg.nectarThirds();
        double sum = 0.0;
        for (int i = 0; i < BINS; i++) {
            double v = pmfIn[i];
            m[i] = v > 0.0 ? v : 0.0;
            sum += m[i];
        }
        if (sum <= 0.0) {
            m[0] = 1.0;
            sum = 1.0;
        }
        for (int i = 0; i < BINS; i++) {
            m[i] /= sum;
        }
        double tipped = 0.0;
        fired = 0;
        firedPollen = 0;
        firedNectar = 0;
        for (int k = 0; k < MAX_BALLS; k++) {
            pTipAfter[k] = 0.0;
        }
        int total = nPollen + nNectar;
        int limit = Math.min(Math.min(total, maxBalls), MAX_BALLS);
        for (int b = 0; b < limit; b++) {
            if (pause && b > 0 && tipped >= cfg.tipPauseP) {
                break;
            }
            boolean nectar = b >= nPollen;
            int w = nectar ? wN : 3;
            double p = nectar ? pHitNectar : pHitPollen;
            p = p < 0.0 ? 0.0 : p > 1.0 ? 1.0 : p;
            for (int i = 0; i < BINS; i++) {
                n[i] = (1.0 - p) * m[i];
            }
            for (int a = 0; a < BINS; a++) {
                double mass = m[a];
                if (mass <= 0.0) {
                    continue;
                }
                int to = a + w;
                if (to > BINS - 1) {
                    to = BINS - 1;
                }
                double ra = ramp(a, low, thr);
                double rb = ramp(a + w, low, thr);
                double h = ra >= 1.0 ? 1.0 : (rb - ra) / (1.0 - ra);
                tipped += p * mass * h;
                n[to] += p * mass * (1.0 - h);
            }
            System.arraycopy(n, 0, m, 0, BINS);
            fired++;
            if (nectar) {
                firedNectar++;
            } else {
                firedPollen++;
            }
            pTipAfter[b] = tipped;
        }
        pTip = tipped;
        double rest = 0.0;
        double eq = 0.0;
        for (int i = 0; i < BINS; i++) {
            rest += m[i];
            eq += m[i] * i;
        }
        if (rest > 1e-12) {
            for (int i = 0; i < BINS; i++) {
                pmfOut[i] = m[i] / rest;
            }
            fillEqGivenNoTip = eq / rest / 3.0;
        } else {
            for (int i = 0; i < BINS; i++) {
                pmfOut[i] = 0.0;
            }
            pmfOut[0] = 1.0;
            fillEqGivenNoTip = 0.0;
        }
        hitsGivenNoTip = Math.max(0.0, fillEqGivenNoTip - meanEq(pmfIn));
    }

    /** The mean fill (POLLEN-equivalents) of a pmf. */
    public static double meanEq(double[] pmf) {
        double s = 0.0;
        double eq = 0.0;
        for (int i = 0; i < BINS; i++) {
            s += pmf[i];
            eq += pmf[i] * i;
        }
        return s > 0.0 ? eq / s / 3.0 : 0.0;
    }

    /** P(the CELL has tipped already at this fill pmf): the ramp mass (a belief past the threshold). */
    public static double rampMass(double[] pmf, PlannerConfig cfg) {
        double s = 0.0;
        double r = 0.0;
        for (int i = 0; i < BINS; i++) {
            s += pmf[i];
            r += pmf[i] * ramp(i, cfg.rampLowThirds(), cfg.thresholdThirds());
        }
        return s > 0.0 ? r / s : 0.0;
    }

    /** Sets a pmf to a single bin. */
    public static void delta(double[] pmf, int bin) {
        for (int i = 0; i < BINS; i++) {
            pmf[i] = 0.0;
        }
        pmf[Math.max(0, Math.min(BINS - 1, bin))] = 1.0;
    }

    /**
     * The fewest further POLLEN-equivalents needed to make the tip likely (P at least {@code cfg.tipPauseP} with sure
     * hits): the planner's "balls to tip" for a pmf. Pure.
     */
    public static double eqToTip(double[] pmf, PlannerConfig cfg) {
        double mean = meanEq(pmf);
        double need = cfg.tipThresholdEq - mean;
        return need > 0.0 ? need : 0.0;
    }
}
