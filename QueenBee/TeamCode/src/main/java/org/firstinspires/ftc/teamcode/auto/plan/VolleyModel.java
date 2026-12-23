package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The hit-or-miss enumeration of a volley into the up CELL, over a fill table of thirds of a POLLEN-equivalent (a
 * POLLEN is 3 thirds). The tip threshold is taken as uniform inside the ramp, so a ball that raises the fill from a to
 * b tips the CELL with the hazard (R(b) - R(a)) / (1 - R(a)). Balls after the tipping one are lost, so the volley
 * pauses once a TIP is at least {@code tipPauseP} likely. Reused scratch, no allocation; one instance per thread.
 */
public final class VolleyModel {
    public static final int BINS = WorldView.FILL_BINS;
    public static final int MAX_BALLS = 4;

    private final double[] m = new double[BINS];
    private final double[] n = new double[BINS];

    /** P(the CELL tips during the volley). */
    public double pTip;
    /** Balls fired; the pause rule may keep some held. */
    public int fired;
    public int firedPollen;
    public int firedNectar;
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
     * Runs a volley of up to {@code maxBalls} balls, POLLEN first, from the untipped fill {@code pmfIn} (normalized
     * here). The hit chances include the spot and motion factors. {@code pmfOut} gets the normalized untipped fill
     * after it and may not be {@code pmfIn}.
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
int limit = Math.min(Math.min(nPollen + nNectar, maxBalls), MAX_BALLS);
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
int to = Math.min(a + w, BINS - 1);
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
        }
        pTip = tipped;
double rest = 0.0;
for (int i = 0; i < BINS; i++) {
    rest += m[i];
}
        if (rest > 1e-12) {
            for (int i = 0; i < BINS; i++) {
                pmfOut[i] = m[i] / rest;
    }
} else {
    delta(pmfOut, 0);
}
    }

    /** The mean fill (POLLEN-equivalents). */
    public static double meanEq(double[] pmf) {
        double s = 0.0;
        double eq = 0.0;
        for (int i = 0; i < BINS; i++) {
            s += pmf[i];
            eq += pmf[i] * i;
        }
        return s > 0.0 ? eq / s / 3.0 : 0.0;
    }

    public static void delta(double[] pmf, int bin) {
        for (int i = 0; i < BINS; i++) {
            pmf[i] = 0.0;
        }
        pmf[Math.max(0, Math.min(BINS - 1, bin))] = 1.0;
    }
}
