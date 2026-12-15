package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * The live drift and error meter (LOCALIZATION.md 13.2; the skeleton's {@code PoseDrift} becomes this). Every loop it
 * adds the odometry distance and turn, the correction totals, and the gap between the best pose and the raw odometry
 * through the start offset; every update record adds its innovation, NIS, and reason count. The drift-rate flag
 * {@link #drifting()} (championship L9) is the slope of that gap over a 1 s window sampled at 20 Hz (at least 8 samples
 * over 0.4 s): on above {@code onMps}, off below {@code offMps}; one sample stepping more than {@code stepM} is a
 * relocalization, not drift, and restarts the window. Counters only; no allocation after construction. Pure Java.
 */
@PortedFrom("skeleton:logic/field/PoseDrift.java")
public final class DriftMeter {
    /** Sources tracked for innovation and NIS (matches {@link UpdateRecord} source codes 1 to 4). */
    public static final int SOURCES = 5;
    /** Rolling window for NIS (updates). */
    public static final int NIS_WINDOW = 50;
    /** Drift window samples (1 s at 20 Hz). */
    public static final int WINDOW = 20;
    /** Drift samples are taken this often (ns; 20 Hz). */
    public static final long SAMPLE_NS = 50_000_000L;
    /** Fewest samples for a slope. */
    public static final int MIN_SAMPLES = 8;
    /** Shortest span for a slope (s). */
    public static final double MIN_SPAN_S = 0.4;
    /** Rolling drift-rate window (s; 13.2 "also as a rolling 20 s value"). */
    public static final double ROLLING_S = 20.0;

    private double onMps = 0.025;
    private double offMps = 0.015;
    private double stepM = 0.05;

    private double distM;
    private double turnRad;
    private double corrX;
    private double corrY;
    private double corrH;

    // drift window
    private final long[] wt = new long[WINDOW];
    private final double[] wx = new double[WINDOW];
    private final double[] wy = new double[WINDOW];
    private int wHead = -1;
    private int wSize;
    private long nextSampleNs = Long.MIN_VALUE;
    private boolean drifting;
    private double slopeMps;
    private int relocalizations;

    // rolling 20 s distance and correction (one bucket per second)
    private final double[] bucketDist = new double[20];
    private final double[] bucketCorr = new double[20];
    private long bucketStartNs = Long.MIN_VALUE;
    private int bucket;

    // per source
    private final long[] nuCount = new long[SOURCES];
    private final double[] nuSum = new double[SOURCES];
    private final double[] nuSq = new double[SOURCES];
    private final double[] nuMax = new double[SOURCES];
    private final double[][] nis = new double[SOURCES][NIS_WINDOW];
    private final int[] nisHead = new int[SOURCES];
    private final int[] nisSize = new int[SOURCES];
    private final double[] nisSum = new double[SOURCES];
    private final long[] accepted = new long[SOURCES];
    private final long[] reasonCounts = new long[RejectReason.values().length];

    // coverage, sigma, tilt, cam
    private double timeS;
    private double fixCoveredS;
    private double fixFreshS;
    private double maxPosSigmaM;
    private double maxHeadSigmaRad;
    private double tiltedS;
    private double tiltUnknownS;
    private double camResidSum;
    private long camResidCount;
    private final long[] estCounts = new long[16];
    private double maxShadowOffsetM;

    /** The DRIFTING flag limits (m/s, m/s, m). */
    public void setLimits(double onMps, double offMps, double stepM) {
        this.onMps = onMps;
        this.offMps = offMps;
        this.stepM = stepM;
    }

    /** Back to zero (a new START). */
    public void reset() {
        distM = 0;
        turnRad = 0;
        corrX = 0;
        corrY = 0;
        corrH = 0;
        wHead = -1;
        wSize = 0;
        nextSampleNs = Long.MIN_VALUE;
        drifting = false;
        slopeMps = 0;
        relocalizations = 0;
        for (int i = 0; i < bucketDist.length; i++) {
            bucketDist[i] = 0;
            bucketCorr[i] = 0;
        }
        bucketStartNs = Long.MIN_VALUE;
        bucket = 0;
        for (int s = 0; s < SOURCES; s++) {
            nuCount[s] = 0;
            nuSum[s] = 0;
            nuSq[s] = 0;
            nuMax[s] = 0;
            nisHead[s] = 0;
            nisSize[s] = 0;
            nisSum[s] = 0;
            accepted[s] = 0;
        }
        for (int i = 0; i < reasonCounts.length; i++) {
            reasonCounts[i] = 0;
        }
        for (int i = 0; i < estCounts.length; i++) {
            estCounts[i] = 0;
        }
        timeS = 0;
        fixCoveredS = 0;
        fixFreshS = 0;
        maxPosSigmaM = 0;
        maxHeadSigmaRad = 0;
        tiltedS = 0;
        tiltUnknownS = 0;
        camResidSum = 0;
        camResidCount = 0;
        maxShadowOffsetM = 0;
    }

    /**
     * One loop.
     *
     * @param dsM          odometry distance this loop
     * @param dthRad       odometry turn this loop
     * @param corrDx       correction added to the best pose this loop (m, m, rad)
     * @param gapXM        best pose minus the raw odometry through the start offset (m)
     * @param fixAgeS      {@code PoseState.fixAgeS}
     * @param fixMaxAgeS   {@code FIX_MAX_AGE_S}
     */
    public void loop(long nowNs, double dtS, double dsM, double dthRad, double corrDx, double corrDy, double corrDh,
                     double gapXM, double gapYM, double fixAgeS, double fixMaxAgeS, double posSigmaM,
                     double headSigmaRad, TiltState tilt) {
        distM += dsM;
        turnRad += Math.abs(dthRad);
        corrX += corrDx;
        corrY += corrDy;
        corrH += corrDh;
        timeS += dtS;
        if (fixAgeS <= fixMaxAgeS) {
            fixCoveredS += dtS;
        }
        if (fixAgeS <= 0.5) {
            fixFreshS += dtS;
        }
        if (posSigmaM > maxPosSigmaM) {
            maxPosSigmaM = posSigmaM;
        }
        if (headSigmaRad > maxHeadSigmaRad) {
            maxHeadSigmaRad = headSigmaRad;
        }
        if (tilt == TiltState.TILTED) {
            tiltedS += dtS;
        } else if (tilt == TiltState.TILT_UNKNOWN) {
            tiltUnknownS += dtS;
        }
        // rolling buckets
        if (bucketStartNs == Long.MIN_VALUE) {
            bucketStartNs = nowNs;
        }
        while (nowNs - bucketStartNs >= 1_000_000_000L) {
            bucket = (bucket + 1) % bucketDist.length;
            bucketDist[bucket] = 0;
            bucketCorr[bucket] = 0;
            bucketStartNs += 1_000_000_000L;
        }
        bucketDist[bucket] += dsM;
        bucketCorr[bucket] += Math.sqrt(corrDx * corrDx + corrDy * corrDy);
        // drift window at 20 Hz
        if (nextSampleNs == Long.MIN_VALUE || nowNs >= nextSampleNs) {
            nextSampleNs = nowNs + SAMPLE_NS;
            if (wSize > 0) {
                double sx = gapXM - wx[wHead];
                double sy = gapYM - wy[wHead];
                if (Math.sqrt(sx * sx + sy * sy) > stepM) {
                    wSize = 0;
                    relocalizations++;
                }
            }
            wHead = (wHead + 1) % WINDOW;
            wt[wHead] = nowNs;
            wx[wHead] = gapXM;
            wy[wHead] = gapYM;
            if (wSize < WINDOW) {
                wSize++;
            }
            slopeMps = slope();
            if (!drifting && slopeMps > onMps) {
                drifting = true;
            } else if (drifting && slopeMps < offMps) {
                drifting = false;
            }
        }
    }

    /** Adds one update record's numbers (innovation, NIS, reason). */
    public void record(UpdateRecord r) {
        int s = r.source;
        if (s <= 0 || s >= SOURCES) {
            if (r.reason != null && r.reason != RejectReason.NONE) {
                reasonCounts[r.reason.ordinal()]++;
            }
            return;
        }
        if (r.accepted) {
            accepted[s]++;
            double nu = r.nu;
            nuCount[s]++;
            nuSum[s] += nu;
            nuSq[s] += nu * nu;
            if (Math.abs(nu) > nuMax[s]) {
                nuMax[s] = Math.abs(nu);
            }
            if (!Double.isNaN(r.d2) && r.dof > 0) {
                double v = r.d2 / r.dof;
                if (nisSize[s] == NIS_WINDOW) {
                    nisSum[s] -= nis[s][nisHead[s]];
                } else {
                    nisSize[s]++;
                }
                nis[s][nisHead[s]] = v;
                nisSum[s] += v;
                nisHead[s] = (nisHead[s] + 1) % NIS_WINDOW;
            }
        } else if (r.reason != null) {
            reasonCounts[r.reason.ordinal()]++;
        }
        if (r.estDecision >= 0 && r.estDecision < estCounts.length) {
            estCounts[r.estDecision]++;
        }
    }

    /** Adds the low-passed FULL-mode camera yaw residual (the turret zero check). */
    public void camYawResid(double residRad) {
        camResidSum += residRad;
        camResidCount++;
    }

    /** Notes the SHADOW offset size (how far the estimator's correction is from T, m). */
    public void shadowOffset(double offsetM) {
        if (offsetM > maxShadowOffsetM) {
            maxShadowOffsetM = offsetM;
        }
    }

    private double slope() {
        if (wSize < MIN_SAMPLES) {
            return 0.0;
        }
        int oldest = (wHead - wSize + 1 + WINDOW) % WINDOW;
        double span = (wt[wHead] - wt[oldest]) * 1e-9;
        if (span < MIN_SPAN_S) {
            return 0.0;
        }
        double mt = 0;
        double mx = 0;
        double my = 0;
        for (int k = 0; k < wSize; k++) {
            int i = (oldest + k) % WINDOW;
            mt += (wt[i] - wt[oldest]) * 1e-9;
            mx += wx[i];
            my += wy[i];
        }
        mt /= wSize;
        mx /= wSize;
        my /= wSize;
        double stt = 0;
        double stx = 0;
        double sty = 0;
        for (int k = 0; k < wSize; k++) {
            int i = (oldest + k) % WINDOW;
            double dt = (wt[i] - wt[oldest]) * 1e-9 - mt;
            stt += dt * dt;
            stx += dt * (wx[i] - mx);
            sty += dt * (wy[i] - my);
        }
        if (!(stt > 0)) {
            return 0.0;
        }
        double ax = stx / stt;
        double ay = sty / stt;
        return Math.sqrt(ax * ax + ay * ay);
    }

    public boolean drifting() {
        return drifting;
    }

    /** The gap slope (m/s) behind {@link #drifting()}. */
    public double driftSlopeMps() {
        return slopeMps;
    }

    /** Window restarts on a step (relocalizations seen). */
    public int relocalizations() {
        return relocalizations;
    }

    public double distanceM() {
        return distM;
    }

    public double turnRad() {
        return turnRad;
    }

    /** |correctionTotal_xy| per meter driven (m/m; times 1000 for mm/m); 0 before 0.1 m. */
    public double driftPerMeter() {
        return distM < 0.1 ? 0.0 : Math.sqrt(corrX * corrX + corrY * corrY) / distM;
    }

    /** |correctionTotal_h| per full turn (rad per turn); 0 before a quarter turn. */
    public double headingDriftPerTurnRad() {
        return turnRad < 0.5 * Math.PI ? 0.0 : Math.abs(corrH) / (turnRad / (2.0 * Math.PI));
    }

    /** The rolling 20 s correction per meter (m/m). */
    public double rollingDriftPerMeter() {
        double d = 0;
        double c = 0;
        for (int i = 0; i < bucketDist.length; i++) {
            d += bucketDist[i];
            c += bucketCorr[i];
        }
        return d < 0.1 ? 0.0 : c / d;
    }

    public double correctionTotalXM() {
        return corrX;
    }

    public double correctionTotalYM() {
        return corrY;
    }

    public double correctionTotalHeadingRad() {
        return corrH;
    }

    /** Mean innovation of a source (bias). */
    public double nuMean(int source) {
        return nuCount[source] == 0 ? 0.0 : nuSum[source] / nuCount[source];
    }

    public double nuRms(int source) {
        return nuCount[source] == 0 ? 0.0 : Math.sqrt(nuSq[source] / nuCount[source]);
    }

    public double nuMax(int source) {
        return nuMax[source];
    }

    /** Mean of d2/dof over the last {@value #NIS_WINDOW} accepted updates of a source (NaN if none). */
    public double nis(int source) {
        return nisSize[source] == 0 ? Double.NaN : nisSum[source] / nisSize[source];
    }

    public long accepted(int source) {
        return accepted[source];
    }

    public long count(RejectReason reason) {
        return reasonCounts[reason.ordinal()];
    }

    /** Estimator decision counts (by pinned code). */
    public long estimatorCount(int code) {
        return code >= 0 && code < estCounts.length ? estCounts[code] : 0;
    }

    /** Share of time with a fix inside {@code FIX_MAX_AGE_S}. */
    public double fixCoverage() {
        return timeS > 0 ? fixCoveredS / timeS : 0.0;
    }

    /** Share of time with a fix inside 0.5 s. */
    public double fixFreshCoverage() {
        return timeS > 0 ? fixFreshS / timeS : 0.0;
    }

    public double maxPosSigmaM() {
        return maxPosSigmaM;
    }

    public double maxHeadSigmaRad() {
        return maxHeadSigmaRad;
    }

    public double tiltedS() {
        return tiltedS;
    }

    public double tiltUnknownS() {
        return tiltUnknownS;
    }

    public double camYawResidMeanRad() {
        return camResidCount == 0 ? 0.0 : camResidSum / camResidCount;
    }

    public double maxShadowOffsetM() {
        return maxShadowOffsetM;
    }
}
