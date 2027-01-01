package org.firstinspires.ftc.teamcode.world;

import java.util.Arrays;

/**
 * The fill belief of our HIVE's up CELL: a probability table over 0 to 10 POLLEN-equivalents in thirds (a POLLEN adds 3
 * thirds, a NECTAR 5).
 * <p>
 * Each of our balls adds its weight with its hit chance. No TIP within {@link #TIP_CONFIRM_S} of our last release
 * conditions the table on "no tip". A TIP flips the up side, records the spill, and empties the table. A TIP seen after
 * AUTO still counts as AUTO (manual 10.5.B) only when it is the awaited TIP of our last AUTO volley.
 */
public final class HiveBelief {
    public static final int BINS = WorldView.FILL_BINS;
    public static final int POLLEN_W = 3;
    public static final int NECTAR_W = 5;
    /** The 3 staged NECTAR (5 equivalents). */
    public static final int START_BIN = 15;
    /** Never tips below the first, always at the second. */
    public static final double TIP_RAMP_LOW_EQ = 7.0;
    public static final double TIP_THRESHOLD_EQ = 8.0;
    /** Last release time in AUTO whose TIP still counts as AUTO when it completes in the transition. */
    public static final double LATE_TIP_RELEASE_S = 29.4;
    /** The end of the AUTO-to-TeleOp transition (s of match time): a later TIP is never an AUTO TIP. */
    public static final double TRANSITION_END_S = 38.0;
    /** Wait after our last release before "no tip" is believed. */
    static final double TIP_CONFIRM_S = 1.6; // MEASURE
    /** The partner's assumed TeleOp rate into our up CELL, added in steps. */
    private static final double PARTNER_EQ_PER_S = 0.5;
    private static final double PARTNER_HIT_P = 0.6;
    private static final double SPREAD_STEP_S = 0.5;
    public static final int STAGED_NECTAR = 3;

    private final double[] pmf = new double[BINS];
    private final double[] tmp = new double[BINS];
    private boolean ourUpIsAudience = true;
    private boolean midTip;
    private long allianceTips;
    private long autoTips;
    private double lastReleaseS;
    private boolean awaitingTip;
    private boolean releasedInAutoWindow;
    private double spreadS;
    // expected contents of our up CELL, for the spill
    private double pollenIn;
    private double nectarIn;
    // the last spill
    private long spillSeq;
    private boolean spillOurs;
    private boolean spillAudience;
    private double spillPollen;
    private double spillNectar;
    /** Match time the partner's AUTO volley lands; infinite when none is left. */
    private double partnerVolleyS;
    private boolean theirFirstTipDone;

    public HiveBelief() {
        reset(true);
    }

    /** The start of a match. */
    public void reset(boolean ourUpAudience) {
        Arrays.fill(pmf, 0.0);
        pmf[START_BIN] = 1.0;
        ourUpIsAudience = ourUpAudience;
        midTip = false;
        allianceTips = 0;
        autoTips = 0;
        awaitingTip = false;
        releasedInAutoWindow = false;
        spreadS = 0.0;
        pollenIn = 0.0;
        nectarIn = STAGED_NECTAR;
        spillSeq = 0;
        partnerVolleyS = Double.POSITIVE_INFINITY;
        theirFirstTipDone = false;
    }

    /** Schedules the preset's AUTO volley: 4 POLLEN. */
    public void setPartner(PartnerPreset p) {
        switch (p) {
            case P2_SHOOTS_FIRST:
                partnerVolleyS = 2.0;
                break;
            case P3_TIPS_THEN_FLOWER:
                partnerVolleyS = 7.5;
                break;
            case P4_TIPS_LATE:
                partnerVolleyS = 19.5;
                break;
            default:
                partnerVolleyS = Double.POSITIVE_INFINITY;
                break;
        }
    }

    /** P(a CELL at {@code bin} thirds tips). */
    public static double pTip(int bin) {
        double eq = bin / 3.0;
        if (eq < TIP_RAMP_LOW_EQ) {
            return 0.0;
        }
        if (eq >= TIP_THRESHOLD_EQ) {
            return 1.0;
        }
        return (eq - TIP_RAMP_LOW_EQ) / (TIP_THRESHOLD_EQ - TIP_RAMP_LOW_EQ);
    }

    /** Adds one ball of {@code w} thirds with chance {@code p}. */
    private void add(int w, double p) {
        Arrays.fill(tmp, 0.0);
        for (int b = 0; b < BINS; b++) {
            double v = pmf[b];
            if (v == 0.0) {
                continue;
            }
            tmp[b] += (1.0 - p) * v;
            tmp[Math.min(BINS - 1, b + w)] += p * v;
        }
        System.arraycopy(tmp, 0, pmf, 0, BINS);
    }

    /** One of our balls left the robot at match time {@code tS} toward our up CELL. */
    public void onOurBall(boolean nectar, double hitP, double tS, boolean auto) {
        add(nectar ? NECTAR_W : POLLEN_W, hitP);
        if (nectar) {
            nectarIn += hitP;
        } else {
            pollenIn += hitP;
        }
        lastReleaseS = tS;
        awaitingTip = true;
        releasedInAutoWindow = auto && tS <= LATE_TIP_RELEASE_S;
    }

    /** Conditions the table on "no tip". */
    private void conditionNoTip() {
        double total = 0.0;
        for (int b = 0; b < BINS; b++) {
            pmf[b] *= 1.0 - pTip(b);
            total += pmf[b];
        }
        if (total <= 1e-12) {
            // the table was wrong: the most a CELL holds without tipping is 7
            Arrays.fill(pmf, 0.0);
            pmf[(int) (TIP_RAMP_LOW_EQ * 3)] = 1.0;
            return;
        }
        for (int b = 0; b < BINS; b++) {
            pmf[b] /= total;
        }
    }

    /**
     * A TIP of our HIVE or theirs. {@code upWasAudience} is its up side before the tip (the spill lands under that side);
     * {@code auto} is the period the TIP was seen in.
     */
    public void onTip(boolean ourHive, boolean upWasAudience, double tS, boolean auto) {
        spillSeq++;
        spillOurs = ourHive;
        spillAudience = upWasAudience;
        if (!ourHive) {
            // not modeled: 8 equivalents, the 3 staged NECTAR among them on their first TIP
            spillPollen = theirFirstTipDone ? 8.0 : 3.0;
            spillNectar = theirFirstTipDone ? 0.0 : STAGED_NECTAR;
            theirFirstTipDone = true;
            return;
        }
        spillPollen = pollenIn;
        spillNectar = nectarIn;
        allianceTips++;
        if (auto || releasedInAutoWindow && awaitingTip && tS <= TRANSITION_END_S) {
            autoTips++;
        }
        ourUpIsAudience = !upWasAudience;
        emptyCell();
        awaitingTip = false;
        releasedInAutoWindow = false;
    }

    /** Our up CELL is a fresh one. */
    public void emptyCell() {
        Arrays.fill(pmf, 0.0);
        pmf[0] = 1.0;
        pollenIn = 0.0;
        nectarIn = 0.0;
    }

    public void save(HiveCarry c) {
        c.upAudience = ourUpIsAudience;
        copyPmf(c.fill);
        c.pollenIn = pollenIn;
        c.nectarIn = nectarIn;
    }

    public void restore(HiveCarry c) {
        ourUpIsAudience = c.upAudience;
        System.arraycopy(c.fill, 0, pmf, 0, BINS);
        pollenIn = c.pollenIn;
        nectarIn = c.nectarIn;
    }

    /** Time passes. {@code tagsWatching}: the tags would have shown a TIP by now. */
    public void tick(double tS, double dtS, boolean auto, boolean tagsWatching) {
        // mid-tip, a TIP is still in progress; in AUTO the tags must be watching to say "no tip"
        if (awaitingTip && tS - lastReleaseS >= TIP_CONFIRM_S && !midTip && (tagsWatching || !auto)) {
            awaitingTip = false;
            releasedInAutoWindow = false; // no late AUTO credit for a later TIP
            conditionNoTip();
        }
        if (auto) {
            if (tS >= partnerVolleyS) {
                partnerVolleyS = Double.POSITIVE_INFINITY;
                for (int k = 0; k < 4; k++) {
                    add(POLLEN_W, PARTNER_HIT_P);
                    pollenIn += PARTNER_HIT_P;
                }
            }
        } else if (dtS > 0.0) {
            spreadS += dtS;
            if (spreadS >= SPREAD_STEP_S) {
                double q = Math.min(1.0, PARTNER_EQ_PER_S * spreadS);
                spreadS = 0.0;
                add(POLLEN_W, q);
                pollenIn += q;
                if (tagsWatching && !awaitingTip) {
                    conditionNoTip();
                }
            }
        }
    }

    public void setMidTip(boolean m) {
        midTip = m;
    }

    public void setOurUpIsAudience(boolean aud) {
        ourUpIsAudience = aud;
    }

    /** Mean fill (POLLEN-equivalents). */
    public double meanEq() {
        double s = 0.0;
        for (int b = 0; b < BINS; b++) {
            s += pmf[b] * b;
        }
        return s / 3.0;
    }

    public double pmf(int b) {
        return pmf[b];
    }

    public void copyPmf(double[] out) {
        System.arraycopy(pmf, 0, out, 0, BINS);
    }

    public boolean ourUpIsAudience() {
        return ourUpIsAudience;
    }

    public boolean midTip() {
        return midTip;
    }

    public long allianceTips() {
        return allianceTips;
    }

    public long autoTips() {
        return autoTips;
    }

    /** Bumped at every TIP seen (ours or theirs). */
    public long spillSeq() {
        return spillSeq;
    }

    public boolean spillOurs() {
        return spillOurs;
    }

    public boolean spillAudience() {
        return spillAudience;
    }

    public double spillPollen() {
        return spillPollen;
    }

    public double spillNectar() {
        return spillNectar;
    }
}
