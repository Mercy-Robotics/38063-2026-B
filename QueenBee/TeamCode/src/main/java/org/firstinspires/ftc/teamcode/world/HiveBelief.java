package org.firstinspires.ftc.teamcode.world;

/**
 * The fill belief of our HIVE's up CELL (AUTO-PLANNER.md 4.2, AUTONOMY.md 4.3): a table over 0 to 10
 * POLLEN-equivalents in thirds ({@link WorldView#FILL_BINS} bins; a POLLEN adds 3 thirds, a NECTAR 5).
 * <ul>
 *   <li>Start: our starting up CELL holds the 3 staged NECTAR (bin 15).</li>
 *   <li>Each of our fired balls convolves the table with "adds w thirds with chance p".</li>
 *   <li>No TIP within the confirm window after our last release conditions the table on "no tip" ({@link #pTip}: 0
 *       below 7 eq, linear to 1 at 8 eq), but never while the HIVE is mid-tip (a TIP still in progress) and, in AUTO,
 *       only while the tags watch the HIVE (its state is confident).</li>
 *   <li>A TIP (from {@code HiveModel}) flips the up side, records the spill (the tipped CELL's expected POLLEN and
 *       NECTAR), resets the table to empty, and counts the TIP. A TIP seen after AUTO counts as AUTO (the late AUTO
 *       credit, manual 10.5.B) only when it is the TIP of our last AUTO volley: released by
 *       {@link #LATE_TIP_RELEASE_S}, still awaited (its confirm window has not closed on "no tip"), and seen by the end
 *       of the transition ({@link #TRANSITION_END_S}).</li>
 *   <li>Partner shots: in AUTO from the preset (scheduled fill events); in TeleOp a cadence spread between TIPs,
 *       conditioned on "no tip yet" while the tags see none.</li>
 * </ul>
 * Pure, allocation-free.
 */
public final class HiveBelief {
    public static final int BINS = WorldView.FILL_BINS;
    public static final int POLLEN_W = 3;
    public static final int NECTAR_W = 5;
    /** Bin of the start (3 staged NECTAR = 5 eq). */
    public static final int START_BIN = 15;
    public static final double TIP_RAMP_LOW_EQ = 7.0;
    public static final double TIP_THRESHOLD_EQ = 8.0;
    /** Last release time in AUTO whose TIP still counts as AUTO when it completes in the transition [est]. */
    public static final double LATE_TIP_RELEASE_S = 29.4;
    /** The end of the AUTO-to-TeleOp transition (s of match time): a later TIP is never an AUTO TIP. */
    public static final double TRANSITION_END_S = 38.0;
    /** TeleOp spread step (s). */
    public static final double SPREAD_STEP_S = 0.5;
    /** Staged NECTAR in each HIVE's starting up CELL. */
    public static final int STAGED_NECTAR = 3;

    private final double[] pmf = new double[BINS];
    private final double[] tmp = new double[BINS];
    private boolean ourUpIsAudience = true;
    private boolean midTip;
    private long allianceTips;
    private long autoTips;
    private double lastReleaseS = Double.NaN;
    private boolean awaitingTip;
    private boolean releasedInAutoWindow;
    private double spreadS;
    // Expected contents of our up CELL (for the spill).
    private double pollenIn;
    private double nectarIn;
    // The last spill (ours or theirs), for the priors.
    private long spillSeq;
    private boolean spillOurs;
    private boolean spillAudience;
    private double spillPollen;
    private double spillNectar;
    private double spillTipS;
    // Partner fill events in AUTO (preset): up to 2 events of n POLLEN at time t with chance p.
    private final double[] eventS = new double[2];
    private final int[] eventBalls = new int[2];
    private final double[] eventP = new double[2];
    private final boolean[] eventDone = new boolean[2];
    private int eventCount;
    private boolean theirFirstTipDone;

    public HiveBelief() {
        reset(true);
    }

    /** The start of a match, our starting up CELL on the audience side or not. */
    public void reset(boolean ourUpAudience) {
        for (int b = 0; b < BINS; b++) {
            pmf[b] = 0.0;
        }
        pmf[START_BIN] = 1.0;
        ourUpIsAudience = ourUpAudience;
        midTip = false;
        allianceTips = 0;
        autoTips = 0;
        lastReleaseS = Double.NaN;
        awaitingTip = false;
        releasedInAutoWindow = false;
        spreadS = 0.0;
        pollenIn = 0.0;
        nectarIn = STAGED_NECTAR;
        spillSeq = 0;
        eventCount = 0;
        theirFirstTipDone = false;
    }

    /** The partner preset's scheduled fill events in AUTO (AUTO-PLANNER.md 4.4) [est]. */
    public void setPartner(PartnerPreset p) {
        eventCount = 0;
        switch (p) {
            case P2_SHOOTS_FIRST:
                addEvent(2.0, 4, 0.6);
                break;
            case P3_TIPS_THEN_FLOWER:
                addEvent(7.5, 4, 0.6);
                break;
            case P4_TIPS_LATE:
                addEvent(19.5, 4, 0.6);
                break;
            default:
                break;
        }
    }

    private void addEvent(double tS, int balls, double p) {
        eventS[eventCount] = tS;
        eventBalls[eventCount] = balls;
        eventP[eventCount] = p;
        eventDone[eventCount] = false;
        eventCount++;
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
    public void add(int w, double p) {
        for (int b = 0; b < BINS; b++) {
            tmp[b] = 0.0;
        }
        for (int b = 0; b < BINS; b++) {
            double v = pmf[b];
            if (v == 0.0) {
                continue;
            }
            tmp[b] += (1.0 - p) * v;
            tmp[Math.min(BINS - 1, b + w)] += p * v;
        }
        for (int b = 0; b < BINS; b++) {
            pmf[b] = tmp[b];
        }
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

    /** Conditions the table on "no tip" (the tags saw none). */
    public void conditionNoTip() {
        double total = 0.0;
        for (int b = 0; b < BINS; b++) {
            pmf[b] *= 1.0 - pTip(b);
            total += pmf[b];
        }
        if (total <= 1e-12) {
            // Every bin said "tips": the table was wrong; the most it can hold without tipping is 7 eq.
            for (int b = 0; b < BINS; b++) {
                pmf[b] = 0.0;
            }
            pmf[(int) (TIP_RAMP_LOW_EQ * 3)] = 1.0;
            return;
        }
        for (int b = 0; b < BINS; b++) {
            pmf[b] /= total;
        }
    }

    /**
     * A TIP of a HIVE: ours ({@code ourHive}) or the opponent's. {@code upWasAudience} is the tipped HIVE's up side
     * before the tip (its spill lands under that side). {@code auto} is the period the TIP was seen in.
     */
    public void onTip(boolean ourHive, boolean upWasAudience, double tS, boolean auto) {
        spillSeq++;
        spillOurs = ourHive;
        spillAudience = upWasAudience;
        spillTipS = tS;
        if (!ourHive) {
            // Their fill is not modeled: about 8 eq, plus the 3 staged NECTAR on their first TIP [est].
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
        for (int b = 0; b < BINS; b++) {
            pmf[b] = 0.0;
        }
        pmf[0] = 1.0;
        pollenIn = 0.0;
        nectarIn = 0.0;
        awaitingTip = false;
        releasedInAutoWindow = false;
        lastReleaseS = Double.NaN;
    }

    /**
     * Time passes: the confirm window closes ("no tip"), partner events land (AUTO), the TeleOp cadence spreads the
     * table. {@code tagsWatching}: the tags would have shown a TIP by now (the HIVE state is confident).
     */
    public void tick(double tS, double dtS, boolean auto, double tipConfirmS, double partnerEqPerS,
                     boolean tagsWatching) {
        // a TIP still in progress (mid-tip) is not "no tip"; in AUTO the tags must be watching to say so
        if (awaitingTip && !Double.isNaN(lastReleaseS) && tS - lastReleaseS >= tipConfirmS && !midTip
                && (tagsWatching || !auto)) {
            awaitingTip = false;
            releasedInAutoWindow = false; // that volley did not tip: no late AUTO credit for a later TIP
            conditionNoTip();
        }
        if (auto) {
            for (int e = 0; e < eventCount; e++) {
                if (!eventDone[e] && tS >= eventS[e]) {
                    eventDone[e] = true;
                    for (int k = 0; k < eventBalls[e]; k++) {
                        add(POLLEN_W, eventP[e]);
                        pollenIn += eventP[e];
                    }
                }
            }
        } else if (partnerEqPerS > 0.0 && dtS > 0.0) {
            spreadS += dtS;
            if (spreadS >= SPREAD_STEP_S) {
                double q = Math.min(1.0, partnerEqPerS * spreadS);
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
        for (int b = 0; b < BINS; b++) {
            out[b] = pmf[b];
        }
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

    public double spillTipS() {
        return spillTipS;
    }
}
