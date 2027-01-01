package org.firstinspires.ftc.teamcode.world;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.perception.StaticMap;

/**
 * Each FLOWER's POLLEN belief: the expected POLLEN left (0 to 4), a state, and when a camera last checked it. Indices are
 * relative to our alliance ({@link WorldView#FLOWER_OUR_WALL} and so on). Our own pulls are exact; a robot dwelling at a
 * FLOWER in TeleOp halves its mean; a FLOWER unchecked for {@link #STALE_S} becomes UNKNOWN.
 */
public final class FlowerBelief {
    public static final int N = WorldView.FLOWERS;
    public static final int START_POLLEN = 4;
    /** A check is fresh this long. */
    private static final double FRESH_S = 5.0;
    /** The P3 partner takes our wall FLOWER by this AUTO time. */
    private static final double P3_CLAIM_S = 14.0;
    /** The chance a source the partner claims is still there. */
    static final double CLAIM_AVAIL = 0.1;
    /** With an unknown partner, the share of our FLOWERs' POLLEN believed left for us. */
    private static final double P0_AVAIL = 0.7;
    /** A robot at a FLOWER this long is taken to pull it. */
    private static final double DWELL_S = 2.0;
    private static final double STALE_S = 30.0;
    /** The retrieval side: this far out from the wall along the FLOWER's normal, and the radius around it. */
    static final double ACCESS_OUT_M = 0.35;
    private static final double ACCESS_RADIUS_M = 0.35;

    /** What AUTO did at the FLOWERs and left in our up CELL, for the TeleOp that follows; the caller owns the static that holds it. */
    public static final class Carry {
        public boolean valid;
        /** Bit {@code i} = static map FLOWER {@code i}: we pulled it. */
        public int pulled;
        /** The same, for the ones AUTO ended still believing full and untouched. */
        public int left;
        /** {@code CellCount.carry()}. */
        public int cellThirds = -1;
        /** {@code MatchInputs.hiveSide}. */
        public int hiveSide = -1;
        /** Balls aboard when AUTO ended; below 0 = unknown. */
        public int heldCount = -1;
        /** The loose balls AUTO still remembers, as {@code MatchInputs.looseBalls}. */
        public int looseCount;
        public final int[] looseBalls = new int[org.firstinspires.ftc.teamcode.io.MatchInputs.MAX_LOOSE];
        /** Loop clock (ns). */
        public long writtenNs;

        public void clear() {
            valid = false;
        }
    }

    private final double[] mean = new double[N];
    private final FlowerState[] state = new FlowerState[N];
    private final boolean[] fresh = new boolean[N];
    private final double[] lastCheckS = new double[N];
    private final double[] lastEvidenceS = new double[N];
    private final double[] dwellS = new double[N];
    private final boolean[] checked = new boolean[N];
    private final boolean[] pulled = new boolean[N];
    private final boolean[] leftByAuto = new boolean[N];
    private boolean carried;
    private final int[] field = new int[N];
    private PartnerPreset partner = PartnerPreset.P0_UNKNOWN;
    private boolean claimApplied;

    public FlowerBelief() {
        reset(true, PartnerPreset.P0_UNKNOWN);
    }

    /** The start of a match for our alliance and partner preset. */
    public void reset(boolean red, PartnerPreset p) {
        partner = p;
        // static map order: red wall, rear, blue wall, audience; the half turn of the rear one is the audience one
        field[WorldView.FLOWER_OUR_WALL] = red ? 0 : 2;
        field[WorldView.FLOWER_OUR_REAR] = red ? 1 : 3;
        field[WorldView.FLOWER_THEIR_WALL] = red ? 2 : 0;
        field[WorldView.FLOWER_THEIR_REAR] = red ? 3 : 1;
        Arrays.fill(mean, START_POLLEN);
        Arrays.fill(state, FlowerState.FULL);
        Arrays.fill(fresh, false);
        Arrays.fill(lastCheckS, 0.0);
        Arrays.fill(lastEvidenceS, 0.0);
        Arrays.fill(dwellS, 0.0);
        Arrays.fill(checked, false);
        Arrays.fill(pulled, false);
        Arrays.fill(leftByAuto, false);
        carried = false;
        if (partner == PartnerPreset.P0_UNKNOWN) {
            mean[WorldView.FLOWER_OUR_WALL] = START_POLLEN * P0_AVAIL;
            mean[WorldView.FLOWER_OUR_REAR] = START_POLLEN * P0_AVAIL;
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

    /** One POLLEN pulled by us from FLOWER {@code f}. */
    public void onOurPull(int f, double tS) {
        pulled[f] = true;
        mean[f] = Math.max(0.0, mean[f] - 1.0);
        lastEvidenceS[f] = tS;
        restate(f);
    }

    public void writeCarry(Carry c) {
        c.pulled = 0;
        c.left = 0;
        for (int f = 0; f < N; f++) {
            if (pulled[f]) {
                c.pulled |= 1 << field[f];
            } else if (state[f] == FlowerState.FULL) {
                c.left |= 1 << field[f];
            }
        }
    }

    /** TeleOp's start from AUTO's {@link Carry} masks, once per match: later evidence wins. Both 0: nothing carried. */
    public void acceptCarry(int pulledMask, int leftMask) {
        if (carried || (pulledMask | leftMask) == 0) {
            return;
        }
        carried = true;
        for (int f = 0; f < N; f++) {
            int bit = 1 << field[f];
            leftByAuto[f] = (leftMask & bit) != 0;
            if (leftByAuto[f]) {
                mean[f] = START_POLLEN;
                restate(f);
            } else if ((pulledMask & bit) != 0) {
                mean[f] = 0.0;
                restate(f);
            }
        }
    }

    /** A camera check of FLOWER {@code f} saw {@code count} POLLEN. */
    public void onCheck(int f, int count, double tS) {
        checked(f, Math.max(0, Math.min(START_POLLEN, count)), tS);
    }

    /**
     * A camera check saw the bottom {@code atLeast} slots of FLOWER {@code f} all holding POLLEN, the upper ones out of
     * view: a lower mean is wrong.
     */
    public void onCheckAtLeast(int f, int atLeast, double tS) {
        checked(f, Math.max(mean[f], Math.min(START_POLLEN, atLeast)), tS);
    }

    private void checked(int f, double pollen, double tS) {
        mean[f] = pollen;
        checked[f] = true;
        lastCheckS[f] = tS;
        lastEvidenceS[f] = tS;
        restate(f);
    }

    /** Time passes; {@code robots} may be null. */
    public void tick(double tS, double dtS, boolean auto, WorldView robots) {
        if (auto && !claimApplied && partner == PartnerPreset.P3_TIPS_THEN_FLOWER && tS >= P3_CLAIM_S) {
            claimApplied = true;
            int f = WorldView.FLOWER_OUR_WALL;
            if (lastEvidenceS[f] < P3_CLAIM_S - 6.0) {
                mean[f] = START_POLLEN * CLAIM_AVAIL;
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
            if (dwellS[f] >= DWELL_S && mean[f] > 0.0) {
                dwellS[f] = 0.0;
                mean[f] *= 0.5;
                lastEvidenceS[f] = tS;
                state[f] = mean[f] < 0.5 ? FlowerState.RELEASED : FlowerState.UNKNOWN;
            } else if (state[f] != FlowerState.RELEASED && state[f] != FlowerState.UNKNOWN
                    && tS - lastEvidenceS[f] > STALE_S) {
                state[f] = FlowerState.UNKNOWN;
            }
        }
    }

    private boolean robotAtAccess(int f, WorldView robots) {
        int fi = field[f];
        double ax = StaticMap.flowerX(fi);
        double ay = StaticMap.flowerY(fi);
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

    public void publish(WorldTable out) {
        for (int f = 0; f < N; f++) {
            out.flowerState[f] = state[f];
            out.flowerPollenMean[f] = mean[f];
            out.flowerFresh[f] = fresh[f];
            out.flowerLastCheckS[f] = lastCheckS[f];
            out.flowerLeftByAuto[f] = leftByAuto[f];
        }
    }
}
