package org.firstinspires.ftc.teamcode.shot;

/**
 * Learned speed and azimuth corrections, one per piece, lift state, and range bin (0.6 m up, 0.5 m wide). The commands
 * divide the speed trim out and subtract the azimuth trim; the flight check puts them back once. Bounded, rate-limited,
 * and frozen under {@code MATCH_LOCK}.
 */
public final class ShotTrim {
    public static final int BINS = 8;
    public static final double BIN_START_M = 0.6;
    public static final double BIN_WIDTH_M = 0.5;
    /** The rate limits in {@link ShotParams} are per this many shots. */
    static final int RATE_SHOTS = 10;

    private final ShotParams p;
    private final boolean matchLock;
    // [piece][raised][bin]
    private final double[][][] v = new double[2][2][BINS];
    private final double[][][] psi = new double[2][2][BINS];

    /** The last learning step. */
    public int lastPiece = -1;
    public boolean lastRaised;
    public int lastBin = -1;
    public double lastDeltaVRel;
    public double lastDeltaPsiRad;
    public int updates;
    /** Some trim is over half its bound: the shot model needs a refit. */
    public boolean refitNeeded;

    public ShotTrim(ShotParams params, boolean matchLock) {
        this.p = params;
        this.matchLock = matchLock;
        seed();
    }

    /** Loads the tables from {@link ShotParams}, clamped to the bounds. */
    public void seed() {
        for (int piece = 0; piece < 2; piece++) {
            for (int r = 0; r < 2; r++) {
                double[] sv = p.trimV(piece, r == 1);
                double[] sp = p.trimPsiRad(piece, r == 1);
                for (int b = 0; b < BINS; b++) {
                    v[piece][r][b] = clamp(sv[b], p.trimVMaxRel);
                    psi[piece][r][b] = clamp(sp[b], p.trimPsiMaxRad);
                }
            }
        }
        refitNeeded = overHalf();
    }

    public static int bin(double rangeM) {
        if (!(rangeM >= BIN_START_M)) {
            return 0;
        }
        int b = (int) ((rangeM - BIN_START_M) / BIN_WIDTH_M);
        return b >= BINS ? BINS - 1 : b;
    }

    public double trimV(int piece, boolean raised, double rangeM) {
        return v[piece][raised ? 1 : 0][bin(rangeM)];
    }

    public double trimPsi(int piece, boolean raised, double rangeM) {
        return psi[piece][raised ? 1 : 0][bin(rangeM)];
    }

    /** The model speed that gives a real {@code wantedMps}. */
    public double commandSpeed(double wantedMps, int piece, boolean raised, double rangeM) {
        return wantedMps / (1.0 + trimV(piece, raised, rangeM));
    }

    /** The model azimuth that gives a real {@code wantedRad}. */
    public double commandAzimuth(double wantedRad, int piece, boolean raised, double rangeM) {
        return wantedRad - trimPsi(piece, raised, rangeM);
    }

    /** The real speed of a model speed. */
    public double trueSpeed(double modelMps, int piece, boolean raised, double rangeM) {
        return modelMps * (1.0 + trimV(piece, raised, rangeM));
    }

    /** The real azimuth of a model azimuth. */
    public double trueAzimuth(double modelRad, int piece, boolean raised, double rangeM) {
        return modelRad + trimPsi(piece, raised, rangeM);
    }

    /**
     * Learns from one practice shot. {@code vertPerVRel} is the crossing-height change per unit of relative speed (m).
     * Returns false when the shot is unusable or the trims are frozen.
     */
    public boolean addRecord(ShotRecord r, double rangeM, boolean raised, double vertPerVRel) {
        if (matchLock || r == null || r.result == ShotRecord.RESULT_NONE) {
            return false;
        }
        int piece = BallSpec.pieceIndex(r.solution.piece);
        if (piece < 0 || !Double.isFinite(r.seenLatM) || !Double.isFinite(r.seenVertM)
                || !(Math.abs(vertPerVRel) > 1e-6) || !Double.isFinite(vertPerVRel) || !(rangeM > 0.0)) {
            return false;
        }
        int b = bin(rangeM);
        int ri = raised ? 1 : 0;
        // The residuals in trim units, clipped at k sigma of the predicted spread.
        double sigV = r.solution.sigmaVert > 0.0 ? r.solution.sigmaVert / Math.abs(vertPerVRel) : Double.POSITIVE_INFINITY;
        double sigP = r.solution.sigmaLat > 0.0 ? r.solution.sigmaLat / rangeM : Double.POSITIVE_INFINITY;
        double resV = huber(r.seenVertM / vertPerVRel, p.trimHuberSigma * sigV);
        double resP = huber(r.seenLatM / rangeM, p.trimHuberSigma * sigP);
        double dV = limit(resV / RATE_SHOTS, p.trimRateVRel / RATE_SHOTS);
        double dP = limit(resP / RATE_SHOTS, p.trimRatePsiRad / RATE_SHOTS);
        double nv = clamp(v[piece][ri][b] + dV, p.trimVMaxRel);
        double np = clamp(psi[piece][ri][b] + dP, p.trimPsiMaxRad);
        lastDeltaVRel = nv - v[piece][ri][b];
        lastDeltaPsiRad = np - psi[piece][ri][b];
        v[piece][ri][b] = nv;
        psi[piece][ri][b] = np;
        lastPiece = piece;
        lastRaised = raised;
        lastBin = b;
        updates++;
        refitNeeded = overHalf();
        return true;
    }

    private boolean overHalf() {
        for (int piece = 0; piece < 2; piece++) {
            for (int r = 0; r < 2; r++) {
                for (int b = 0; b < BINS; b++) {
                    if (Math.abs(v[piece][r][b]) > 0.5 * p.trimVMaxRel
                            || Math.abs(psi[piece][r][b]) > 0.5 * p.trimPsiMaxRad) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    private static double huber(double r, double k) {
        if (!(k > 0.0)) {
            return 0.0;
        }
        return r > k ? k : (r < -k ? -k : r);
    }

    private static double limit(double x, double max) {
        return x > max ? max : (x < -max ? -max : x);
    }

    private static double clamp(double x, double bound) {
        if (!Double.isFinite(x)) {
            return 0.0;
        }
        return x > bound ? bound : (x < -bound ? -bound : x);
    }
}
