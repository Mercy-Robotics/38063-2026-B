package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Trims (SHOT-PHYSICS.md 15): per piece, per lift state (down or raised, the feed speed differs, 5.3), and per range bin
 * (0.5 m bins from 0.6 m, 8 bins), a speed trim {@code trimV} (the real exit speed's fractional excess over the model:
 * real = (1 + trimV) x model) and an azimuth trim {@code trimPsi} (rad, the real launch azimuth's excess).
 * <ul>
 *   <li><b>Applied exactly once</b> (9.3, 9.6): the command divides by (1 + trimV) and subtracts trimPsi
 *       ({@link #commandSpeed}, {@link #commandAzimuth}); the check multiplies and adds ({@link #trueSpeed},
 *       {@link #trueAzimuth}). Nothing else applies them.</li>
 *   <li><b>Bounded</b> to +/-{@code TRIM_V_MAX_REL} and +/-{@code TRIM_PSI_MAX_DEG}; at half a bound {@link #refitNeeded}
 *       is raised ("Refit the shot model"), and the gate keeps working.</li>
 *   <li><b>Learned</b> ({@link #addRecord}) only from practice shots with a measured offset: a Huber step (residual
 *       clipped at {@code TRIM_HUBER_SIGMA} of the predicted spread), rate-limited to {@code TRIM_RATE_*} per 10 shots,
 *       then clamped. Every change is logged ({@link #write}).</li>
 *   <li><b>Frozen under {@code MATCH_LOCK}</b>: {@link #addRecord} refuses (the flag is injected so both branches are
 *       tested).</li>
 * </ul>
 * The tables start from {@link ShotParams}' trim tables ({@link #seed}). Pure Java, SI; allocation-free after
 * construction.
 */
public final class ShotTrim {
    public static final int BINS = QbTuning.Shot.TRIM_BINS;
    static final double BIN_START_M = QbTuning.Shot.TRIM_BIN_START_M;
    static final double BIN_WIDTH_M = QbTuning.Shot.TRIM_BIN_WIDTH_M;
    /** The rate limits are per this many shots (section 15). */
    static final int RATE_SHOTS = 10;

    private final ShotParams p;
    private final boolean matchLock;
    // [piece][raised][bin]
    private final double[][][] v = new double[2][2][BINS];
    private final double[][][] psi = new double[2][2][BINS];

    /** The last learning step (logged). */
    public int lastPiece = -1;
    public boolean lastRaised;
    public int lastBin = -1;
    public double lastDeltaVRel;
    public double lastDeltaPsiRad;
    /** Learning steps taken (each is one logged change). */
    public int updates;
    /** Some trim is over half its bound: "Refit the shot model" (section 15). */
    public boolean refitNeeded;

    public ShotTrim(ShotParams params, boolean matchLock) {
        this.p = params;
        this.matchLock = matchLock;
        seed();
    }

    /** Copies the trim tables from {@link ShotParams} (the saved tunables), clamped to the bounds. */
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

    /** The range bin of a horizontal range (clamped to the 8 bins). */
    public static int bin(double rangeM) {
        if (!(rangeM >= BIN_START_M)) {
            return 0;
        }
        int b = (int) ((rangeM - BIN_START_M) / BIN_WIDTH_M);
        return b >= BINS ? BINS - 1 : b;
    }

    /** trimV for a piece ({@link ShotParams#POLLEN} or {@link ShotParams#NECTAR}), lift state, and range. */
    public double trimV(int piece, boolean raised, double rangeM) {
        return v[piece][raised ? 1 : 0][bin(rangeM)];
    }

    /** trimPsi (rad) for a piece, lift state, and range. */
    public double trimPsi(int piece, boolean raised, double rangeM) {
        return psi[piece][raised ? 1 : 0][bin(rangeM)];
    }

    /** The command side: the model speed that gives a real {@code wantedMps} (divide by 1 + trimV). */
    public double commandSpeed(double wantedMps, int piece, boolean raised, double rangeM) {
        return wantedMps / (1.0 + trimV(piece, raised, rangeM));
    }

    /** The command side: the model azimuth that gives a real {@code wantedRad} (subtract trimPsi). */
    public double commandAzimuth(double wantedRad, int piece, boolean raised, double rangeM) {
        return wantedRad - trimPsi(piece, raised, rangeM);
    }

    /** The check side: the real speed of a model speed (multiply by 1 + trimV). */
    public double trueSpeed(double modelMps, int piece, boolean raised, double rangeM) {
        return modelMps * (1.0 + trimV(piece, raised, rangeM));
    }

    /** The check side: the real azimuth of a model azimuth (add trimPsi). */
    public double trueAzimuth(double modelRad, int piece, boolean raised, double rangeM) {
        return modelRad + trimPsi(piece, raised, rangeM);
    }

    /**
     * Learns from one practice shot with a measured offset ({@code seenLatM}, {@code seenVertM} relative to the
     * predicted crossing). {@code vertPerVRel} is the vertical crossing change per unit relative speed
     * ({@code dzdvS V cos(descent)}) and the lateral change per radian of azimuth is the range. Returns false (no change)
     * under {@code MATCH_LOCK}, for an untyped piece, without a measured offset, or with a non-finite sensitivity.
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
        // the residuals in trim units, Huber-clipped at k sigma of the predicted spread
        double sigV = r.solution.sigmaVert > 0.0 ? r.solution.sigmaVert / Math.abs(vertPerVRel) : Double.POSITIVE_INFINITY;
        double sigP = r.solution.sigmaLat > 0.0 ? r.solution.sigmaLat / rangeM : Double.POSITIVE_INFINITY;
        double resV = huber(r.seenVertM / vertPerVRel, p.trimHuberSigma * sigV);
        double resP = huber(r.seenLatM / rangeM, p.trimHuberSigma * sigP);
        // a step toward the robust mean, rate-limited per shot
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

    /** True under {@code MATCH_LOCK} (learning refused). */
    public boolean frozen() {
        return matchLock;
    }

    /** The last change, for the log. */
    public void write(LogRecord rec) {
        rec.putInt(updates);
        rec.putByte(lastPiece + 1);
        rec.putBool(lastRaised);
        rec.putByte(lastBin + 1);
        rec.putDouble(lastDeltaVRel);
        rec.putDouble(lastDeltaPsiRad);
        rec.putBool(refitNeeded);
    }

    public void read(LogRecord rec) {
        updates = rec.getInt();
        lastPiece = rec.getByte() - 1;
        lastRaised = rec.getBool();
        lastBin = rec.getByte() - 1;
        lastDeltaVRel = rec.getDouble();
        lastDeltaPsiRad = rec.getDouble();
        refitNeeded = rec.getBool();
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
