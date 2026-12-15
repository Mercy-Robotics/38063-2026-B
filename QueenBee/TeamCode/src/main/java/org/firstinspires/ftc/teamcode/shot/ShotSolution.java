package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * One loop's shot answer (SHOT-PHYSICS.md 9.3 to 9.9, 12, 19): what to command (turret, hood, wheel, with the turret
 * feedforward), where the ball would go (release point and time, launch vector, predicted crossing and margins from run
 * B of the check), how good it is (P(make), confidence), and the solver's own state (nudge, lift advice, counts).
 * Preallocated, SI, field frame F; written by {@code MovingShotSolver}, read by {@code FireGate}, logged every loop.
 * <p>
 * {@link #write} logs it in 156 bytes: the flags and counts as ints, every real value as a float32 (7 significant
 * digits: 0.1 mm at 4 m). {@link #read} therefore restores float-rounded values; replay recomputes the solution from the
 * logged inputs, so the log copy is for review only.
 */
public final class ShotSolution {
    /** Real-valued fields in log order (the float block of {@link #write}). */
    static final int FLOAT_COUNT = 36;

    public boolean feasible;
    /** Run B of the check ran this loop. */
    public boolean verified;
    /** The release-point fixed point settled (9.5). */
    public boolean converged;
    /** This loop was a cold start. */
    public boolean coldStart;
    /** {@link NoShotReason} bits (0 when feasible). */
    public int noShotBits;
    /** The piece solved for (UNKNOWN: both were solved, 9.9). */
    public BallType piece = BallType.UNKNOWN;

    // ---- command
    /** Ground-frame launch elevation of the chosen candidate. */
    public double thetaGRad;
    /** Main-shaft wheel speed to command. */
    public double wheelRadPerS;
    /** Hood angle to command. */
    public double hoodRad;
    /** Turret angle to command (inside the soft limits). */
    public double turretRad;
    /** Turret feedforward rate (9.3 step 5). */
    public double turretRateRadPerS;
    /** Shooter-frame launch speed. */
    public double shooterSpeedMps;

    // ---- release and flight
    /** Predicted release point (F) and command-to-release time tau. */
    public double releaseX;
    public double releaseY;
    public double releaseZ;
    public double releaseTimeS;
    /** Ground-frame launch velocity. */
    public double launchVx;
    public double launchVy;
    public double launchVz;
    public double tofS;
    public double descentRad;
    public double arriveMps;
    /** Entry angle to the opening plane (7.2). */
    public double betaRad;

    // ---- check (run B) and quality
    /** Predicted crossing point (F). */
    public double crossX;
    public double crossY;
    public double crossZ;
    /** Distance from the crossing to the aim point in the projected plane, and its signed parts. */
    public double missM;
    public double biasLatM;
    public double biasVertM;
    /** Margins to the shrunk opening's edges (7.2). */
    public double mLatPlus;
    public double mLatMinus;
    public double mVertPlus;
    public double mVertMinus;
    public double sigmaLat;
    public double sigmaVert;
    public double pMake;
    public double confidence;
    public double liftAdviceScore;

    // ---- run A and the persistent nudge (9.6)
    public double biasLatA;
    public double biasVertA;
    public double nudgeV;
    public double nudgePsi;

    // ---- counts (ShotOpCountTest) and timing
    public int lookups;
    public int rk4Steps;
    public int passes;
    /** Solve time (s), diagnostics only (never logged as an input). */
    public double solveS;

    /** No shot: every field to 0, infeasible with no reasons. */
    public void clear() {
        feasible = false;
        verified = false;
        converged = false;
        coldStart = false;
        noShotBits = 0;
        piece = BallType.UNKNOWN;
        thetaGRad = 0.0;
        wheelRadPerS = 0.0;
        hoodRad = 0.0;
        turretRad = 0.0;
        turretRateRadPerS = 0.0;
        shooterSpeedMps = 0.0;
        releaseX = 0.0;
        releaseY = 0.0;
        releaseZ = 0.0;
        releaseTimeS = 0.0;
        launchVx = 0.0;
        launchVy = 0.0;
        launchVz = 0.0;
        tofS = 0.0;
        descentRad = 0.0;
        arriveMps = 0.0;
        betaRad = 0.0;
        crossX = 0.0;
        crossY = 0.0;
        crossZ = 0.0;
        missM = 0.0;
        biasLatM = 0.0;
        biasVertM = 0.0;
        mLatPlus = 0.0;
        mLatMinus = 0.0;
        mVertPlus = 0.0;
        mVertMinus = 0.0;
        sigmaLat = 0.0;
        sigmaVert = 0.0;
        pMake = 0.0;
        confidence = 0.0;
        liftAdviceScore = 0.0;
        biasLatA = 0.0;
        biasVertA = 0.0;
        nudgeV = 0.0;
        nudgePsi = 0.0;
        lookups = 0;
        rk4Steps = 0;
        passes = 0;
        solveS = 0.0;
    }

    /** Copies every field of {@code o}. */
    public void copyFrom(ShotSolution o) {
        feasible = o.feasible;
        verified = o.verified;
        converged = o.converged;
        coldStart = o.coldStart;
        noShotBits = o.noShotBits;
        piece = o.piece;
        thetaGRad = o.thetaGRad;
        wheelRadPerS = o.wheelRadPerS;
        hoodRad = o.hoodRad;
        turretRad = o.turretRad;
        turretRateRadPerS = o.turretRateRadPerS;
        shooterSpeedMps = o.shooterSpeedMps;
        releaseX = o.releaseX;
        releaseY = o.releaseY;
        releaseZ = o.releaseZ;
        releaseTimeS = o.releaseTimeS;
        launchVx = o.launchVx;
        launchVy = o.launchVy;
        launchVz = o.launchVz;
        tofS = o.tofS;
        descentRad = o.descentRad;
        arriveMps = o.arriveMps;
        betaRad = o.betaRad;
        crossX = o.crossX;
        crossY = o.crossY;
        crossZ = o.crossZ;
        missM = o.missM;
        biasLatM = o.biasLatM;
        biasVertM = o.biasVertM;
        mLatPlus = o.mLatPlus;
        mLatMinus = o.mLatMinus;
        mVertPlus = o.mVertPlus;
        mVertMinus = o.mVertMinus;
        sigmaLat = o.sigmaLat;
        sigmaVert = o.sigmaVert;
        pMake = o.pMake;
        confidence = o.confidence;
        liftAdviceScore = o.liftAdviceScore;
        biasLatA = o.biasLatA;
        biasVertA = o.biasVertA;
        nudgeV = o.nudgeV;
        nudgePsi = o.nudgePsi;
        lookups = o.lookups;
        rk4Steps = o.rk4Steps;
        passes = o.passes;
        solveS = o.solveS;
    }

    /**
     * Writes the solution (156 bytes): one flags int (feasible, verified, converged, cold start, piece), the no-shot
     * bits, one packed counts int, then {@value #FLOAT_COUNT} float32 values. {@link #solveS} is diagnostics and is not
     * written.
     */
    public void write(LogRecord r) {
        int flags = (feasible ? 1 : 0) | (verified ? 2 : 0) | (converged ? 4 : 0) | (coldStart ? 8 : 0)
                | ((piece == null ? BallType.UNKNOWN.ordinal() : piece.ordinal()) << 4);
        r.putInt(flags);
        r.putInt(noShotBits);
        r.putInt((lookups & 0x3FF) | ((rk4Steps & 0x3FF) << 10) | ((passes & 0x3FF) << 20));
        f(r, thetaGRad);
        f(r, wheelRadPerS);
        f(r, hoodRad);
        f(r, turretRad);
        f(r, turretRateRadPerS);
        f(r, shooterSpeedMps);
        f(r, releaseX);
        f(r, releaseY);
        f(r, releaseZ);
        f(r, releaseTimeS);
        f(r, launchVx);
        f(r, launchVy);
        f(r, launchVz);
        f(r, tofS);
        f(r, descentRad);
        f(r, arriveMps);
        f(r, betaRad);
        f(r, crossX);
        f(r, crossY);
        f(r, crossZ);
        f(r, missM);
        f(r, biasLatM);
        f(r, biasVertM);
        f(r, mLatPlus);
        f(r, mLatMinus);
        f(r, mVertPlus);
        f(r, mVertMinus);
        f(r, sigmaLat);
        f(r, sigmaVert);
        f(r, pMake);
        f(r, confidence);
        f(r, liftAdviceScore);
        f(r, nudgeV);
        f(r, nudgePsi);
        f(r, biasLatA);
        f(r, biasVertA);
    }

    private static final BallType[] BALL_TYPES = BallType.values();

    /** Reads what {@link #write} wrote (real values come back float-rounded; {@link #solveS} becomes 0). */
    public void read(LogRecord r) {
        int flags = r.getInt();
        feasible = (flags & 1) != 0;
        verified = (flags & 2) != 0;
        converged = (flags & 4) != 0;
        coldStart = (flags & 8) != 0;
        int p = (flags >>> 4) & 0xF;
        piece = p < BALL_TYPES.length ? BALL_TYPES[p] : BallType.UNKNOWN;
        noShotBits = r.getInt();
        int counts = r.getInt();
        lookups = counts & 0x3FF;
        rk4Steps = (counts >>> 10) & 0x3FF;
        passes = (counts >>> 20) & 0x3FF;
        thetaGRad = g(r);
        wheelRadPerS = g(r);
        hoodRad = g(r);
        turretRad = g(r);
        turretRateRadPerS = g(r);
        shooterSpeedMps = g(r);
        releaseX = g(r);
        releaseY = g(r);
        releaseZ = g(r);
        releaseTimeS = g(r);
        launchVx = g(r);
        launchVy = g(r);
        launchVz = g(r);
        tofS = g(r);
        descentRad = g(r);
        arriveMps = g(r);
        betaRad = g(r);
        crossX = g(r);
        crossY = g(r);
        crossZ = g(r);
        missM = g(r);
        biasLatM = g(r);
        biasVertM = g(r);
        mLatPlus = g(r);
        mLatMinus = g(r);
        mVertPlus = g(r);
        mVertMinus = g(r);
        sigmaLat = g(r);
        sigmaVert = g(r);
        pMake = g(r);
        confidence = g(r);
        liftAdviceScore = g(r);
        nudgeV = g(r);
        nudgePsi = g(r);
        biasLatA = g(r);
        biasVertA = g(r);
        solveS = 0.0;
    }

    private static void f(LogRecord r, double v) {
        r.putInt(Float.floatToRawIntBits((float) v));
    }

    private static double g(LogRecord r) {
        return Float.intBitsToFloat(r.getInt());
    }
}
