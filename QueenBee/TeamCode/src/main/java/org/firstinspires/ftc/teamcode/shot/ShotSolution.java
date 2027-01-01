package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * One loop's shot answer: the commands, the predicted flight, the check's result, and why there is no shot. SI units,
 * frame F.
 */
public final class ShotSolution {
    public boolean feasible;
    /** The flight check ran this loop. */
    public boolean verified;
    /** The release point settled. */
    public boolean converged;
    public boolean coldStart;
    /**
     * The aim is at our CELL that comes up next, and no shot is allowed until it is up. With {@link #feasible} false it
     * cannot be reached from here: drive instead of waiting.
     */
    public boolean nextCell;
    /** The wheel is short of the gate's band but rising, and will be in it at the release ({@code FireGate}). */
    public boolean wheelComingUp;
    /** {@link NoShotReason} bits; 0 when feasible. */
    public int noShotBits;
    /** The piece solved for; UNKNOWN when both were solved. */
    public BallType piece = BallType.UNKNOWN;

    // Commands.
    /** Ground-frame launch elevation. */
    public double thetaGRad;
    /** Main shaft. */
    public double wheelRadPerS;
    public double hoodRad;
    public double turretRad;
    /** Faces the target with or without a shot; NaN with no target. */
    public double trackRad = Double.NaN;
    /** Feedforward. */
    public double turretRateRadPerS;
    /** Shooter-frame launch speed. */
    public double shooterSpeedMps;

    // Release and flight. {@code releaseTimeS} is the predicted release on the loop clock.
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
    /** Entry angle to the opening plane. */
    public double betaRad;

    // The flight check: crossing point, then the miss from the aim point in the plane across the path.
    public double crossX;
    public double crossY;
    public double crossZ;
    public double missM;
    public double biasLatM;
    public double biasVertM;
    /** Margins to the opening's edges, less the ball radius. */
    public double mLatPlus;
    public double mLatMinus;
    public double mVertPlus;
    public double mVertMinus;
    public double sigmaLat;
    public double sigmaVert;
    public double pMake;
    public double confidence;
    public double liftAdviceScore;

    // The surface-only flight's bias and the slow nudge it feeds.
    public double biasLatA;
    public double biasVertA;
    public double nudgeV;
    public double nudgePsi;

    public int lookups;
    public int rk4Steps;
    public int passes;

    public void clear() {
        feasible = false;
        verified = false;
        converged = false;
        coldStart = false;
        nextCell = false;
        wheelComingUp = false;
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
        trackRad = Double.NaN;
        biasLatA = 0.0;
        biasVertA = 0.0;
        nudgeV = 0.0;
        nudgePsi = 0.0;
        lookups = 0;
        rk4Steps = 0;
        passes = 0;
    }

    /**
     * One flags int, the noShotBits, one packed counts int, then 36 float32 values. The replay log compares these
     * bytes.
     */
    public void write(LogRecord r) {
        int flags = (feasible ? 1 : 0) | (verified ? 2 : 0) | (converged ? 4 : 0) | (coldStart ? 8 : 0) | (nextCell ? 128 : 0)
                | (wheelComingUp ? 256 : 0)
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

    private static void f(LogRecord r, double v) {
        r.putInt(Float.floatToRawIntBits((float) v));
    }
}
