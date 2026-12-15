package org.firstinspires.ftc.teamcode.sim.ball;

import java.util.SplittableRandom;

/**
 * The gate crank's truth (ARCHITECTURE.md 10.3, TEST-PLAN.md 6.3 indexer-and-gate row): a continuous 25-4 servo turning
 * a Scotch-yoke crank one full turn per ball, with no phase sensor on the robot. The crank angle integrates the true
 * servo rate; the finger is clear of the staged ball for the part of the turn between the release angle and its mirror
 * ({@link #open}); a full turn always brings the finger back to closed.
 *
 * <p>True rate = command past the dead zone x the full rate x (1 + a per-seed error, sigma 3%) x (1 + a per-turn error,
 * +/-2%); the release angle is drawn per seed (+/-10 deg) [est, gate bench test M9]. Faults: {@link #stuck} (the crank
 * does not turn whatever the command, TEST-PLAN.md 6.7 "Stuck gate") and {@link #startPhaseDeg} (out of phase at
 * START). Seeded; no allocation after construction.
 */
public final class GateCrankTruth {
    /** Full-command crank rate, rad/s: one turn in about 0.30 s [est, gate bench test M9]. */
    public static final double FULL_RATE_RAD_PER_S = 2.0 * StrictMath.PI / 0.30;
    /** Command dead zone of the CR servo [est]. */
    public static final double DEAD_ZONE = 0.05;
    /** Nominal release angle (deg): the finger is clear from here to 360 minus it [est, MEASURE on the bench]. */
    public static final double RELEASE_NOMINAL_DEG = 120.0;
    /** Release angle spread per seed (deg) [est]. */
    public static final double RELEASE_SPREAD_DEG = 10.0;
    /** Per-seed rate error sigma and per-turn spread [est]. */
    public static final double RATE_SIGMA = 0.03;
    public static final double TURN_SPREAD = 0.02;

    private final SplittableRandom rng;
    /** This seed's rate factor (1 + N(0, 3%)). */
    public final double seedRateFactor;
    /** This seed's release angle, rad. */
    public final double releaseRad;
    private double turnFactor = 1.0;

    /** Continuous crank angle (rad); 0 = finger fully closed. */
    public double angleRad;
    /** True crank rate (rad/s). */
    public double rateRadPerS;
    /** Whole turns completed forward. */
    public int turns;
    /** The crank cannot turn (a stuck crank). */
    public boolean stuck;
    private boolean wasOpen;
    /** Openings so far (each is one chance to release one ball). */
    public int openings;

    public GateCrankTruth(long seed, boolean spread) {
        rng = new SplittableRandom(seed);
        double g = gaussian();
        seedRateFactor = spread ? 1.0 + RATE_SIGMA * g : 1.0;
        double rel = spread ? RELEASE_NOMINAL_DEG + RELEASE_SPREAD_DEG * (2.0 * rng.nextDouble() - 1.0)
                : RELEASE_NOMINAL_DEG;
        releaseRad = StrictMath.toRadians(rel);
        turnFactor = spread ? 1.0 + TURN_SPREAD * (2.0 * rng.nextDouble() - 1.0) : 1.0;
        this.spread = spread;
    }

    private final boolean spread;

    /** Sets the crank's phase (deg) before START: an out-of-phase gate (TEST-PLAN.md 6.7). */
    public void startPhaseDeg(double deg) {
        angleRad = StrictMath.toRadians(deg);
        wasOpen = open();
    }

    /** The true rate at a command (rad/s), with this seed's and this turn's errors. */
    public double rateAt(double power) {
        double u = Math.max(-1.0, Math.min(1.0, power));
        double a = Math.abs(u);
        if (a <= DEAD_ZONE) {
            return 0.0;
        }
        return Math.signum(u) * FULL_RATE_RAD_PER_S * (a - DEAD_ZONE) / (1.0 - DEAD_ZONE) * seedRateFactor * turnFactor;
    }

    /** One physics step at command {@code power}. */
    public void step(double power, double h) {
        rateRadPerS = stuck ? 0.0 : rateAt(power);
        double before = angleRad;
        angleRad += rateRadPerS * h;
        double twoPi = 2.0 * StrictMath.PI;
        if (StrictMath.floor(angleRad / twoPi) > StrictMath.floor(before / twoPi)) {
            turns++;
            if (spread) {
                turnFactor = 1.0 + TURN_SPREAD * (2.0 * rng.nextDouble() - 1.0);
            }
        }
        boolean o = open();
        if (o && !wasOpen) {
            openings++;
        }
        wasOpen = o;
    }

    /** Crank phase in [0, 2 pi). */
    public double phaseRad() {
        double twoPi = 2.0 * StrictMath.PI;
        double p = angleRad % twoPi;
        return p < 0.0 ? p + twoPi : p;
    }

    /** The finger is clear of the staged ball now. */
    public boolean open() {
        double p = phaseRad();
        return p >= releaseRad && p <= 2.0 * StrictMath.PI - releaseRad;
    }

    /** Finger travel from closed (m) for a crank of {@code radiusM}: {@code R (1 - cos phase)}. */
    public double fingerTravelM(double radiusM) {
        return radiusM * (1.0 - StrictMath.cos(phaseRad()));
    }

    private double gaussian() {
        double u1 = Math.max(1e-300, rng.nextDouble());
        double u2 = rng.nextDouble();
        return StrictMath.sqrt(-2.0 * StrictMath.log(u1)) * StrictMath.cos(2.0 * StrictMath.PI * u2);
    }
}
