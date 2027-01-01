package org.firstinspires.ftc.teamcode.sim.ball;

import java.util.SplittableRandom;

/**
 * Continuous gate crank, one turn per ball, no phase sensor: the finger is clear between the release angle and its
 * mirror. Rate and angle have seeded spreads [est]; faults: stuck, out of phase.
 */
public final class GateCrankTruth {
    /**
     * Full-command crank rate, rad/s: a goBILDA 25-4 on the Control Hub's 5 V turns in 0.32 s without load (0.055 s per
     * 60 deg at 4.8 V, 0.043 at 6 V); 0.35 with the finger [est, 0.25 to 0.45, gate bench test].
     */
    public static final double FULL_RATE_RAD_PER_S = 2.0 * StrictMath.PI / 0.35;
    /** Command dead zone of the CR servo [est]. */
    public static final double DEAD_ZONE = 0.05;
    /** Release angle (deg): the finger is clear from here to 360 minus it [est, MEASURE]. */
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
    /** Crank radius, and the finger tip's place with the gate closed (robot x, m; CAD). */
    static final double CRANK_M = 0.5 * org.firstinspires.ftc.teamcode.config.generated.QbConfig.Indexer.GATE_STROKE_M;
    static final double TIP_X_M = -0.118;
    /** The finger cannot close past this tip position (robot x, m): a ball is there. */
    double ballAtX = Double.NEGATIVE_INFINITY;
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

    /** Sets the crank's phase (deg) before START: an out-of-phase gate. */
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
        turn(stuck ? 0.0 : rateAt(power), h);
    }

    /** One step at a crank rate (rad/s), unless a ball holds the finger. */
    void turn(double radPerS, double h) {
        rateRadPerS = radPerS;
        double before = angleRad;
        double tip = tipX();
        angleRad += rateRadPerS * h;
        if (tipX() < tip && tipX() < ballAtX) {
            angleRad = before;                           // the finger presses on the ball and the servo stalls
            rateRadPerS = 0.0;
        }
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

    /** The finger tip (robot x, m): over the column closed, drawn back toward +x open; this seed's crank is set a bit off. */
    double tipX() {
        return TIP_X_M + CRANK_M
                * (1.0 - StrictMath.cos(angleRad - releaseRad + StrictMath.toRadians(RELEASE_NOMINAL_DEG)));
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
