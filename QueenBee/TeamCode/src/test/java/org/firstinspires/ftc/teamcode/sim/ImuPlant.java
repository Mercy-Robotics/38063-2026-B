package org.firstinspires.ftc.teamcode.sim;

/**
 * The Control Hub IMU (TEST-PLAN.md 6.3): the true heading since power-up plus a random-walk bias (0.1 deg/min) and
 * white noise (0.05 deg) [est until FL-07], tilt 0 on a flat field, and a yaw-only quaternion. Faults (AUTO-SPIN 6.1,
 * LOCALIZATION.md 6.4 and 6.6.7): {@link Fault#FROZEN} holds the last values; {@link Fault#IDENTITY} reports the
 * identity quaternion (yaw 0) after a reset by static.
 */
final class ImuPlant {
    /** Injectable faults. */
    enum Fault { NONE, FROZEN, IDENTITY }

    Fault fault = Fault.NONE;
    private double zeroHeadingRad;
    private double biasRad;
    private final double walkSigma;
    private final double whiteSigma;
    private final SimNoise noise;

    double yawRad;
    double yawRateRadPerS;
    double pitchRad;
    double rollRad;
    double qw = 1.0;
    double qx;
    double qy;
    double qz;

    ImuPlant(SimNoise noise, boolean spread) {
        this.noise = noise;
        walkSigma = spread ? StrictMath.toRadians(0.1) / 60.0 : 0.0;
        whiteSigma = spread ? StrictMath.toRadians(0.05) : 0.0;
    }

    /** Sets the heading the IMU calls zero (power-up at the chassis's start heading). */
    void powerUp(double trueHeadingRad) {
        zeroHeadingRad = trueHeadingRad;
        biasRad = 0.0;
    }

    void step(SimChassis c, double h) {
        biasRad += noise.gaussian(walkSigma * StrictMath.sqrt(h));
        if (fault == Fault.FROZEN) {
            return;
        }
        if (fault == Fault.IDENTITY) {
            yawRad = 0.0;
            yawRateRadPerS = 0.0;
            qw = 1.0;
            qx = 0.0;
            qy = 0.0;
            qz = 0.0;
            return;
        }
        yawRad = PinpointPlant.wrap(c.headingRad - zeroHeadingRad + biasRad + noise.gaussian(whiteSigma));
        yawRateRadPerS = c.omegaRadPerS;
        pitchRad = 0.0;
        rollRad = 0.0;
        qw = StrictMath.cos(yawRad / 2.0);
        qx = 0.0;
        qy = 0.0;
        qz = StrictMath.sin(yawRad / 2.0);
    }
}
