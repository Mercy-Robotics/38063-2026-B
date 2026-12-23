package org.firstinspires.ftc.teamcode.sim;

/**
 * True heading times a scale error, plus random-walk bias (0.1 deg/min) and noise (0.05 deg) [est], and the bump
 * tilt. A re-initialize clears the fault label, but a ZERO or JUMP offset stays.
 */
final class ImuPlant {
    /** Injectable faults. */
    enum Fault { NONE, FROZEN, IDENTITY, ZERO, JUMP }

    Fault fault = Fault.NONE;
    private double zeroHeadingRad;
    private double biasRad;
    private final double walkSigma;
    private final double whiteSigma;
    private final SimNoise noise;
    /** Heading scale error (0.01 = 1%). */
    double scaleError;
    /** The step a {@link Fault#JUMP} adds, rad. */
    double jumpRad = StrictMath.toRadians(30.0);
    private double offsetRad;
    /** Pitch and roll the world sets during a bump, rad (0 on the flat field). */
    double tiltPitchRad;
    double tiltRollRad;
    private double lastHeadingRad;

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
        lastHeadingRad = trueHeadingRad;
        biasRad = 0.0;
    }

    /** Injects {@code f} now: ZERO re-zeros at the present heading; JUMP adds {@link #jumpRad}. */
    void inject(Fault f) {
        fault = f;
        if (f == Fault.ZERO) {
            zeroHeadingRad = lastHeadingRad;
            offsetRad = -biasRad;
        } else if (f == Fault.JUMP) {
            offsetRad += jumpRad;
        }
    }

    void step(SimChassis c, double h) {
        biasRad += noise.gaussian(walkSigma * StrictMath.sqrt(h));
        lastHeadingRad = c.headingRad;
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
        double turned = (c.headingRad - zeroHeadingRad) * (1.0 + scaleError);
        double white = noise.gaussian(whiteSigma);
        if (fault == Fault.ZERO && turned == 0.0) {
            white = 0.0;                                   // exactly 0 at the reset
        }
        yawRad = PinpointPlant.wrap(turned + biasRad + offsetRad + white);
        yawRateRadPerS = c.omegaRadPerS * (1.0 + scaleError);
        pitchRad = tiltPitchRad;
        rollRad = tiltRollRad;
        double cy = StrictMath.cos(yawRad / 2.0);
        double sy = StrictMath.sin(yawRad / 2.0);
        if (pitchRad == 0.0 && rollRad == 0.0) {
            qw = cy;
            qx = 0.0;
            qy = 0.0;
            qz = sy;
            return;
        }
        double cp = StrictMath.cos(pitchRad / 2.0);
        double sp = StrictMath.sin(pitchRad / 2.0);
        double cr = StrictMath.cos(rollRad / 2.0);
        double sr = StrictMath.sin(rollRad / 2.0);
        qw = cr * cp * cy + sr * sp * sy;
        qx = sr * cp * cy - cr * sp * sy;
        qy = cr * sp * cy + sr * cp * sy;
        qz = cr * cp * sy - sr * sp * cy;
    }
}
