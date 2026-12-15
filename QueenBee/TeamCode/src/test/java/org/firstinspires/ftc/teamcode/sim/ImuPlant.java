package org.firstinspires.ftc.teamcode.sim;

/**
 * The Control Hub IMU (TEST-PLAN.md 6.3): the true heading since power-up times (1 + a scale error), plus a
 * random-walk bias (0.1 deg/min) and white noise (0.05 deg) [est until FL-07], the tilt a bump sets (flat field
 * otherwise), and the matching quaternion. Faults (AUTO-SPIN 6.1, LOCALIZATION.md 6.4 and 6.6.7, M3-PLAN.md 6):
 * <ul>
 * <li>{@link Fault#FROZEN}: holds the last values, bit for bit;</li>
 * <li>{@link Fault#IDENTITY}: the SDK's identity-quaternion fallback (yaw 0, quaternion 1, 0, 0, 0) after a static
 * reset;</li>
 * <li>{@link Fault#ZERO}: a reset by static re-zeros the yaw where the robot points: it reads exactly 0 at the fault,
 * then follows the robot from there;</li>
 * <li>{@link Fault#JUMP}: the yaw steps by {@link #jumpRad} at the fault, then follows the robot.</li>
 * </ul>
 * A re-initialize ({@code IMU_REINIT}) clears the fault label; the new zero of {@code ZERO} and the step of
 * {@code JUMP} stay (the chip does not know the old heading). Scale error and tilt are 0 unless a scenario sets them,
 * so the M1 and M2 runs read the same bits.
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
    /** Heading scale error (0.01 = 1%), set by a scenario. */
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

    /** Injects {@code f} now (ZERO re-zeros at the robot's present heading; JUMP adds {@link #jumpRad}). */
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
