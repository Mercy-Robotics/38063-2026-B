package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The turret (TEST-PLAN.md 6.3): two continuous servos with the speed curve
 * {@code w = w_max max(0, |u| - d) / (1 - d) sign(u)}, a first-order lag, an acceleration limit, hard stops at -200
 * and +200 deg (the turret stops dead and the servos keep pushing), and a Through Bore read through backlash at
 * 22,528 counts per turret turn ({@code QbConfig.Turret}). Values [est] until the bench tune (M9).
 */
final class TurretPlant {
    static final double DEAD = 0.05;
    static final double LAG_S = 0.03;
    static final double ACCEL_RAD_PER_S2 = StrictMath.toRadians(3000.0);
    static final double BACKLASH_RAD = StrictMath.toRadians(0.5);

    final SimCommand power = new SimCommand(0);
    final double wMaxRadPerS;
    final double stopRad = QbConfig.Turret.HARD_STOP_RAD;

    double angleRad;
    double rateRadPerS;
    private double encoderAngleRad;
    /**
     * A lost turret zero (M3 fault matrix, {@code SimWorld.turretZeroLoss}): added to the encoder angle before the counts,
     * so the robot's turret angle is off by this much while the real turret is where the plant says.
     */
    double zeroLossRad;
    long rawCounts;
    double rawCountsPerS;
    boolean atStop;

    TurretPlant(SimNoise noise, boolean spread) {
        wMaxRadPerS = QbConfig.Turret.SERVO_TOP_SPEED_RAD_PER_S * (spread ? 1.0 + noise.uniform(-0.1, 0.1) : 1.0);
    }

    /** The pit crew sets the turret by hand (at rest) at {@code rad}, for example on the ZERO stop before INIT confirm. */
    void placeAt(double rad) {
        angleRad = rad;
        encoderAngleRad = rad;
        rateRadPerS = 0.0;
        rawCounts = (long) StrictMath.floor((encoderAngleRad + zeroLossRad) * QbConfig.Turret.COUNTS_PER_RAD);
        rawCountsPerS = 0.0;
    }

    void step(double h) {
        double u = Math.max(-1.0, Math.min(1.0, power.value));
        double a = Math.abs(u);
        double target = a <= DEAD ? 0.0 : wMaxRadPerS * (a - DEAD) / (1.0 - DEAD) * Math.signum(u);
        double want = (target - rateRadPerS) * h / (LAG_S + h);
        double maxStep = ACCEL_RAD_PER_S2 * h;
        rateRadPerS += Math.max(-maxStep, Math.min(maxStep, want));
        angleRad += rateRadPerS * h;
        atStop = false;
        if (angleRad > stopRad) {
            angleRad = stopRad;
            rateRadPerS = 0.0;
            atStop = true;
        } else if (angleRad < -stopRad) {
            angleRad = -stopRad;
            rateRadPerS = 0.0;
            atStop = true;
        }
        // The encoder gear follows the ring through a backlash band.
        if (angleRad - encoderAngleRad > BACKLASH_RAD / 2.0) {
            encoderAngleRad = angleRad - BACKLASH_RAD / 2.0;
        } else if (encoderAngleRad - angleRad > BACKLASH_RAD / 2.0) {
            encoderAngleRad = angleRad + BACKLASH_RAD / 2.0;
        }
        rawCounts = (long) StrictMath.floor((encoderAngleRad + zeroLossRad) * QbConfig.Turret.COUNTS_PER_RAD);
        rawCountsPerS = rateRadPerS * QbConfig.Turret.COUNTS_PER_RAD;
    }
}
