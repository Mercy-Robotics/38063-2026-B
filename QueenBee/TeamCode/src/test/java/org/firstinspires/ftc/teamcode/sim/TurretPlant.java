package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The turret: two CR servos with a dead-band speed curve, lag, acceleration limit, hard stops at -200 and +200 deg,
 * and a Through Bore with backlash [est].
 */
final class TurretPlant {
    static final double DEAD = 0.05;
    static final double LAG_S = 0.02;
    /** Two goBILDA 2000-0025-0004 at 6 V (maker: 0.4609 N m stall, 24.353 rad/s free) through the ring gear. */
    static final double STALL_NM = 2.0 * 0.4609 * QbConfig.Turret.RATIO;
    static final double FREE_RAD_PER_S = 24.353 / QbConfig.Turret.RATIO;
    static final double INERTIA_KG_M2 = QbConfig.Turret.ROTATING_MASS_KG * 0.075 * 0.075; // radius of gyration [est]
    static final double FRICTION_NM = 0.25;          // [est]
    static final double BACKLASH_RAD = StrictMath.toRadians(0.5);

    final SimCommand power = new SimCommand(0);
    final double wFreeRadPerS;
    private double drive;
    final double stopRad = QbConfig.Turret.HARD_STOP_RAD;

    double angleRad;
    double rateRadPerS;
    private double encoderAngleRad;
    /** Lost zero, added to the encoder angle before the counts. */
    double zeroLossRad;
    long rawCounts;
    double rawCountsPerS;
    boolean atStop;

    TurretPlant(SimNoise noise, boolean spread) {
        wFreeRadPerS = FREE_RAD_PER_S * (spread ? 1.0 + noise.uniform(-0.1, 0.1) : 1.0);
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
        double target = a <= DEAD ? 0.0 : (a - DEAD) / (1.0 - DEAD) * Math.signum(u);
        drive += (target - drive) * h / (LAG_S + h);
        double torque = STALL_NM * (drive - rateRadPerS / wFreeRadPerS);
        if (rateRadPerS == 0.0 && Math.abs(torque) <= FRICTION_NM) {
            torque = 0.0;
        } else {
            torque -= FRICTION_NM * Math.signum(rateRadPerS != 0.0 ? rateRadPerS : torque);
        }
        double next = rateRadPerS + torque / INERTIA_KG_M2 * h;
        rateRadPerS = rateRadPerS != 0.0 && Math.signum(next) != Math.signum(rateRadPerS) ? 0.0 : next;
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
