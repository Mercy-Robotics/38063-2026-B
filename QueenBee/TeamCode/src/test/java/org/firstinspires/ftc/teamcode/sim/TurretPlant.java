package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

import java.util.EnumSet;

/**
 * The turret: two CR servos with a dead-band speed curve, lag, acceleration limit, hard stops at -200 and +200 deg,
 * and a Through Bore with backlash [est].
 */
final class TurretPlant {
    static final double DEAD = 0.05;
    static final double LAG_S = 0.03;
    static final double ACCEL_RAD_PER_S2 = StrictMath.toRadians(3000.0);
    static final double BACKLASH_RAD = StrictMath.toRadians(0.5);
    /** goBILDA 2000-0025-0004 at 6 V: 230 rpm no load (DATASHEET), through the 176T ring and 64T pinions (CAD). */
    static final double NO_LOAD_RAD_PER_S = 230.0 * 2.0 * StrictMath.PI / 60.0 * 64.0 / 176.0;
    // Per-seed ranges, all GUESS until the bench tests.
    /** The loaded speed over the no-load speed (ring friction, cable wrap). */
    static final double LOAD_LOW = 0.70;
    static final double LOAD_HIGH = 0.95;
    static final double SERVO_SPREAD = 0.08;
    static final double DEAD_LOW = 0.03;
    static final double DEAD_HIGH = 0.08;
    static final double PLAY_LOW_RAD = StrictMath.toRadians(0.3);
    static final double PLAY_HIGH_RAD = StrictMath.toRadians(2.0);

    final SimCommand power = new SimCommand(0);
    /** Each servo's speed at full power and no load, at the turret, and its dead band. */
    private final double[] wMax = new double[2];
    private final double[] dead = {DEAD, DEAD};
    /** The share of that speed the load leaves. */
    private final double load;
    private final double backlashRad;
    private final boolean playInRate;
    final double stopRad = QbConfig.Turret.HARD_STOP_RAD;

    double angleRad;
    double rateRadPerS;
    private double encoderAngleRad;
    /** Lost zero, added to the encoder angle before the counts. */
    double zeroLossRad;
    long rawCounts;
    double rawCountsPerS;
    boolean atStop;

    TurretPlant(SimNoise noise, boolean spread, EnumSet<SimDraw> draws) {
        double nominal = QbConfig.Turret.SERVO_TOP_SPEED_RAD_PER_S * (spread ? 1.0 + noise.uniform(-0.1, 0.1) : 1.0);
        double drag = noise.uniform(LOAD_LOW, LOAD_HIGH);
        boolean real = draws.contains(SimDraw.TURRET_SPEED);
        boolean pair = draws.contains(SimDraw.TURRET_PAIR);
        load = real ? drag : 1.0;
        for (int i = 0; i < 2; i++) {
            double speed = 1.0 + noise.uniform(-SERVO_SPREAD, SERVO_SPREAD);
            double band = noise.uniform(DEAD_LOW, DEAD_HIGH);
            wMax[i] = (real ? NO_LOAD_RAD_PER_S : nominal) * (pair ? speed : 1.0);
            dead[i] = pair ? band : DEAD;
        }
        double play = noise.uniform(PLAY_LOW_RAD, PLAY_HIGH_RAD);
        playInRate = draws.contains(SimDraw.GEAR_PLAY);
        backlashRad = playInRate ? play : BACKLASH_RAD;
    }

    /** One servo's no-load speed at command {@code u}. */
    private double servoSpeed(int i, double u) {
        double a = Math.abs(u);
        return a <= dead[i] ? 0.0 : wMax[i] * (a - dead[i]) / (1.0 - dead[i]) * Math.signum(u);
    }

    /** Both servos' current at 6 V: each draws with the gap between the speed it asks for and the speed it gets. */
    double servoCurrentA() {
        double u = Math.max(-1.0, Math.min(1.0, power.value));
        double amps = 0.0;
        for (int i = 0; i < 2; i++) {
            if (Math.abs(u) > dead[i]) {
                double gap = Math.min(1.0, Math.abs(servoSpeed(i, u) - rateRadPerS) / wMax[i]);
                amps += SimWorld.SPEED_SERVO_NO_LOAD_A
                        + (SimWorld.SPEED_SERVO_STALL_A - SimWorld.SPEED_SERVO_NO_LOAD_A) * gap;
            }
        }
        return amps;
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
        // Both pinions drive one ring, so it settles between what the two servos ask for.
        double target = load * (servoSpeed(0, u) + servoSpeed(1, u)) / 2.0;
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
        double was = encoderAngleRad;
        if (angleRad - encoderAngleRad > backlashRad / 2.0) {
            encoderAngleRad = angleRad - backlashRad / 2.0;
        } else if (encoderAngleRad - angleRad > backlashRad / 2.0) {
            encoderAngleRad = angleRad + backlashRad / 2.0;
        }
        rawCounts = (long) StrictMath.floor((encoderAngleRad + zeroLossRad) * QbConfig.Turret.COUNTS_PER_RAD);
        double seen = playInRate && h > 0.0 ? (encoderAngleRad - was) / h : rateRadPerS;
        rawCountsPerS = seen * QbConfig.Turret.COUNTS_PER_RAD;
    }
}
