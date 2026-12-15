package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The flywheel (TEST-PLAN.md 6.3, first-order inertia in M1):
 * {@code J dw/dt = tau_stall (V u / V_nom - w / w_free) - b w - c sign(w)} on the motor shaft, with the main-shaft
 * inertia reflected through the 16T:24T belt ({@code QbConfig.Shooter}); the encoder counts 28 per motor turn. Ball
 * loads come with the balls (M5): {@link #ballLeft} sets the main shaft to the speed {@code TruthLaunch} leaves after a
 * ball (the wheel dip), and the motor recovers from there. Motor values from goBILDA's 6000 rpm sheet [VERIFY].
 */
final class FlywheelPlant {
    static final double STALL_TORQUE_NM = 0.1442;
    static final double STALL_CURRENT_A = 9.2;
    static final double VISCOUS_NM_PER_RAD_S = 2.0e-6;     // [est]
    static final double COULOMB_NM = 1.5e-3;               // [est]
    static final double OVER_CURRENT_A = 8.0;              // the setCurrentAlert level [est]

    final SimCommand power = new SimCommand(0);
    final double inertiaMotorKgM2;
    final double freeRadPerS = QbConfig.Shooter.MOTOR_FREE_RAD_PER_S;

    double motorRadPerS;
    double motorAngleRad;
    long counts;
    double countsPerS;
    double currentA;
    boolean overCurrent;
    /** Balls launched (M5 ball world). */
    int ballsLaunched;

    FlywheelPlant(SimNoise noise, boolean spread) {
        double r = QbConfig.Shooter.MAIN_PER_MOTOR_RATIO;
        inertiaMotorKgM2 = QbConfig.Shooter.INERTIA_MAIN_KG_M2 * r * r * (spread ? 1.0 + noise.uniform(-0.1, 0.1) : 1.0);
    }

    void step(double batteryV, double h) {
        double u = Math.max(-1.0, Math.min(1.0, power.value));
        double torque = u == 0.0 ? 0.0 : STALL_TORQUE_NM * (u * batteryV / DrivePlant.V_NOMINAL - motorRadPerS / freeRadPerS);
        double friction = VISCOUS_NM_PER_RAD_S * motorRadPerS;
        double coulomb = COULOMB_NM * Math.signum(motorRadPerS);
        double alpha = (torque - friction - coulomb) / inertiaMotorKgM2;
        double next = motorRadPerS + alpha * h;
        if (u == 0.0 && Math.signum(next) != Math.signum(motorRadPerS) && motorRadPerS != 0.0) {
            next = 0.0;                                   // friction stops it; never reverses it
        }
        motorRadPerS = next;
        motorAngleRad += motorRadPerS * h;
        counts = (long) StrictMath.floor(motorAngleRad / (2.0 * StrictMath.PI) * QbConfig.Shooter.MOTOR_COUNTS_PER_REV);
        countsPerS = motorRadPerS / (2.0 * StrictMath.PI) * QbConfig.Shooter.MOTOR_COUNTS_PER_REV;
        currentA = u == 0.0 ? 0.0
                : Math.abs(u) * Math.abs(STALL_CURRENT_A * (u * batteryV / DrivePlant.V_NOMINAL - motorRadPerS / freeRadPerS));
        overCurrent = currentA > OVER_CURRENT_A;
    }

    /** The main shaft speed right now (rad/s). */
    double mainRadPerS() {
        return motorRadPerS * QbConfig.Shooter.MAIN_PER_MOTOR_RATIO;
    }

    /** A ball left the wheels: the main shaft drops to {@code mainRadPerS} (never speeds up). */
    void ballLeft(double mainRadPerS) {
        double motor = mainRadPerS / QbConfig.Shooter.MAIN_PER_MOTOR_RATIO;
        if (Math.abs(motor) < Math.abs(motorRadPerS)) {
            motorRadPerS = motor;
        }
        ballsLaunched++;
    }
}
