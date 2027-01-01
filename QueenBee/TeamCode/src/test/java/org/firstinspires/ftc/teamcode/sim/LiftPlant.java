package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * A 5203 13.7:1 motor lifting a 3.4 kg carriage on an 80 mm/turn belt against 3.2 N net [est]; hard stops at 0 and
 * 150 mm keep drawing stall current; 4.81 counts/mm [VERIFY].
 */
final class LiftPlant {
    static final double STALL_TORQUE_NM = 1.834;     // goBILDA 435 rpm sheet [VERIFY]
    static final double STALL_CURRENT_A = 9.2;
    static final double CARRIAGE_KG = 3.4;           // [est]
    static final double NET_LOAD_N = 3.2;            // [est]
    static final double FRICTION_N = 4.0;            // [est]

    final SimCommand power = new SimCommand(0);
    final double pulleyRadiusM = QbConfig.Lift.TRAVEL_PER_PULLEY_TURN_M / (2.0 * StrictMath.PI);
    final double freeMps = QbConfig.Lift.FREE_SPEED_MPS;
    final double topM = QbConfig.Lift.TRAVEL_M;
    final double massKg;

    double posM;
    double velMps;
    long counts;
    double countsPerS;
    double currentA;
    boolean overCurrent;
    /** The hub's current alert (A) as the robot wrote it; none until then [GUESS: the power-on level]. */
    double alertA = Double.NaN;

    LiftPlant(SimNoise noise, boolean spread) {
        massKg = CARRIAGE_KG * (spread ? 1.0 + noise.uniform(-0.1, 0.1) : 1.0);
    }

    void step(double batteryV, double h) {
        double u = Math.max(-1.0, Math.min(1.0, power.value));
        double drive = u * batteryV / DrivePlant.V_NOMINAL;
        double motorForce = u == 0.0 ? -STALL_TORQUE_NM / pulleyRadiusM * velMps / freeMps     // BRAKE short
                : STALL_TORQUE_NM / pulleyRadiusM * (drive - velMps / freeMps);
        double net = motorForce - NET_LOAD_N;
        double fric = FRICTION_N;
        double a;
        if (velMps == 0.0 && Math.abs(net) <= fric) {
            a = 0.0;
        } else {
            double dir = velMps != 0.0 ? Math.signum(velMps) : Math.signum(net);
            a = (net - fric * dir) / massKg;
        }
        double next = velMps + a * h;
        if (velMps != 0.0 && Math.signum(next) != Math.signum(velMps) && Math.abs(net) <= fric) {
            next = 0.0;
        }
        velMps = next;
        posM += velMps * h;
        if (posM < 0.0) {
            posM = 0.0;
            velMps = 0.0;
        } else if (posM > topM) {
            posM = topM;
            velMps = 0.0;
        }
        counts = (long) StrictMath.floor(posM * QbConfig.Lift.COUNTS_PER_M);
        countsPerS = velMps * QbConfig.Lift.COUNTS_PER_M;
        currentA = Math.abs(u) * STALL_CURRENT_A * Math.abs(drive - velMps / freeMps);
        overCurrent = currentA > alertA;
    }
}
