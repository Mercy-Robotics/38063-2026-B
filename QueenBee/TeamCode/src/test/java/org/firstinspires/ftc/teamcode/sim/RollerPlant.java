package org.firstinspires.ftc.teamcode.sim;

/**
 * A roller or crank (TEST-PLAN.md 6.3, roller speeds only in M1; balls come in M5): the output speed follows
 * {@code power x free speed} with a first-order lag, and the encoder (if any) counts at the motor's counts per output
 * turn. Used for the indexer, the intake, and the gate crank (a CR servo with no encoder, decision A6).
 */
final class RollerPlant {
    final SimCommand power = new SimCommand(0);
    final double freeRadPerS;
    final double countsPerRev;
    final double tauS;
    final double stallCurrentA;

    double rateRadPerS;
    double angleRad;
    long counts;
    double countsPerS;
    double currentA;

    RollerPlant(double freeRadPerS, double countsPerRev, double tauS, double stallCurrentA) {
        this.freeRadPerS = freeRadPerS;
        this.countsPerRev = countsPerRev;
        this.tauS = tauS;
        this.stallCurrentA = stallCurrentA;
    }

    void step(double batteryV, double h) {
        double u = Math.max(-1.0, Math.min(1.0, power.value));
        double target = u * freeRadPerS * batteryV / DrivePlant.V_NOMINAL;
        rateRadPerS += (target - rateRadPerS) * h / (tauS + h);
        angleRad += rateRadPerS * h;
        counts = (long) StrictMath.floor(angleRad / (2.0 * StrictMath.PI) * countsPerRev);
        countsPerS = rateRadPerS / (2.0 * StrictMath.PI) * countsPerRev;
        currentA = Math.abs(u) * stallCurrentA * Math.max(0.0, Math.abs(target - rateRadPerS) / Math.max(freeRadPerS, 1e-9))
                + 0.25 * Math.abs(u);
    }
}
