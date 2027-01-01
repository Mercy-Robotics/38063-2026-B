package org.firstinspires.ftc.teamcode.sim;

/**
 * A roller or crank: speed follows {@code power x free speed} with a first-order lag. Ball load {@link #loadFrac}
 * slows it and adds current; {@link #jammed} holds 10% speed at near-stall current.
 */
final class RollerPlant {
    final SimCommand power = new SimCommand(0);
    final double freeRadPerS;
    final double countsPerRev;
    final double tauS;
    final double stallCurrentA;
    /** The hub's current alert for a roller motor (A) [est]. */
    static final double OVER_CURRENT_A = FlywheelPlant.OVER_CURRENT_A;
    /** A jammed roller turns at this share of its command [est]. */
    static final double JAM_SPEED_SHARE = 0.10;

    double rateRadPerS;
    double angleRad;
    long counts;
    double countsPerS;
    double currentA;
    /** Ball load: share of the free speed the balls take (0 to 1). */
    double loadFrac;
    /** A wedged ball holds the roller. */
    boolean jammed;
    /** The hub's over-current alert. */
    boolean overCurrent;

    RollerPlant(double freeRadPerS, double countsPerRev, double tauS, double stallCurrentA) {
        this.freeRadPerS = freeRadPerS;
        this.countsPerRev = countsPerRev;
        this.tauS = tauS;
        this.stallCurrentA = stallCurrentA;
    }

    void step(double batteryV, double h) {
        double u = Math.max(-1.0, Math.min(1.0, power.value));
        double target = u * freeRadPerS * batteryV / DrivePlant.V_NOMINAL;
        if (loadFrac != 0.0 || jammed) {
            target *= jammed ? JAM_SPEED_SHARE : 1.0 - Math.min(0.9, loadFrac);
        }
        rateRadPerS += (target - rateRadPerS) * h / (tauS + h);
        angleRad += rateRadPerS * h;
        counts = (long) StrictMath.floor(angleRad / (2.0 * StrictMath.PI) * countsPerRev);
        countsPerS = rateRadPerS / (2.0 * StrictMath.PI) * countsPerRev;
        currentA = Math.abs(u) * stallCurrentA * Math.max(0.0, Math.abs(target - rateRadPerS) / Math.max(freeRadPerS, 1e-9))
                + 0.25 * Math.abs(u);
        if (jammed) {
            currentA = Math.abs(u) * stallCurrentA * (1.0 - JAM_SPEED_SHARE) + 0.25 * Math.abs(u);
        } else if (loadFrac != 0.0) {
            currentA += Math.abs(u) * stallCurrentA * Math.min(0.9, loadFrac);
        }
        overCurrent = currentA > OVER_CURRENT_A;
    }
}
