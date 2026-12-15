package org.firstinspires.ftc.teamcode.shot;

/**
 * Where a flight crosses a target plane (SHOT-PHYSICS.md 6.2): time, point, and velocity there, from the cubic Hermite
 * curve between the two RK4 states that bracket the crossing. Preallocated; {@link FlightModel#runToPlane} fills it.
 */
public final class Crossing {
    /** The run crossed the plane going in (signed distance from positive to negative). */
    public boolean found;
    public double tS;
    public double x;
    public double y;
    public double z;
    public double vx;
    public double vy;
    public double vz;

    public void clear() {
        found = false;
        tS = 0.0;
        x = 0.0;
        y = 0.0;
        z = 0.0;
        vx = 0.0;
        vy = 0.0;
        vz = 0.0;
    }

    /** Speed at the crossing (m/s). */
    public double speed() {
        return Math.sqrt(vx * vx + vy * vy + vz * vz);
    }

    /** Descent angle at the crossing (rad, positive going down). */
    public double descentRad() {
        return StrictMath.atan2(-vz, Math.sqrt(vx * vx + vy * vy));
    }

    public void copyFrom(Crossing o) {
        found = o.found;
        tS = o.tS;
        x = o.x;
        y = o.y;
        z = o.z;
        vx = o.vx;
        vy = o.vy;
        vz = o.vz;
    }
}
