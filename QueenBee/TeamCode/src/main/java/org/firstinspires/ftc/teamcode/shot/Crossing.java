package org.firstinspires.ftc.teamcode.shot;

/** Where a flight crosses the target plane going in: time, point, and velocity (SI, frame F). */
public final class Crossing {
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

    public double speed() {
        return Math.sqrt(vx * vx + vy * vy + vz * vz);
    }

    /** Positive going down. */
    public double descentRad() {
        return StrictMath.atan2(-vz, Math.sqrt(vx * vx + vy * vy));
    }
}
