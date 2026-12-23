package org.firstinspires.ftc.teamcode.math;

/** A mutable 3-vector filled in place (no allocation). Every method writes {@code this}; an argument may be this. */
public final class Vec3 {
    public double x;
    public double y;
    public double z;

    public Vec3() {
    }

    public Vec3(double x, double y, double z) {
        this.x = x;
        this.y = y;
        this.z = z;
    }

    public Vec3 set(double x, double y, double z) {
        this.x = x;
        this.y = y;
        this.z = z;
        return this;
    }

    public Vec3 set(Vec3 o) {
        x = o.x;
        y = o.y;
        z = o.z;
        return this;
    }

    public Vec3 zero() {
        x = 0.0;
        y = 0.0;
        z = 0.0;
        return this;
    }

    /** this = a + b. */
    public Vec3 add(Vec3 a, Vec3 b) {
        return set(a.x + b.x, a.y + b.y, a.z + b.z);
    }

    /** this = a - b. */
    public Vec3 sub(Vec3 a, Vec3 b) {
        return set(a.x - b.x, a.y - b.y, a.z - b.z);
    }

    /** this = a * s. */
    public Vec3 scale(Vec3 a, double s) {
        return set(a.x * s, a.y * s, a.z * s);
    }

    /** this = this + a * s. */
    public Vec3 addScaled(Vec3 a, double s) {
        return set(x + a.x * s, y + a.y * s, z + a.z * s);
    }

    /** this = a x b. */
    public Vec3 cross(Vec3 a, Vec3 b) {
        return set(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
    }

    /** a . b. */
    public static double dot(Vec3 a, Vec3 b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    public double dot(Vec3 o) {
        return x * o.x + y * o.y + z * o.z;
    }

    public double norm() {
        return Math.sqrt(x * x + y * y + z * z);
    }

    /** Length of the horizontal part (x, y). */
    public double normXy() {
        return Math.sqrt(x * x + y * y);
    }

    /** Scales to unit length; a zero vector stays zero. Returns the old length. */
    public double normalize() {
        double n = norm();
        if (n > 0.0) {
            x /= n;
            y /= n;
            z /= n;
        }
        return n;
    }

    public boolean isFinite() {
        return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(z);
    }

    public double distanceTo(Vec3 o) {
        double dx = x - o.x;
        double dy = y - o.y;
        double dz = z - o.z;
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
    }
}
