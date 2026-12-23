package org.firstinspires.ftc.teamcode.sim.shot;

/** A core set swept by {@link #rr}, with its own e and mu. */
public abstract class ContactShape {
    public double rr;
    public double e;
    public double mu;
    public String name;

    ContactShape(String name, double rr, double e, double mu) {
        this.name = name;
        this.rr = rr;
        this.e = e;
        this.mu = mu;
    }

    /** Distance to the core set; {@code n} gets the unit normal from the core toward the point. */
    abstract double dist(double x, double y, double z, double[] n);

    /** The thinnest dimension (m); infinite for a half-space. */
    double thickness() {
        return 2.0 * rr;
    }

    private static double unit(double dx, double dy, double dz, double[] n) {
        double d = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (d > 0) {
            n[0] = dx / d;
            n[1] = dy / d;
            n[2] = dz / d;
        } else {
            n[0] = 0;
            n[1] = 0;
            n[2] = 1;
        }
        return d;
    }

    /** A planar convex plate (at most 8 vertices, in order). */
    public static final class Plate extends ContactShape {
        final double ox;
        final double oy;
        final double oz;
        final double nx;
        final double ny;
        final double nz;
        final double ax;
        final double ay;
        final double az;
        final double bx;
        final double by;
        final double bz;
        final double[] pu;
        final double[] pv;
        final int count;
        private final double[] vx3;
        private final double[] vy3;
        private final double[] vz3;

        public Plate(String name, double rr, double e, double mu, double... xyz) {
            super(name, rr, e, mu);
            count = xyz.length / 3;
            vx3 = new double[count];
            vy3 = new double[count];
            vz3 = new double[count];
            for (int i = 0; i < count; i++) {
                vx3[i] = xyz[3 * i];
                vy3[i] = xyz[3 * i + 1];
                vz3[i] = xyz[3 * i + 2];
            }
            ox = vx3[0];
            oy = vy3[0];
            oz = vz3[0];
            // a = first edge, n = a x (v2 - v0), b = n x a
            double ex = vx3[1] - ox;
            double ey = vy3[1] - oy;
            double ez = vz3[1] - oz;
            double el = Math.sqrt(ex * ex + ey * ey + ez * ez);
            ax = ex / el;
            ay = ey / el;
            az = ez / el;
            double fx = vx3[2] - ox;
            double fy = vy3[2] - oy;
            double fz = vz3[2] - oz;
            double cx = ay * fz - az * fy;
            double cy = az * fx - ax * fz;
            double cz = ax * fy - ay * fx;
            double cl = Math.sqrt(cx * cx + cy * cy + cz * cz);
            nx = cx / cl;
            ny = cy / cl;
            nz = cz / cl;
            bx = ny * az - nz * ay;
            by = nz * ax - nx * az;
            bz = nx * ay - ny * ax;
            pu = new double[count];
            pv = new double[count];
            for (int i = 0; i < count; i++) {
                double dx = vx3[i] - ox;
                double dy = vy3[i] - oy;
                double dz = vz3[i] - oz;
                pu[i] = dx * ax + dy * ay + dz * az;
                pv[i] = dx * bx + dy * by + dz * bz;
            }
        }

        @Override
        double dist(double x, double y, double z, double[] n) {
            double dx = x - ox;
            double dy = y - oy;
            double dz = z - oz;
            double h = dx * nx + dy * ny + dz * nz;
            double u = dx * ax + dy * ay + dz * az;
            double v = dx * bx + dy * by + dz * bz;
            if (inside2d(u, v)) {
                double s = h >= 0.0 ? 1.0 : -1.0;
                n[0] = s * nx;
                n[1] = s * ny;
                n[2] = s * nz;
                return Math.abs(h);
            }
            double best = Double.MAX_VALUE;
            double qx = 0;
            double qy = 0;
            double qz = 0;
            for (int i = 0; i < count; i++) {
                int j = (i + 1) % count;
                double sx = vx3[j] - vx3[i];
                double sy = vy3[j] - vy3[i];
                double sz = vz3[j] - vz3[i];
                double l2 = sx * sx + sy * sy + sz * sz;
                double t = ((x - vx3[i]) * sx + (y - vy3[i]) * sy + (z - vz3[i]) * sz) / l2;
                t = t < 0 ? 0 : (t > 1 ? 1 : t);
                double cx = vx3[i] + t * sx;
                double cy = vy3[i] + t * sy;
                double cz = vz3[i] + t * sz;
                double d2 = (x - cx) * (x - cx) + (y - cy) * (y - cy) + (z - cz) * (z - cz);
                if (d2 < best) {
                    best = d2;
                    qx = cx;
                    qy = cy;
                    qz = cz;
                }
            }
            double d = Math.sqrt(best);
            if (d > 0) {
                n[0] = (x - qx) / d;
                n[1] = (y - qy) / d;
                n[2] = (z - qz) / d;
            } else {
                n[0] = nx;
                n[1] = ny;
                n[2] = nz;
            }
            return d;
        }

        boolean inside2d(double u, double v) {
            boolean pos = false;
            boolean neg = false;
            for (int i = 0; i < count; i++) {
                int j = (i + 1) % count;
                double c = (pu[j] - pu[i]) * (v - pv[i]) - (pv[j] - pv[i]) * (u - pu[i]);
                if (c > 0) {
                    pos = true;
                } else if (c < 0) {
                    neg = true;
                }
                if (pos && neg) {
                    return false;
                }
            }
            return true;
        }
    }

    /** A rim: a segment swept by a radius. */
    public static final class Rim extends ContactShape {
        final double x0;
        final double y0;
        final double z0;
        final double sx;
        final double sy;
        final double sz;
        final double l2;

        public Rim(String name, double rr, double e, double mu, double x0, double y0, double z0, double x1, double y1,
                   double z1) {
            super(name, rr, e, mu);
            this.x0 = x0;
            this.y0 = y0;
            this.z0 = z0;
            sx = x1 - x0;
            sy = y1 - y0;
            sz = z1 - z0;
            l2 = sx * sx + sy * sy + sz * sz;
        }

        @Override
        double dist(double x, double y, double z, double[] n) {
            double t = l2 > 0 ? ((x - x0) * sx + (y - y0) * sy + (z - z0) * sz) / l2 : 0;
            t = t < 0 ? 0 : (t > 1 ? 1 : t);
            return unit(x - (x0 + t * sx), y - (y0 + t * sy), z - (z0 + t * sz), n);
        }
    }

    /**
     * A vertical cylinder wall about (cx, cy) from z0 up to z1, over {@code midRad} +/- {@code halfRad} (pi = the whole
     * ring). z1 = z0 is a thin ring.
     */
    public static final class Tube extends ContactShape {
        final double cx;
        final double cy;
        final double r;
        final double z0;
        final double z1;
        final double midRad;
        final double halfRad;

        public Tube(String name, double rr, double e, double mu, double cx, double cy, double r, double z0, double z1,
                    double midRad, double halfRad) {
            super(name, rr, e, mu);
            this.cx = cx;
            this.cy = cy;
            this.r = r;
            this.z0 = z0;
            this.z1 = z1;
            this.midRad = midRad;
            this.halfRad = halfRad;
        }

        @Override
        double dist(double x, double y, double z, double[] n) {
            double dx = x - cx;
            double dy = y - cy;
            double phi = StrictMath.atan2(dy, dx);
            double dphi = phi - midRad;
            while (dphi > StrictMath.PI) {
                dphi -= 2 * StrictMath.PI;
            }
            while (dphi < -StrictMath.PI) {
                dphi += 2 * StrictMath.PI;
            }
            if (Math.abs(dphi) <= halfRad) {
                double rho = Math.sqrt(dx * dx + dy * dy);
                double zc = z < z0 ? z0 : (z > z1 ? z1 : z);
                double qx;
                double qy;
                if (rho > 0) {
                    qx = cx + r * dx / rho;
                    qy = cy + r * dy / rho;
                } else {
                    qx = cx + r * StrictMath.cos(midRad);
                    qy = cy + r * StrictMath.sin(midRad);
                }
                return unit(x - qx, y - qy, z - zc, n);
            }
            // outside the arc: the nearer end line
            double bestD = Double.MAX_VALUE;
            for (int s = -1; s <= 1; s += 2) {
                double a = midRad + s * halfRad;
                double qx = cx + r * StrictMath.cos(a);
                double qy = cy + r * StrictMath.sin(a);
                double zc = z < z0 ? z0 : (z > z1 ? z1 : z);
                double ddx = x - qx;
                double ddy = y - qy;
                double ddz = z - zc;
                double d = Math.sqrt(ddx * ddx + ddy * ddy + ddz * ddz);
                if (d < bestD) {
                    bestD = d;
                    unit(ddx, ddy, ddz, n);
                }
            }
            return bestD;
        }
    }

    /** The field tiles: signed distance, so a ball below is pushed back up. */
    public static final class Ground extends ContactShape {
        final double z0;

        public Ground(double z0, double e, double mu) {
            super("tile", 0.0, e, mu);
            this.z0 = z0;
        }

        @Override
        double dist(double x, double y, double z, double[] n) {
            n[0] = 0;
            n[1] = 0;
            n[2] = 1;
            return z - z0;
        }

        @Override
        double thickness() {
            return Double.MAX_VALUE;
        }
    }
}
