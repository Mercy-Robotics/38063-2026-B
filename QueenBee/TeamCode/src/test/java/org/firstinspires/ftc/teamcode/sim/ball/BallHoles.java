package org.firstinspires.ftc.teamcode.sim.ball;

/**
 * The 26 round holes in a hollow POLLEN or NECTAR, for the ball sensors: a light ray passes a wall only through a hole.
 * Each ball enters the path turned at random and rolls on as it moves (the beam is its rolling axis).
 */
public final class BallHoles {
    /** {@code -Dholes=false}: solid balls. */
    private static final boolean ON = !"false".equals(System.getProperty("holes"));
    private static final double[] WALL_M = {0.00178, 0.00216};
    private static final double[] HOLE_R_M = {0.00559, 0.00806};
    /** The hole directions, from the maker's models. */
    private static final double[][][] AXES = {{
            {-0.3686, -0.2689, -0.8899},
            {-0.8899, -0.2689, -0.3686},
            {-0.8899, -0.2689, 0.3686},
            {-0.3686, -0.2689, 0.8899},
            {0.3686, -0.2689, 0.8899},
            {0.8899, -0.2689, 0.3686},
            {0.8899, -0.2689, -0.3686},
            {0.3686, -0.2689, -0.8899},
            {0.0000, -0.7556, -0.6551},
            {-0.6551, -0.7556, 0.0000},
            {-0.0000, -0.7556, 0.6551},
            {0.6551, -0.7556, 0.0000},
            {0.0000, -1.0000, 0.0000},
            {-0.7953, 0.2689, 0.5434},
            {-0.9466, 0.2689, -0.1781},
            {-0.5434, 0.2689, -0.7953},
            {0.1781, 0.2689, -0.9466},
            {0.7953, 0.2689, -0.5434},
            {0.9466, 0.2689, 0.1781},
            {0.5434, 0.2689, 0.7953},
            {-0.1781, 0.2689, 0.9466},
            {-0.3583, 0.7556, 0.5484},
            {-0.5484, 0.7556, -0.3583},
            {0.3583, 0.7556, -0.5484},
            {0.5484, 0.7556, 0.3583},
            {-0.0000, 1.0000, -0.0000}}, {
            {-0.3640, -0.3088, -0.8787},
            {-0.8787, -0.3088, -0.3640},
            {-0.8787, -0.3088, 0.3640},
            {-0.3640, -0.3088, 0.8787},
            {0.3640, -0.3088, 0.8787},
            {0.8787, -0.3088, 0.3640},
            {0.8787, -0.3088, -0.3640},
            {0.3640, -0.3088, -0.8787},
            {0.0000, -0.7899, -0.6133},
            {-0.6133, -0.7899, 0.0000},
            {-0.0000, -0.7899, 0.6133},
            {0.6133, -0.7899, 0.0000},
            {0.0000, -1.0000, 0.0000},
            {-0.0000, 0.3088, -0.9511},
            {0.6726, 0.3088, -0.6726},
            {0.9511, 0.3088, -0.0000},
            {0.6726, 0.3088, 0.6726},
            {0.0000, 0.3088, 0.9511},
            {-0.6726, 0.3088, 0.6726},
            {-0.9511, 0.3088, 0.0000},
            {-0.6726, 0.3088, -0.6726},
            {-0.2347, 0.7899, -0.5666},
            {0.5666, 0.7899, -0.2347},
            {0.2347, 0.7899, 0.5666},
            {-0.5666, 0.7899, 0.2347},
            {-0.0000, 1.0000, -0.0000}}};
    /** The break-beam: LED and receiver lens radius (m), and the offsets of the rays traced across it, in lens radii. */
    private static final double LENS_R_M = 0.0025;
    private static final double[][] RAYS = {{0, 0}, {0.7, 0}, {-0.7, 0}, {0, 0.7}, {0, -0.7}, {0.5, 0.5}, {0.5, -0.5},
            {-0.5, 0.5}, {-0.5, -0.5}};

    private BallHoles() {
    }

    /** Turns a ball that enters the path at random. */
    static void turn(Ball b, long nowNs) {
        java.util.SplittableRandom r = new java.util.SplittableRandom(nowNs * 31L + b.id);
        double u = r.nextDouble();
        double a = 2.0 * Math.PI * r.nextDouble();
        double c = 2.0 * Math.PI * r.nextDouble();
        b.qx = Math.sqrt(1.0 - u) * Math.sin(a);
        b.qy = Math.sqrt(1.0 - u) * Math.cos(a);
        b.qz = Math.sqrt(u) * Math.sin(c);
        b.qw = Math.sqrt(u) * Math.cos(c);
    }

    /** The point (from the ball's center; x along the path, y along the beam, z up) is in one of its holes. */
    private static boolean inHole(Ball b, double x, double y, double z) {
        // undo the roll about y, then the starting turn
        double a = b.s / b.radius();
        double ca = Math.cos(a);
        double sa = Math.sin(a);
        double rx = ca * x - sa * z;
        double rz = sa * x + ca * z;
        double tx = 2.0 * (-b.qy * rz + b.qz * y);
        double ty = 2.0 * (-b.qz * rx + b.qx * rz);
        double tz = 2.0 * (-b.qx * y + b.qy * rx);
        double px = rx + b.qw * tx - b.qy * tz + b.qz * ty;
        double py = y + b.qw * ty - b.qz * tx + b.qx * tz;
        double pz = rz + b.qw * tz - b.qx * ty + b.qy * tx;
        double n2 = px * px + py * py + pz * pz;
        double r2 = HOLE_R_M[b.piece] * HOLE_R_M[b.piece];
        for (double[] d : AXES[b.piece]) {
            double along = px * d[0] + py * d[1] + pz * d[2];
            if (along > 0.0 && n2 - along * along < r2) {
                return true;
            }
        }
        return false;
    }

    /** True if the ball stops all of the gate's break-beam, {@code ds} ahead of its center. A few percent of the light is enough to read clear. */
    static boolean blocks(Ball b, double ds) {
        double r = b.radius();
        if (Math.abs(ds) >= r + LENS_R_M) {
            return false;
        }
        for (double[] ray : RAYS) {
            if (clear(b, ds + ray[0] * LENS_R_M, ray[1] * LENS_R_M)) {
                return false;
            }
        }
        return true;
    }

    private static boolean clear(Ball b, double x, double z) {
        double r = b.radius();
        double ri = r - WALL_M[b.piece];
        double q = x * x + z * z;
        if (q >= r * r) {
            return true;
        }
        if (!ON || Boolean.getBoolean("solidS2") || q >= ri * ri) {
            return false;
        }
        double yo = Math.sqrt(r * r - q);
        double yi = Math.sqrt(ri * ri - q);
        return inHole(b, x, yo, z) && inHole(b, x, yi, z) && inHole(b, x, -yi, z) && inHole(b, x, -yo, z);
    }

    /**
     * How far S1 sees along one ray (m), infinite when it hits nothing: from ({@code x}, {@code y}, {@code z}) off the
     * ball's center, in the unit direction ({@code dx}, {@code dy}, {@code dz}).
     */
    static double range(Ball b, double x, double y, double z, double dx, double dy, double dz) {
        double out = hit(b.radius(), x, y, z, dx, dy, dz, -1);
        if (Double.isNaN(out)) {
            return Double.POSITIVE_INFINITY;
        }
        double ri = b.radius() - WALL_M[b.piece];
        double in = hit(ri, x, y, z, dx, dy, dz, -1);
        if (!ON || Boolean.getBoolean("solidS1") || Double.isNaN(in) || !inHole(b, x + out * dx, y + out * dy, z + out * dz)
                || !inHole(b, x + in * dx, y + in * dy, z + in * dz)) {
            return out;
        }
        double far = hit(ri, x, y, z, dx, dy, dz, 1);
        return inHole(b, x + far * dx, y + far * dy, z + far * dz) ? Double.POSITIVE_INFINITY : far;
    }

    private static double hit(double r, double x, double y, double z, double dx, double dy, double dz, int side) {
        double m = x * dx + y * dy + z * dz;
        double q = m * m - (x * x + y * y + z * z - r * r);
        return q < 0.0 ? Double.NaN : -m + side * Math.sqrt(q);
    }
}
