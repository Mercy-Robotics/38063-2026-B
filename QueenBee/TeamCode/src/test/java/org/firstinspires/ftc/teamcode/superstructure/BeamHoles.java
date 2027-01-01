package org.firstinspires.ftc.teamcode.superstructure;

import java.util.SplittableRandom;

/** The 26 round holes of a hollow POLLEN or NECTAR at the gate's break-beam: a ray passes a wall only through a hole. */
final class BeamHoles {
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
    /** The beam: LED and receiver lens radius (m), and the rays traced across it, in lens radii. */
    private static final double LENS_R_M = 0.0025;
    private static final double[][] RAYS = {{0, 0}, {0.7, 0}, {-0.7, 0}, {0, 0.7}, {0, -0.7}, {0.5, 0.5}, {0.5, -0.5},
            {-0.5, 0.5}, {-0.5, -0.5}};

    private BeamHoles() {
    }

    /** A way a ball can lie: a random turn, as a unit quaternion (x, y, z, w). */
    static double[] turn(int seed) {
        SplittableRandom r = new SplittableRandom(seed);
        double u = r.nextDouble();
        double a = 2.0 * Math.PI * r.nextDouble();
        double c = 2.0 * Math.PI * r.nextDouble();
        return new double[] {Math.sqrt(1.0 - u) * Math.sin(a), Math.sqrt(1.0 - u) * Math.cos(a),
                Math.sqrt(u) * Math.sin(c), Math.sqrt(u) * Math.cos(c)};
    }

    /**
     * True if the ball stops all of the beam, {@code ds} ahead of its center, rolled by {@code roll} about the beam's
     * axis. A few percent of the light is enough to read clear. {@code piece}: 0 POLLEN, 1 NECTAR.
     */
    static boolean blocks(int piece, double r, double[] q, double roll, double ds) {
        for (double[] ray : RAYS) {
            if (clear(piece, r, q, roll, ds + ray[0] * LENS_R_M, ray[1] * LENS_R_M)) {
                return false;
            }
        }
        return true;
    }

    private static boolean clear(int piece, double r, double[] q, double roll, double x, double z) {
        double ri = r - WALL_M[piece];
        double d = x * x + z * z;
        if (d >= r * r) {
            return true;
        }
        if (d >= ri * ri) {
            return false;
        }
        double yo = Math.sqrt(r * r - d);
        double yi = Math.sqrt(ri * ri - d);
        return inHole(piece, q, roll, x, yo, z) && inHole(piece, q, roll, x, yi, z)
                && inHole(piece, q, roll, x, -yi, z) && inHole(piece, q, roll, x, -yo, z);
    }

    private static boolean inHole(int piece, double[] q, double roll, double x, double y, double z) {
        double ca = Math.cos(roll);
        double sa = Math.sin(roll);
        double rx = ca * x - sa * z;
        double rz = sa * x + ca * z;
        double tx = 2.0 * (-q[1] * rz + q[2] * y);
        double ty = 2.0 * (-q[2] * rx + q[0] * rz);
        double tz = 2.0 * (-q[0] * y + q[1] * rx);
        double px = rx + q[3] * tx - q[1] * tz + q[2] * ty;
        double py = y + q[3] * ty - q[2] * tx + q[0] * tz;
        double pz = rz + q[3] * tz - q[0] * ty + q[1] * tx;
        double n2 = px * px + py * py + pz * pz;
        for (double[] axis : AXES[piece]) {
            double along = px * axis[0] + py * axis[1] + pz * axis[2];
            if (along > 0.0 && n2 - along * along < HOLE_R_M[piece] * HOLE_R_M[piece]) {
                return true;
            }
        }
        return false;
    }
}
