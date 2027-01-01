package org.firstinspires.ftc.teamcode.sim.camera;

import java.util.ArrayList;
import java.util.List;
import java.util.SplittableRandom;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.perception.CameraModel;

/**
 * Draws what the webcam would see: gray foam tiles, hollow balls with 26 round holes, and upright FLOWER pipes, ray cast
 * through {@link CameraModel} for a robot at the origin. Sizes of balls and tiles are {@code FieldConfig}'s; every
 * color, light, hole, and noise number here is a GUESS, not measured on a real camera.
 */
final class ScenePainter {
    static final int W = CameraModel.WIDTH_PX;
    static final int H = CameraModel.HEIGHT_PX;
    // sRGB, all GUESS (range: any channel may be off by 30)
    static final double[] YELLOW = {235, 205, 30};
    static final double[] RED = {200, 30, 40};
    static final double[] BLUE = {30, 75, 185};
    static final double[] GREEN = {30, 140, 60};
    private static final double[] FOAM = {118, 118, 120};
    private static final double[] SEAM = {80, 80, 82};
    /** Hole diameter over ball diameter: GUESS, range 0.1 to 0.2. */
    private static final double HOLE_SHARE = 0.15;
    /** Sensor noise (levels, one sigma): GUESS, range 1 to 8. */
    private static final double NOISE = 3.0;
    private static final int SUB = 2;

    /** Light levels and tints, all GUESS. */
    enum Light {
        BRIGHT(1.2, 1.2, 1.2, false), DIM(0.45, 0.45, 0.45, false), WARM(1.05, 0.88, 0.62, false),
        GLARE(1.1, 1.1, 1.1, true);

        final double[] gain;
        final boolean glare;

        Light(double r, double g, double b, boolean glare) {
            gain = new double[] {r, g, b};
            this.glare = glare;
        }
    }

    private static final double[] LIGHT = unit(0.3, 0.2, 1.0);
    private static final double[][] HOLES = holes();

    private static final class Sphere {
        double[] c;
        double r;
        double[] color;
        double spin;
    }

    /** The pipes stand on the FLOWER's ring (the official model), above the opening. */
    private static final double PIPE_FROM_M = 0.108;

    private static final class Pipe {
        double x;
        double y;
        double r;
        double height;
        double[] color;
    }

    private final CameraModel camera;
    private final List<Sphere> balls = new ArrayList<>();
    private final List<Pipe> pipes = new ArrayList<>();

    ScenePainter(CameraModel camera) {
        this.camera = camera;
    }

    ScenePainter ball(double x, double y, double z, double diameter, double[] color, double spin) {
        Sphere s = new Sphere();
        s.c = new double[] {x, y, z};
        s.r = diameter / 2.0;
        s.color = color;
        s.spin = spin;
        balls.add(s);
        return this;
    }

    ScenePainter pipe(double x, double y, double diameter, double height, double[] color) {
        Pipe p = new Pipe();
        p.x = x;
        p.y = y;
        p.r = diameter / 2.0;
        p.height = height;
        p.color = color;
        pipes.add(p);
        return this;
    }

    /** The frame as RGBA bytes, row-major. */
    byte[] paint(Light light, long seed) {
        return paint(light, 1.0, seed);
    }

    /** The same with the whole frame at {@code level} times the light's brightness. */
    byte[] paint(Light light, double level, long seed) {
        SplittableRandom rng = new SplittableRandom(seed);
        byte[] out = new byte[W * H * 4];
        double[] o = {camera.mountXM(), camera.mountYM(), camera.mountZM()};
        double[] floor = new double[2];
        double[] sum = new double[3];
        for (int v = 0; v < H; v++) {
            for (int u = 0; u < W; u++) {
                sum[0] = sum[1] = sum[2] = 0.0;
                for (int k = 0; k < SUB * SUB; k++) {
                    double pu = u + (k % SUB + 0.5) / SUB;
                    double pv = v + (k / SUB + 0.5) / SUB;
                    if (!camera.pixelToFloor(pu, pv, 0.0, 0.0, 0.0, 0.0, floor)) {
                        continue; // above the horizon: black (the 25 deg pitch keeps the whole frame on the floor)
                    }
                    double[] d = unit(floor[0] - o[0], floor[1] - o[1], -o[2]);
                    double[] c = trace(o, d, light);
                    for (int i = 0; i < 3; i++) {
                        sum[i] += Math.min(255.0, c[i] * light.gain[i] * level);
                    }
                }
                int p = 4 * (v * W + u);
                for (int i = 0; i < 3; i++) {
                    double n = NOISE * (rng.nextDouble() + rng.nextDouble() + rng.nextDouble() - 1.5) * 2.0;
                    out[p + i] = (byte) Math.max(0, Math.min(255, Math.round(sum[i] / (SUB * SUB) + n)));
                }
                out[p + 3] = (byte) 255;
            }
        }
        return out;
    }

    private double[] trace(double[] o, double[] d, Light light) {
        double best = -o[2] / d[2]; // the floor
        double[] color = null;
        for (Pipe p : pipes) {
            double ox = o[0] - p.x;
            double oy = o[1] - p.y;
            double a = d[0] * d[0] + d[1] * d[1];
            double b = ox * d[0] + oy * d[1];
            double q = b * b - a * (ox * ox + oy * oy - p.r * p.r);
            if (q <= 0.0) {
                continue;
            }
            double t = (-b - Math.sqrt(q)) / a;
            double z = o[2] + t * d[2];
            if (t > 0.0 && t < best && z >= PIPE_FROM_M && z <= p.height) {
                best = t;
                color = shade(p.color, unit(ox + t * d[0], oy + t * d[1], 0.0), d, light);
            }
        }
        for (Sphere s : balls) {
            double[] m = {o[0] - s.c[0], o[1] - s.c[1], o[2] - s.c[2]};
            double b = dot(m, d);
            double q = b * b - dot(m, m) + s.r * s.r;
            if (q <= 0.0) {
                continue;
            }
            double root = Math.sqrt(q);
            for (int side = -1; side <= 1; side += 2) { // the near wall, then the inside of the far wall
                double t = -b + side * root;
                if (t <= 0.0 || t >= best) {
                    continue;
                }
                double[] n = unit(m[0] + t * d[0], m[1] + t * d[1], m[2] + t * d[2]);
                if (hole(n, s.spin)) {
                    continue;
                }
                best = t;
                if (side < 0) {
                    color = shade(s.color, n, d, light);
                } else {
                    color = new double[] {0.45 * s.color[0], 0.45 * s.color[1], 0.45 * s.color[2]};
                }
                break;
            }
        }
        if (color != null) {
            return color;
        }
        double x = o[0] + best * d[0];
        double y = o[1] + best * d[1];
        double pitch = FieldConfig.FIELD_TILE_PITCH_M;
        boolean seam = Math.abs(Math.IEEEremainder(x - 0.9, pitch)) < 0.004
                || Math.abs(Math.IEEEremainder(y - 0.3, pitch)) < 0.004;
        double[] base = seam ? SEAM : FOAM;
        double shine = light.glare ? 130.0 * Math.exp(-((x - 1.0) * (x - 1.0) + (y - 0.1) * (y - 0.1)) / 0.08) : 0.0;
        return new double[] {base[0] + shine, base[1] + shine, base[2] + shine};
    }

    private static double[] shade(double[] base, double[] n, double[] d, Light light) {
        double k = 0.55 + 0.45 * Math.max(0.0, dot(n, LIGHT));
        double spec = 0.0;
        if (light.glare) {
            double[] half = unit(LIGHT[0] - d[0], LIGHT[1] - d[1], LIGHT[2] - d[2]);
            spec = 330.0 * Math.pow(Math.max(0.0, dot(n, half)), 25.0);
        }
        return new double[] {base[0] * k + spec, base[1] * k + spec, base[2] * k + spec};
    }

    private static boolean hole(double[] n, double spin) {
        double c = Math.cos(spin);
        double s = Math.sin(spin);
        // turn about z, then tip about x by the same angle, so each spin shows a different face
        double x = c * n[0] + s * n[1];
        double y0 = -s * n[0] + c * n[1];
        double y = c * y0 + s * n[2];
        double z = -s * y0 + c * n[2];
        double limit = Math.cos(Math.asin(HOLE_SHARE));
        for (double[] h : HOLES) {
            if (h[0] * x + h[1] * y + h[2] * z > limit) {
                return true;
            }
        }
        return false;
    }

    /** The 26 directions of a cube's faces, edges, and corners. */
    private static double[][] holes() {
        double[][] out = new double[26][];
        int n = 0;
        for (int x = -1; x <= 1; x++) {
            for (int y = -1; y <= 1; y++) {
                for (int z = -1; z <= 1; z++) {
                    if (x != 0 || y != 0 || z != 0) {
                        out[n++] = unit(x, y, z);
                    }
                }
            }
        }
        return out;
    }

    private static double[] unit(double x, double y, double z) {
        double n = Math.sqrt(x * x + y * y + z * z);
        return new double[] {x / n, y / n, z / n};
    }

    private static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }
}
