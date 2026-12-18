package org.firstinspires.ftc.teamcode.nav;

import java.util.List;

import com.kinetic.auto.KineticPath;

import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.Detour;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;

/**
 * Kinetic's cubic path to Pedro-free control points (AUTO-PLANNER.md 10.3; AUTONOMY.md 7): segment i to i+1 of a
 * {@link KineticPath} is {@code Bezier(anchor_i, next_i, prev_{i+1}, anchor_{i+1})} (a null handle is the anchor
 * itself), in the project's {@code pedro} frame (inches from the same corner and axes as F), written to a
 * {@link PathResult} in meters. A path with more than {@link PathResult#MAX_SEGMENTS} segments keeps evenly spaced
 * anchors with Catmull-Rom handles (flagged by {@link #lastApproximated()}). Also: the {@link Detour} polyline as straight
 * cubic segments (the cached leg), the velocity-seeded first handle, evaluation, length, the 0.25 in shape check, and the
 * footprint sweep against the HIVE frame and the walls. Conversion runs on the worker or at INIT; the evaluation helpers
 * are allocation-free. One instance per user.
 */
public final class KineticToPedro {
    /** Meters per inch. */
    public static final double M_PER_IN = FieldFrames.M_PER_IN;
    /** The converted shape stays within this of the Kinetic path (0.25 in, AUTO-PLANNER.md 10.3). */
    public static final double SHAPE_TOL_M = 0.25 * M_PER_IN;
    /** Evaluation samples per segment for length and sweeps. */
    public static final int SAMPLES = 16;
    /** Velocity seeding below this speed aims the first handle at the goal (AUTO-PLANNER.md 10.2). */
    public static final double SEED_MIN_MPS = 0.3;

    private boolean approximated;

    /**
     * Converts {@code waypoints} (pedro frame, inches) to {@code out} (meters); returns the segment count (0 when fewer
     * than two waypoints). Sets {@code out.valid}, {@code reason} OK, the points, and {@code lengthM}.
     */
    public int convert(List<KineticPath.Waypoint> waypoints, PathResult out) {
        approximated = false;
        out.valid = false;
        out.segmentCount = 0;
        int n = waypoints == null ? 0 : waypoints.size();
        if (n < 2) {
            return 0;
        }
        int segs = n - 1;
        if (segs <= PathResult.MAX_SEGMENTS) {
            for (int i = 0; i < segs; i++) {
                KineticPath.Waypoint a = waypoints.get(i);
                KineticPath.Waypoint b = waypoints.get(i + 1);
                int k = 3 * i;
                out.pointX[k] = a.ax * M_PER_IN;
                out.pointY[k] = a.ay * M_PER_IN;
                out.pointX[k + 1] = (a.next != null ? a.next[0] : a.ax) * M_PER_IN;
                out.pointY[k + 1] = (a.next != null ? a.next[1] : a.ay) * M_PER_IN;
                out.pointX[k + 2] = (b.prev != null ? b.prev[0] : b.ax) * M_PER_IN;
                out.pointY[k + 2] = (b.prev != null ? b.prev[1] : b.ay) * M_PER_IN;
                out.pointX[k + 3] = b.ax * M_PER_IN;
                out.pointY[k + 3] = b.ay * M_PER_IN;
            }
            out.segmentCount = segs;
        } else {
            approximated = true;
            int m = PathResult.MAX_SEGMENTS;
            for (int j = 0; j <= m; j++) {
                KineticPath.Waypoint w = waypoints.get(pick(j, m, n));
                out.pointX[3 * j] = w.ax * M_PER_IN;
                out.pointY[3 * j] = w.ay * M_PER_IN;
            }
            catmullRom(out, m);
            out.segmentCount = m;
        }
        out.valid = true;
        out.reason = PathResult.OK;
        out.lengthM = lengthM(out);
        return out.segmentCount;
    }

    private static int pick(int j, int m, int n) {
        return (int) Math.round((double) j * (n - 1) / m);
    }

    /** Handles from the anchors (Catmull-Rom, a third of the neighbor chord). */
    private static void catmullRom(PathResult out, int segs) {
        for (int i = 0; i < segs; i++) {
            int a = 3 * i;
            int b = 3 * (i + 1);
            int pa = Math.max(0, i - 1) * 3;
            int nb = Math.min(segs, i + 2) * 3;
            double tax = (out.pointX[b] - out.pointX[pa]) / 6.0;
            double tay = (out.pointY[b] - out.pointY[pa]) / 6.0;
            double tbx = (out.pointX[nb] - out.pointX[a]) / 6.0;
            double tby = (out.pointY[nb] - out.pointY[a]) / 6.0;
            out.pointX[a + 1] = out.pointX[a] + tax;
            out.pointY[a + 1] = out.pointY[a] + tay;
            out.pointX[a + 2] = out.pointX[b] - tbx;
            out.pointY[a + 2] = out.pointY[b] - tby;
        }
    }

    /** The last {@link #convert} kept fewer anchors than Kinetic gave (the shape may differ by more than 0.25 in). */
    public boolean lastApproximated() {
        return approximated;
    }

    /**
     * The cached leg: the {@link Detour} route from (sx, sy) as straight cubic segments (handles at the thirds). Returns
     * the segment count. Allocation-free.
     */
    public static int fromDetour(Detour d, double sx, double sy, PathResult out) {
        int n = Math.min(d.count(), PathResult.MAX_SEGMENTS);
        double px = sx;
        double py = sy;
        for (int i = 0; i < n; i++) {
            double qx = d.x(i);
            double qy = d.y(i);
            int k = 3 * i;
            out.pointX[k] = px;
            out.pointY[k] = py;
            out.pointX[k + 1] = px + (qx - px) / 3.0;
            out.pointY[k + 1] = py + (qy - py) / 3.0;
            out.pointX[k + 2] = px + 2.0 * (qx - px) / 3.0;
            out.pointY[k + 2] = py + 2.0 * (qy - py) / 3.0;
            out.pointX[k + 3] = qx;
            out.pointY[k + 3] = qy;
            px = qx;
            py = qy;
        }
        out.segmentCount = n;
        out.valid = n > 0;
        out.lengthM = d.length();
        return n;
    }

    /**
     * The velocity-seeded first handle (AUTO-PLANNER.md 10.2): {@code P1 = P0 + v T / 3}, capped at a third of the first
     * segment's chord; below {@link #SEED_MIN_MPS} it is left aimed along the segment. Allocation-free.
     */
    public static void seedStart(PathResult r, double vx, double vy, double durationS) {
        if (r.segmentCount < 1 || !(durationS > 0.0)) {
            return;
        }
        double speed = StrictMath.hypot(vx, vy);
        if (!(speed >= SEED_MIN_MPS)) {
            return;
        }
        double chord = StrictMath.hypot(r.pointX[3] - r.pointX[0], r.pointY[3] - r.pointY[0]);
        double len = Math.min(speed * durationS / 3.0, chord / 3.0);
        r.pointX[1] = r.pointX[0] + vx / speed * len;
        r.pointY[1] = r.pointY[0] + vy / speed * len;
    }

    /** X of segment {@code s} at parameter {@code t} (0 to 1). */
    public static double x(PathResult r, int s, double t) {
        int k = 3 * s;
        return bez(r.pointX[k], r.pointX[k + 1], r.pointX[k + 2], r.pointX[k + 3], t);
    }

    public static double y(PathResult r, int s, double t) {
        int k = 3 * s;
        return bez(r.pointY[k], r.pointY[k + 1], r.pointY[k + 2], r.pointY[k + 3], t);
    }

    static double bez(double p0, double p1, double p2, double p3, double t) {
        double u = 1.0 - t;
        return u * u * u * p0 + 3.0 * u * u * t * p1 + 3.0 * u * t * t * p2 + t * t * t * p3;
    }

    /** Sampled length (m). */
    public static double lengthM(PathResult r) {
        double len = 0.0;
        for (int s = 0; s < r.segmentCount; s++) {
            double px = x(r, s, 0.0);
            double py = y(r, s, 0.0);
            for (int i = 1; i <= SAMPLES; i++) {
                double t = (double) i / SAMPLES;
                double qx = x(r, s, t);
                double qy = y(r, s, t);
                len += StrictMath.hypot(qx - px, qy - py);
                px = qx;
                py = qy;
            }
        }
        return len;
    }

    /**
     * The footprint sweep (AUTO-PLANNER.md 10.2 final-curve check): every sample stays out of the HIVE frame grown by
     * {@code hiveGrowM} and at least {@code wallM} inside the walls, skipping the first {@code skipStartM} (a start
     * inside the inflated set may still leave it). True when clear.
     */
    public static boolean sweepClear(PathResult r, double hiveGrowM, double wallM, double skipStartM) {
        double along = 0.0;
        double px = r.segmentCount > 0 ? x(r, 0, 0.0) : 0.0;
        double py = r.segmentCount > 0 ? y(r, 0, 0.0) : 0.0;
        for (int s = 0; s < r.segmentCount; s++) {
            for (int i = 1; i <= SAMPLES; i++) {
                double t = (double) i / SAMPLES;
                double qx = x(r, s, t);
                double qy = y(r, s, t);
                along += StrictMath.hypot(qx - px, qy - py);
                px = qx;
                py = qy;
                if (along < skipStartM) {
                    continue;
                }
                if (StaticKeepOuts.insideHive(qx, qy, hiveGrowM) || !StaticKeepOuts.insideField(qx, qy, wallM)) {
                    return false;
                }
            }
        }
        return true;
    }

    /**
     * The shape check: the largest distance (m) from a sample of the Kinetic path ({@code waypoints}, inches) to the
     * converted path's samples (the dense nearest-sample distance). Tests and INIT only (it walks lists).
     */
    public static double maxDeviationM(List<KineticPath.Waypoint> waypoints, PathResult r) {
        double worst = 0.0;
        int segs = waypoints.size() - 1;
        for (int i = 0; i < segs; i++) {
            KineticPath.Waypoint a = waypoints.get(i);
            KineticPath.Waypoint b = waypoints.get(i + 1);
            double[] p1 = a.next != null ? a.next : new double[]{a.ax, a.ay};
            double[] p2 = b.prev != null ? b.prev : new double[]{b.ax, b.ay};
            for (int k = 0; k <= SAMPLES; k++) {
                double t = (double) k / SAMPLES;
                double kx = bez(a.ax, p1[0], p2[0], b.ax, t) * M_PER_IN;
                double ky = bez(a.ay, p1[1], p2[1], b.ay, t) * M_PER_IN;
                worst = Math.max(worst, nearest(r, kx, ky));
            }
        }
        return worst;
    }

    private static double nearest(PathResult r, double px, double py) {
        double best = Double.POSITIVE_INFINITY;
        int dense = SAMPLES * 8;
        for (int s = 0; s < r.segmentCount; s++) {
            for (int i = 0; i <= dense; i++) {
                double t = (double) i / dense;
                best = Math.min(best, StrictMath.hypot(x(r, s, t) - px, y(r, s, t) - py));
            }
        }
        return best;
    }
}
