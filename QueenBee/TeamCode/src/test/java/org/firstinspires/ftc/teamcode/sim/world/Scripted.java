package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.sim.SimWorld;

/**
 * Follows time-stamped waypoints (match s, x and y m, heading rad): feed-forward along the segment plus a proportional
 * correction. It stands where it is before the first time and holds the last pose after the last.
 */
public final class Scripted implements AgentPolicy {
    private final double[] t;
    private final double[] x;
    private final double[] y;
    private final double[] h;

    private Scripted(int n) {
        t = new double[n];
        x = new double[n];
        y = new double[n];
        h = new double[n];
    }

    /** One waypoint per row of (t, x, y, heading), the times increasing. */
    public static Scripted of(double[][] rows) {
        Scripted s = new Scripted(rows.length);
        for (int i = 0; i < rows.length; i++) {
            if (i > 0 && !(rows[i][0] > rows[i - 1][0])) {
                throw new IllegalArgumentException("waypoint times must increase");
            }
            s.t[i] = rows[i][0];
            s.x[i] = rows[i][1];
            s.y[i] = rows[i][2];
            s.h[i] = rows[i][3];
        }
        return s;
    }

    /** The segment (from waypoint k to k + 1) that match time {@code tS} falls in. */
    private int segment(double tS) {
        int k = 0;
        while (k < t.length - 2 && tS >= t[k + 1]) {
            k++;
        }
        return k;
    }

    @Override
    public void command(SimAgent self, SimWorld world, double tS, double[] out) {
        int n = t.length;
        double tx;
        double ty;
        double th;
        double fx = 0.0;
        double fy = 0.0;
        if (tS < t[0]) {
            tx = self.xM;
            ty = self.yM;
            th = self.headingRad;
        } else if (tS >= t[n - 1]) {
            tx = x[n - 1];
            ty = y[n - 1];
            th = h[n - 1];
        } else {
            int k = segment(tS);
            double dt = t[k + 1] - t[k];
            double u = (tS - t[k]) / dt;
            tx = x[k] + u * (x[k + 1] - x[k]);
            ty = y[k] + u * (y[k + 1] - y[k]);
            th = h[k] + u * Steer.wrap(h[k + 1] - h[k]);
        }
        // the feed-forward leads by the drive's time constant, so the lagging drive meets each waypoint on time
        double lead = tS + Arena.AGENT_TAU_S;
        if (lead > t[0] && lead < t[n - 1]) {
            int k = segment(lead);
            double dt = t[k + 1] - t[k];
            fx = (x[k + 1] - x[k]) / dt;
            fy = (y[k + 1] - y[k]) / dt;
        }
        double vx = fx + Steer.KP * (tx - self.xM);
        double vy = fy + Steer.KP * (ty - self.yM);
        double v = Math.sqrt(vx * vx + vy * vy);
        if (v > Arena.AGENT_MAX_MPS) {
            vx *= Arena.AGENT_MAX_MPS / v;
            vy *= Arena.AGENT_MAX_MPS / v;
        }
        out[0] = vx;
        out[1] = vy;
        out[2] = Steer.KTH * Steer.wrap(th - self.headingRad);
    }
}
