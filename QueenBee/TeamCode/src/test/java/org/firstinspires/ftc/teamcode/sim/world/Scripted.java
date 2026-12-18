package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.sim.SimWorld;

/**
 * SCRIPTED (AUTONOMY.md 11.1): time-stamped waypoints in match seconds (x, y m, heading rad, frame F); the agent tracks
 * the pose interpolated at the match time (feed-forward along the segment plus a proportional correction), holds the
 * first pose before the first time and the last pose after the last. Used for the world-record partner's route (with
 * {@link Donor}) and any hand-written traffic. Deterministic; no allocation per step.
 */
public final class Scripted implements AgentPolicy {
    private final double[] t;
    private final double[] x;
    private final double[] y;
    private final double[] h;
    /** Speed cap (m/s). */
    public double maxMps = Arena.AGENT_MAX_MPS;

    /** Waypoints: times strictly increasing; all four arrays the same length (at least 1). */
    public Scripted(double[] t, double[] x, double[] y, double[] h) {
        if (t.length == 0 || x.length != t.length || y.length != t.length || h.length != t.length) {
            throw new IllegalArgumentException("waypoint arrays must be non-empty and the same length");
        }
        for (int i = 1; i < t.length; i++) {
            if (!(t[i] > t[i - 1])) {
                throw new IllegalArgumentException("waypoint times must increase");
            }
        }
        this.t = t.clone();
        this.x = x.clone();
        this.y = y.clone();
        this.h = h.clone();
    }

    /** One waypoint list from rows of (t, x, y, heading). */
    public static Scripted of(double[][] rows) {
        int n = rows.length;
        double[] t = new double[n];
        double[] x = new double[n];
        double[] y = new double[n];
        double[] h = new double[n];
        for (int i = 0; i < n; i++) {
            t[i] = rows[i][0];
            x[i] = rows[i][1];
            y[i] = rows[i][2];
            h[i] = rows[i][3];
        }
        return new Scripted(t, x, y, h);
    }

    public int size() {
        return t.length;
    }

    /** The last waypoint's time (s). */
    public double endS() {
        return t[t.length - 1];
    }

    @Override
    public void command(SimAgent self, SimWorld world, double tS, double[] out) {
        int n = t.length;
        double tx;
        double ty;
        double th;
        double fx = 0.0;
        double fy = 0.0;
        if (tS <= t[0] || n == 1) {
            tx = x[0];
            ty = y[0];
            th = h[0];
            if (n == 1 || tS < t[0]) {
                // before the route: hold the start pose
                tx = n == 1 ? x[0] : self.xM;
                ty = n == 1 ? y[0] : self.yM;
                th = n == 1 ? h[0] : self.headingRad;
            }
        } else if (tS >= t[n - 1]) {
            tx = x[n - 1];
            ty = y[n - 1];
            th = h[n - 1];
        } else {
            int k = 0;
            while (k < n - 2 && tS >= t[k + 1]) {
                k++;
            }
            double dt = t[k + 1] - t[k];
            double u = (tS - t[k]) / dt;
            tx = x[k] + u * (x[k + 1] - x[k]);
            ty = y[k] + u * (y[k + 1] - y[k]);
            th = h[k] + u * Steer.wrap(h[k + 1] - h[k]);
        }
        // the feed-forward leads by the drive's time constant, so the lagging drive meets each waypoint on time
        double lead = tS + Arena.AGENT_TAU_S;
        if (n > 1 && lead > t[0] && lead < t[n - 1]) {
            int k = 0;
            while (k < n - 2 && lead >= t[k + 1]) {
                k++;
            }
            double dt = t[k + 1] - t[k];
            fx = (x[k + 1] - x[k]) / dt;
            fy = (y[k + 1] - y[k]) / dt;
        }
        double vx = fx + Steer.KP * (tx - self.xM);
        double vy = fy + Steer.KP * (ty - self.yM);
        double v = Math.sqrt(vx * vx + vy * vy);
        if (v > maxMps) {
            vx *= maxMps / v;
            vy *= maxMps / v;
        }
        out[0] = vx;
        out[1] = vy;
        out[2] = Steer.KTH * Steer.wrap(th - self.headingRad);
    }
}
