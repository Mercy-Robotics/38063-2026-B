package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallLaunch;

/**
 * Each launched ball's true path for the view (SIM-3D-DESIGN 3.3 {@code Sim/Shot/TrueArc}, 3.5 FLIGHT): at launch it
 * asks {@link BallLaunch#sampleLast} for the true flight (release to its end, every {@link #SAMPLE_S}) and keeps it per
 * ball slot, so a ball in flight is drawn on its arc instead of at its landing point (QB-SIM gap 3). The latest launch
 * is also the true arc, kept for {@link #KEEP_S} after it ends. Preallocated; reads only.
 */
public final class FlightTrack implements BallLaunch.Watcher {
    /** Sample spacing (s). */
    public static final double SAMPLE_S = 0.010;
    /** Points per flight at most (the launcher's 4 s limit at 10 ms, plus the end point). */
    public static final int MAX_POINTS = 402;
    /** How long the true arc stays up after its flight ends (s). */
    public static final double KEEP_S = 2.0;

    private final double[][] xyz;
    private final int[] count;
    private final long[] launchNs;
    private final long[] endNs;
    private int lastSlot = -1;
    /** Launches seen. */
    public int launches;

    public FlightTrack(int slots) {
        xyz = new double[slots][3 * MAX_POINTS];
        count = new int[slots];
        launchNs = new long[slots];
        endNs = new long[slots];
    }

    @Override
    public void launched(Ball b, long nowNs, BallLaunch from) {
        int i = b.id;
        count[i] = from.sampleLast(SAMPLE_S, xyz[i], MAX_POINTS);
        launchNs[i] = nowNs;
        endNs[i] = nowNs + (long) (from.lastFlightS() * 1e9);
        lastSlot = i;
        launches++;
    }

    /** True when slot {@code i} has a track covering {@code tNs}. */
    public boolean covers(int i, long tNs) {
        return count[i] > 0 && tNs >= launchNs[i] && tNs <= endNs[i];
    }

    /** Slot {@code i}'s position at {@code tNs} (frame F, m), linear between samples, into {@code out}. */
    public void at(int i, long tNs, double[] out) {
        int n = count[i];
        double u = (tNs - launchNs[i]) * 1e-9 / SAMPLE_S;
        int k = (int) Math.floor(u);
        double[] p = xyz[i];
        if (n == 0) {
            out[0] = out[1] = out[2] = 0.0;
            return;
        }
        if (k < 0) {
            k = 0;
            u = 0.0;
        }
        if (k >= n - 1) {
            out[0] = p[3 * (n - 1)];
            out[1] = p[3 * (n - 1) + 1];
            out[2] = p[3 * (n - 1) + 2];
            return;
        }
        double f = u - k;
        for (int a = 0; a < 3; a++) {
            out[a] = p[3 * k + a] + f * (p[3 * (k + 1) + a] - p[3 * k + a]);
        }
    }

    /** The latest launch's slot, or -1. */
    public int lastSlot() {
        return lastSlot;
    }

    /** Points in slot {@code i}'s track. */
    public int count(int i) {
        return count[i];
    }

    /** Slot {@code i}'s samples (x, y, z, frame F, m; {@link #count} points). */
    public double[] points(int i) {
        return xyz[i];
    }

    /** When slot {@code i}'s flight started and ended (ns). */
    public long launchNs(int i) {
        return launchNs[i];
    }

    public long endNs(int i) {
        return endNs[i];
    }

    /** True while the latest arc should be drawn at {@code tNs} (from launch to {@link #KEEP_S} after its end). */
    public boolean arcShown(long tNs) {
        return lastSlot >= 0 && tNs >= launchNs[lastSlot] && tNs <= endNs[lastSlot] + (long) (KEEP_S * 1e9);
    }
}
