package org.firstinspires.ftc.teamcode.sim.perception;

import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.world.SimAgent;
import org.firstinspires.ftc.teamcode.sim.world.SimArena;

/**
 * A minimal arena for the perception tests (lane D owns the real one): up to 3 agents that stand still or move at a
 * constant velocity inside a box, bouncing off its edges, heading along their motion. No contact physics.
 */
public final class ScriptedArena implements SimArena {
    private final SimAgent[] agents = new SimAgent[3];
    private final double[] box = new double[4 * 3];
    private int n;

    /** Adds an agent at (x, y) moving at (vx, vy) inside x0..x1, y0..y1. */
    public SimAgent add(boolean red, boolean partner, double x, double y, double vx, double vy, double x0, double y0,
                        double x1, double y1) {
        SimAgent a = new SimAgent(n, red, partner, x, y, Math.atan2(vy, vx == 0.0 && vy == 0.0 ? 1.0 : vx));
        a.vxMps = vx;
        a.vyMps = vy;
        if (vx == 0.0 && vy == 0.0) {
            a.headingRad = 0.0;
        }
        box[4 * n] = x0;
        box[4 * n + 1] = y0;
        box[4 * n + 2] = x1;
        box[4 * n + 3] = y1;
        agents[n++] = a;
        return a;
    }

    @Override
    public void step(SimWorld world, double h, long tNs) {
        for (int i = 0; i < n; i++) {
            SimAgent a = agents[i];
            a.xM += a.vxMps * h;
            a.yM += a.vyMps * h;
            if (a.xM < box[4 * i] || a.xM > box[4 * i + 2]) {
                a.vxMps = -a.vxMps;
                a.xM = Math.max(box[4 * i], Math.min(box[4 * i + 2], a.xM));
            }
            if (a.yM < box[4 * i + 1] || a.yM > box[4 * i + 3]) {
                a.vyMps = -a.vyMps;
                a.yM = Math.max(box[4 * i + 1], Math.min(box[4 * i + 3], a.yM));
            }
            if (a.vxMps != 0.0 || a.vyMps != 0.0) {
                a.headingRad = Math.atan2(a.vyMps, a.vxMps);
            }
        }
    }

    @Override
    public int agentCount() {
        return n;
    }

    @Override
    public SimAgent agent(int i) {
        return agents[i];
    }
}
