package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.sim.SimWorld;

/**
 * How a sim agent drives (AUTONOMY.md 11: STATIONARY, DONOR, SCRIPTED, CYCLER, DEFENDER; lane D builds them). Each
 * physics step it writes the agent's commanded field velocity; the arena applies limits and contact. Deterministic:
 * any randomness comes from the arena's seeded stream. Contract file: only the integrator changes it.
 */
public interface AgentPolicy {
    /** Writes the commanded (vx m/s, vy m/s, omega rad/s) into {@code out[0..2]} for match time {@code tS}. */
    void command(SimAgent self, SimWorld world, double tS, double[] out);

    /** Holds still (today's static partner box). */
    AgentPolicy STATIONARY = (self, world, tS, out) -> {
        out[0] = 0.0;
        out[1] = 0.0;
        out[2] = 0.0;
    };
}
