package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.sim.SimWorld;

/** How a sim agent drives. Any randomness must come from the arena's seeded stream. */
public interface AgentPolicy {
    /** Writes the commanded (vx m/s, vy m/s, omega rad/s) into {@code out[0..2]} for match time {@code tS}. */
    void command(SimAgent self, SimWorld world, double tS, double[] out);

    AgentPolicy STATIONARY = (self, world, tS, out) -> Steer.hold(out);
}
