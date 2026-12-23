package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.sim.SimWorld;

/**
 * The sim's other robots and contact physics. {@code SimWorld.advanceToNs} steps it after the plants and the ball world on
 * every physics step. {@link #NONE}, the default, does nothing.
 */
public interface SimArena {
    /** One physics step of {@code h} seconds ending at sim time {@code tNs}. */
    void step(SimWorld world, double h, long tNs);

    int agentCount();

    SimAgent agent(int i);

    SimArena NONE = new SimArena() {
        @Override
        public void step(SimWorld world, double h, long tNs) {
        }

        @Override
        public int agentCount() {
            return 0;
        }

        @Override
        public SimAgent agent(int i) {
            throw new IndexOutOfBoundsException("no agents");
        }
    };
}
