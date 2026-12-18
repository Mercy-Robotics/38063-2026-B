package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.sim.SimWorld;

/**
 * The sim's contact and agent layer (AUTONOMY.md 11; lane D): other robots and their policies, robot-to-robot,
 * robot-to-wall, robot-to-HIVE, and robot-to-ball contact, and ball rolling. {@code SimWorld.advanceToNs} calls
 * {@link #step} after the plants and the ball world on every physics step. {@link #NONE} (the default) does nothing, so
 * every existing run is unchanged. Contract file: only the integrator changes it.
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
