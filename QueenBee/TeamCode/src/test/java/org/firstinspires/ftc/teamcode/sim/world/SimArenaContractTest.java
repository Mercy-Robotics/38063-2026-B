package org.firstinspires.ftc.teamcode.sim.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;

import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.perception.SimWebcamModel;
import org.junit.Test;

/**
 * Lane D placeholder (AUTONOMY.md 17): the sim seams default to nothing and an arena is stepped once per physics step.
 * Lane D replaces it with the contact, rolling, agent-policy, and determinism tests.
 */
public class SimArenaContractTest {
    @Test
    public void defaultsChangeNothing() {
        SimWorld w = new SimWorld(new SimWorld.Options().seed(4).spread(false));
        assertSame(SimArena.NONE, w.arena);
        assertSame(SimWebcamModel.NONE, w.webcamModel);
        assertEquals(0, w.arena.agentCount());
    }

    @Test
    public void anArenaIsSteppedEveryPhysicsStep() {
        SimWorld w = new SimWorld(new SimWorld.Options().seed(4).spread(false));
        int[] steps = new int[1];
        SimAgent a = new SimAgent(0, true, true, 1.0, 1.0, 0.0);
        w.arena = new SimArena() {
            @Override
            public void step(SimWorld world, double h, long tNs) {
                steps[0]++;
            }

            @Override
            public int agentCount() {
                return 1;
            }

            @Override
            public SimAgent agent(int i) {
                return a;
            }
        };
        w.advanceToNs(20_000_000L);
        assertEquals(w.steps(), steps[0]);
        assertSame(AgentPolicy.STATIONARY, w.arena.agent(0).policy);
    }
}
