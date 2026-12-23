package org.firstinspires.ftc.teamcode.sim.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;

import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.junit.Test;

/** The same seed gives the same world and arena hash; with no arena, nothing is drawn from the arena stream. */
public class ArenaDeterminismTest {
    static long run(long seed, double untilS) {
        SimWorld w = ArenaFixtures.world(seed);
        ArenaFixtures.balls(w, seed, 32);
        Arena a = ArenaFixtures.standardThree(w);
        ArenaFixtures.runTo(w, untilS);
        return w.stateHash() * 31 + a.hash();
    }

    @Test
    public void sameSeedSameHash() {
        long first = run(21, 45.0);
        long second = run(21, 45.0);
        assertEquals(first, second);
        assertNotEquals("another seed", first, run(22, 45.0));
    }

    @Test
    public void arenaNoneDrawsNothing() {
        SimWorld a = new SimWorld(new SimWorld.Options().seed(31).balls(true));
        SimWorld b = new SimWorld(new SimWorld.Options().seed(31).balls(true));
        assertEquals("the arena seed is split, not drawn from the other streams", a.arenaSeed, b.arenaSeed);
        a.advanceToNs(1_000_000_000L);
        b.advanceToNs(1_000_000_000L);
        assertEquals(a.stateHash(), b.stateHash());
        assertEquals(0, a.arena.agentCount());
    }
}
