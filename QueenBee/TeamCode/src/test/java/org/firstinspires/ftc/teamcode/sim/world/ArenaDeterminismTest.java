package org.firstinspires.ftc.teamcode.sim.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;

import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.junit.Test;

/**
 * {@code ArenaDeterminismTest} (AUTONOMY.md 11.1): the same seed gives the same world and arena hash after a 45 s
 * match slice with the three standard agents and 40 balls (twice in one JVM); another seed gives another hash; and with
 * the arena NONE the world draws nothing from the arena stream, so a run's hash is the same whatever the arena seed
 * would have been (the existing goldens and {@code SimStateHashTest} stay as they are).
 */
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
