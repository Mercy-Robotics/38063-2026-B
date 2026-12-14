package org.firstinspires.ftc.teamcode.telemetry;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;

import org.firstinspires.ftc.teamcode.config.Topics;
import org.firstinspires.ftc.teamcode.core.CountingKineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopTimer;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.junit.Test;

/**
 * M1-PLAN.md 3.6: the publisher rotates one IO inputs group per loop through every group, sends the loop group every
 * loop, and never calls {@code Kinetic.loop()}. Replaces the retired SnapshotPublisherTest.
 */
public class PublisherTest {
    @Test
    public void rotatesThroughEveryGroupAndSendsTheLoopGroupEachLoop() {
        CountingKineticPort k = new CountingKineticPort();
        Publisher p = new Publisher(k);
        Inputs in = new Inputs();
        LoopContext ctx = new LoopContext();
        LoopTimer timer = new LoopTimer(new TestClock());
        TxCounter tx = new TxCounter();
        for (int loop = 0; loop < Inputs.GROUPS * 2; loop++) {
            p.publish(in, ctx, timer, tx);
        }
        assertEquals(Inputs.GROUPS * 4, k.inputGroups.size());
        for (int loop = 0; loop < Inputs.GROUPS * 2; loop++) {
            int g = loop % Inputs.GROUPS;
            assertEquals(Topics.inputsGroup(g), k.inputGroups.get(loop * 2));
            assertSame(in.group(g), k.inputObjects.get(loop * 2));
            assertEquals(Topics.LOOP, k.inputGroups.get(loop * 2 + 1));
        }
        assertEquals("the publisher never ends Kinetic's loop", 0, k.loops);
    }

    @Test
    public void groupNamesAreDistinctAndUnderInputs() {
        java.util.Set<String> seen = new java.util.TreeSet<>();
        for (int g = 0; g < Topics.INPUTS_GROUPS; g++) {
            String n = Topics.inputsGroup(g);
            assertEquals(true, n.startsWith("Inputs/"));
            assertEquals(true, seen.add(n));
        }
        assertEquals(Inputs.GROUPS, Topics.INPUTS_GROUPS);
    }

    @Test
    public void loopStatsCopyTheTimerAndCounter() {
        CountingKineticPort k = new CountingKineticPort();
        Publisher p = new Publisher(k);
        LoopContext ctx = new LoopContext();
        ctx.loopIndex = 41;
        ctx.dtS = 0.018;
        LoopTimer timer = new LoopTimer(new TestClock());
        timer.addPeriod(45_000_000L);
        TxCounter tx = new TxCounter();
        tx.beginLoop();
        tx.add(TxKind.BULK);
        tx.add(TxKind.WRITE);
        p.publish(new Inputs(), ctx, timer, tx);
        LoopStats s = p.loopStats();
        assertEquals(41, s.loopIndex);
        assertEquals(18.0, s.dtMs, 1e-9);
        assertEquals(45.0, s.periodMs, 1e-9);
        assertEquals(1, s.hardOverruns);
        assertEquals(2, s.txTotal);
        p.reset();
        assertEquals(0, p.nextGroup());
    }
}
