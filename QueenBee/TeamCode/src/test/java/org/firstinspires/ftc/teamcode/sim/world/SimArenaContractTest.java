package org.firstinspires.ftc.teamcode.sim.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.sim.FieldBlockers;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.perception.SimWebcamModel;
import org.junit.Test;

/**
 * {@code SimArenaContractTest} (AUTONOMY.md 11.1 and 17): the seams default to nothing; an {@link Arena} is stepped
 * once per physics step; its agents register as moving robot boxes in the field blockers (so they block the wall
 * cones and the camera) and replace a scenario's static partner box; an arena with nothing touching leaves our
 * chassis and the world state bit for bit as with no arena.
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
        Arena a = Arena.attach(w);
        SimAgent s = a.add(true, true, 1.0, 1.8, 0.0, AgentPolicy.STATIONARY);
        w.advanceToNs(20_000_000L);
        assertEquals(w.steps(), a.steps);
        assertSame(AgentPolicy.STATIONARY, w.arena.agent(0).policy);
        assertSame(s, w.arena.agent(0));
        assertSame(a, Arena.of(w));
    }

    @Test
    public void agentsAreMovingRobotBoxesAndReplaceTheStaticPartner() {
        SimWorld w = new SimWorld(new SimWorld.Options().seed(4).spread(false));
        w.partnerRobot(2.0, 3.0, 0.0);
        FieldBlockers fb = FieldBlockers.of(w);
        assertTrue("the static partner box is on", fb.boxIsOn(0));
        Arena a = Arena.attach(w);
        assertFalse("the arena turned the static box off", fb.boxIsOn(0));
        SimAgent p = a.replacePartner(Scripted.of(new double[][]{{0.0, 2.0, 3.0, 0.0}, {1.0, 2.5, 3.0, 0.0}}));
        assertNotNull(p);
        assertTrue(p.partner);
        int box = fb.boxCount() - 1;
        assertEquals(FieldBlockers.Kind.ROBOT, fb.boxKind(box));
        w.advanceToNs(1_500_000_000L);
        double[] c = new double[2];
        fb.boxCenter(box, c);
        assertEquals("the box follows the agent", p.xM, c[0], 1e-12);
        assertEquals(2.5, p.xM, 0.03);
        // a ray along y = 3.0 from x = 3.5 toward -x stops at the agent's face
        double d = fb.hit(3.5, 3.0, 0.2, -1.0, 0.0, 0.0, 5.0);
        assertEquals(FieldBlockers.Kind.ROBOT, fb.lastKind);
        assertEquals(3.5 - (p.xM + p.halfSideM), d, 0.01);
    }

    @Test
    public void anArenaWithNothingTouchingChangesNothing() {
        long none = idle(null);
        long empty = idle(Boolean.TRUE);
        assertEquals("an attached arena with no contact leaves the world bit for bit", none, empty);
        assertNotEquals(0L, none);
    }

    private static long idle(Boolean arena) {
        SimWorld w = new SimWorld(new SimWorld.Options().seed(9).start(1.5, 0.9, 0.3));
        if (arena != null) {
            Arena.attach(w);
        }
        w.advanceToNs(500_000_000L);
        return w.stateHash();
    }
}
