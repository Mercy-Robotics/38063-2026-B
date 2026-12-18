package org.firstinspires.ftc.teamcode.sim.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.SplittableRandom;

import org.junit.Test;

/**
 * {@code ContactSolverTest} (AUTONOMY.md 11.1): the 2D solver on its own. Head-on and glancing box collisions keep
 * momentum and never gain energy; a box driven into a wall stops at the wall with the overlap held under a few mm and
 * no energy pumped in; a box meets a static HIVE leg and a static pipe; a crowd of boxes bouncing in the field for 10 s
 * with full restitution and no friction never gains energy, never tunnels, and stays finite.
 */
public class ContactSolverTest {
    static final double H = 0.002;
    static final double S = 3.6576;
    static final double HALF = 0.2286;
    static final double M = 15.0;
    static final double I = M * (2 * HALF) * (2 * HALF) / 6.0;

    /** One free-body step: integrate, then resolve. */
    static void step(ContactSolver s, double h) {
        for (int i = 0; i < s.n; i++) {
            if (s.invM[i] > 0.0) {
                s.x[i] += s.vx[i] * h;
                s.y[i] += s.vy[i] * h;
                s.th[i] += s.w[i] * h;
            }
        }
        s.detect();
        s.solveVelocities();
        s.solvePositions();
    }

    static double px(ContactSolver s) {
        double p = 0.0;
        for (int i = 0; i < s.n; i++) {
            if (s.invM[i] > 0.0) {
                p += s.vx[i] / s.invM[i];
            }
        }
        return p;
    }

    static double py(ContactSolver s) {
        double p = 0.0;
        for (int i = 0; i < s.n; i++) {
            if (s.invM[i] > 0.0) {
                p += s.vy[i] / s.invM[i];
            }
        }
        return p;
    }

    @Test
    public void headOnKeepsMomentumAndLosesEnergy() {
        ContactSolver s = new ContactSolver(S);
        int a = s.addBox(1.0, 1.8, 0.0, HALF, HALF, M, I);
        int b = s.addBox(2.0, 1.8, 0.0, HALF, HALF, M, I);
        s.vx[a] = 1.5;
        s.vx[b] = -0.5;
        double p0 = px(s);
        double e0 = s.kineticEnergy();
        double maxE = e0;
        boolean met = false;
        for (int k = 0; k < 500; k++) {
            step(s, H);
            met |= s.reportCount > 0;
            maxE = Math.max(maxE, s.kineticEnergy());
        }
        assertTrue("they met", met);
        assertEquals("momentum along x", p0, px(s), 1e-9);
        assertEquals("no y momentum", 0.0, py(s), 1e-9);
        assertTrue("energy never grows: " + maxE + " vs " + e0, maxE <= e0 * (1.0 + 1e-9));
        assertTrue("an inelastic bounce: they separate slowly", s.vx[b] > s.vx[a] - 1e-9);
        assertTrue("e = 0.1: separation speed about a tenth of the approach",
                s.vx[b] - s.vx[a] <= 0.1 * 2.0 + 1e-6);
        assertTrue("no overlap left", gap(s, a, b) > -0.002);
        assertEquals("no spin from a centered hit", 0.0, s.w[a], 1e-6);
    }

    @Test
    public void glancingHitSpinsAndNeverGainsEnergy() {
        ContactSolver s = new ContactSolver(S);
        int a = s.addBox(1.0, 1.6, 0.0, HALF, HALF, M, I);
        int b = s.addBox(2.0, 1.95, 0.3, HALF, HALF, M, I);
        s.vx[a] = 2.0;
        double p0x = px(s);
        double p0y = py(s);
        double e0 = s.kineticEnergy();
        double maxE = e0;
        int contacts = 0;
        for (int k = 0; k < 600; k++) {
            step(s, H);
            contacts += s.reportCount;
            maxE = Math.max(maxE, s.kineticEnergy());
        }
        assertTrue("they touched", contacts > 0);
        assertEquals(p0x, px(s), 1e-9);
        assertEquals(p0y, py(s), 1e-9);
        assertTrue("energy never grows", maxE <= e0 * (1.0 + 1e-9));
        assertTrue("the off-center hit turns them", Math.abs(s.w[a]) + Math.abs(s.w[b]) > 0.05);
        assertTrue("the struck box moves", Math.hypot(s.vx[b], s.vy[b]) > 0.2);
    }

    @Test
    public void aBoxDrivenIntoTheWallStopsThereWithoutPumpingEnergy() {
        ContactSolver s = new ContactSolver(S);
        int a = s.addBox(0.6, 1.8, 0.2, HALF, HALF, M, I);
        double force = 0.9 * M * 9.80665;     // traction-limited push toward the red wall (x = 0)
        double maxDepth = 0.0;
        double eAtWall = -1.0;
        double maxLater = 0.0;
        for (int k = 0; k < 1500; k++) {
            s.vx[a] -= force / M * H;
            step(s, H);
            maxDepth = Math.max(maxDepth, s.maxDepth());
            if (k == 750) {
                eAtWall = s.kineticEnergy();
            }
            if (k > 750) {
                maxLater = Math.max(maxLater, s.kineticEnergy());
            }
        }
        assertTrue("held at the wall: overlap " + maxDepth, maxDepth < 0.003);
        double minX = Double.POSITIVE_INFINITY;
        for (int c = 0; c < 4; c++) {
            double lx = (c & 1) == 0 ? -HALF : HALF;
            double ly = (c & 2) == 0 ? -HALF : HALF;
            minX = Math.min(minX, s.x[a] + Math.cos(s.th[a]) * lx - Math.sin(s.th[a]) * ly);
        }
        assertTrue("no corner through the wall: " + minX, minX > -0.003);
        assertTrue("square on the wall (the push turned it flat)", Math.abs(Math.sin(2 * s.th[a])) < 0.05);
        assertTrue("energy at rest on the wall does not grow: " + eAtWall + " then " + maxLater,
                maxLater <= Math.max(eAtWall * 1.5, 0.05));
        assertTrue("barely moving", Math.abs(s.vx[a]) < 0.05);
    }

    @Test
    public void staticLegAndPipeStopABox() {
        ContactSolver s = new ContactSolver(S);
        s.addBox(1.5, 1.8, 0.0, 0.0254, 0.0254, 0.0, 0.0);     // a HIVE leg
        s.addCircle(1.5, 0.8, 0.0508, 0.0);                      // a FLOWER pipe
        int a = s.addBox(0.8, 1.8, 0.0, HALF, HALF, M, I);
        int b = s.addBox(0.8, 0.8, 0.0, HALF, HALF, M, I);
        s.vx[a] = 1.0;
        s.vx[b] = 1.0;
        for (int k = 0; k < 1000; k++) {
            step(s, H);
        }
        assertTrue("stopped by the leg: x " + s.x[a], s.x[a] < 1.5 - HALF + 0.003);
        assertTrue("stopped by the pipe: x " + s.x[b], s.x[b] < 1.5 - 0.0508 - HALF + 0.003);
        assertEquals("statics never move", 1.5, s.x[0], 0.0);
        assertEquals(1.5, s.x[1], 0.0);
    }

    @Test
    public void aCrowdWithFullRestitutionNeverGainsEnergyOrTunnels() {
        ContactSolver s = new ContactSolver(S);
        s.restitution = 1.0;
        s.friction = 0.0;
        s.wallFriction = 0.0;
        s.restitutionThresholdMps = 0.0;
        SplittableRandom rng = new SplittableRandom(7);
        for (int i = 0; i < 5; i++) {
            int b = s.addBox(0.5 + 0.65 * i, 0.6 + 0.5 * (i % 3), rng.nextDouble() * 3, HALF, HALF, M, I);
            s.vx[b] = (rng.nextDouble() - 0.5) * 3.0;
            s.vy[b] = (rng.nextDouble() - 0.5) * 3.0;
            s.w[b] = (rng.nextDouble() - 0.5) * 2.0;
        }
        double e0 = s.kineticEnergy();
        double maxE = e0;
        double maxDepth = 0.0;
        for (int k = 0; k < 5000; k++) {
            step(s, H);
            maxE = Math.max(maxE, s.kineticEnergy());
            for (int i = 0; i < s.n; i++) {
                assertTrue(Double.isFinite(s.x[i]) && Double.isFinite(s.vx[i]) && Double.isFinite(s.w[i]));
                assertTrue("inside the field", s.x[i] > 0.0 && s.x[i] < S && s.y[i] > 0.0 && s.y[i] < S);
            }
            for (int c = 0; c < s.reportCount; c++) {
                maxDepth = Math.max(maxDepth, s.reportDepth[c]);
            }
        }
        assertTrue("energy never grows: " + maxE + " vs " + e0, maxE <= e0 * 1.001);
        assertTrue("no tunneling: deepest overlap " + maxDepth, maxDepth < 0.03);
        assertEquals("the contact table never overflowed", 0, s.overflow);
    }

    /** The gap between two axis-aligned boxes along x (negative = overlap). */
    static double gap(ContactSolver s, int a, int b) {
        return Math.abs(s.x[b] - s.x[a]) - s.hx[a] - s.hx[b];
    }
}
