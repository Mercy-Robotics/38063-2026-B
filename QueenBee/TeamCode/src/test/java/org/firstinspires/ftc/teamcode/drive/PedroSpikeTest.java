package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.sim.DrivePlant;
import org.firstinspires.ftc.teamcode.sim.PedroRig;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.junit.Test;

import java.lang.reflect.Method;

/**
 * The Pedro-on-JVM spike (ARCHITECTURE.md 6.4, M1-PLAN.md 5.1; verdict in {@code docs/m1/PEDRO-SPIKE.md}):
 * <ol>
 * <li>Pedro core 3.0.1's follower runs on the desktop JVM through {@code PedroLocalizerShim} and
 * {@code PedroDrivetrainShim}, with no hardware map, and drives a 1.2 m square on both drive plants.</li>
 * <li>Pedro never asks the shims for a pose write or a reset (the start pose lives in Queen Bee's odometry offset).</li>
 * <li>Pedro's allocation per {@code update(dt)} and per path start, measured with the ThreadMXBean (read by
 * reflection: the Android compile classpath lacks {@code java.lang.management}); the numbers seed LOG's
 * {@code pedro-alloc.json}.</li>
 * </ol>
 */
public class PedroSpikeTest {
    private static final double SIDE_M = 1.2;
    private static final double X0 = 0.9;
    private static final double Y0 = 0.9;

    @Test
    public void followerDrivesASquareOnTheJvmWithTheFullPlant() {
        assertSquare(DrivePlant.Model.FULL);
    }

    @Test
    public void followerDrivesASquareOnTheJvmWithTheSimpleCheckPlant() {
        assertSquare(DrivePlant.Model.SIMPLE);
    }

    private static void assertSquare(DrivePlant.Model model) {
        PedroRig rig = new PedroRig(new SimWorld.Options().seed(3).drive(model).start(X0, Y0, 0.0));
        double[][] corners = {{X0, Y0}, {X0 + SIDE_M, Y0}, {X0 + SIDE_M, Y0 + SIDE_M}, {X0, Y0 + SIDE_M}, {X0, Y0}};
        LegEnd leg = new LegEnd();
        int loops = 0;
        for (int i = 0; i < 4; i++) {
            double[] a = corners[i];
            double[] b = corners[i + 1];
            rig.follower.follow(PedroRig.line(a[0], a[1], 0.0, b[0], b[1], 0.0));
            double t0 = rig.world.nowS();
            leg.start(b[0], b[1], 0.0, t0, 6.0);
            LegEnd.State s;
            do {
                rig.loop();
                loops++;
                s = leg.update(rig.world.chassis.xM, rig.world.chassis.yM, rig.world.chassis.headingRad,
                        rig.world.chassis.vxMps, rig.world.chassis.vyMps, rig.world.chassis.omegaRadPerS,
                        rig.world.nowS());
            } while (s == LegEnd.State.RUNNING);
            assertEquals(model + " leg " + (i + 1) + " state", LegEnd.State.ARRIVED, s);
        }
        double err = Math.hypot(rig.world.chassis.xM - X0, rig.world.chassis.yM - Y0);
        double headingErrDeg = Math.toDegrees(Math.abs(rig.world.chassis.headingRad));
        System.out.println("PEDRO-SQUARE " + model + ": end " + Math.round(err * 10000) / 10.0 + " mm, "
                + Math.round(headingErrDeg * 100) / 100.0 + " deg, " + loops + " loops");
        assertTrue(model + ": square ends " + err * 1000 + " mm from the start", err <= 0.025);
        assertTrue(model + ": square ends " + headingErrDeg + " deg off", headingErrDeg <= 2.0);
        assertEquals("Pedro asked for a pose write", 0, rig.localizer.poseRequests);
        assertEquals("Pedro asked for a localizer reset", 0, rig.localizer.resetRequests);
        assertTrue("loops", loops > 0);
    }

    /** Pedro's allocation per update(dt) while following, and per path start (printed for PEDRO-SPIKE.md). */
    @Test
    public void pedroAllocationIsMeasured() throws Exception {
        Method bytes = allocatedBytesMethod();
        Object bean = threadBean();
        long tid = Thread.currentThread().getId();
        PedroRig rig = new PedroRig(new SimWorld.Options().seed(5).spread(false).start(X0, Y0, 0.0));
        Path warm = PedroRig.line(X0, Y0, 0, X0 + 1.0, Y0, 0);
        for (int r = 0; r < 3; r++) {                       // warm up the JIT and Pedro's lazies
            rig.follower.follow(warm);
            for (int i = 0; i < 50; i++) {
                rig.loop();
            }
        }
        // Per update: only follower.update(dt) is inside the window (the plant and the feed are outside).
        rig.follower.follow(PedroRig.line(X0, Y0, 0, X0 + 1.0, Y0 + 0.5, 0));
        long updateBytes = 0;
        int n = 400;
        for (int i = 0; i < n; i++) {
            rig.feed();
            long b0 = (Long) bytes.invoke(bean, tid);
            rig.follower.update(0.02);
            updateBytes += (Long) bytes.invoke(bean, tid) - b0;
            rig.world.advanceToNs(rig.world.nowNs() + PedroRig.LOOP_NS);
        }
        // Per path start: building the path plus follow(path).
        long startBytes = 0;
        int m = 50;
        for (int i = 0; i < m; i++) {
            long b0 = (Long) bytes.invoke(bean, tid);
            rig.follower.follow(PedroRig.line(X0, Y0, 0, X0 + 0.5 + i * 0.001, Y0, 0));
            startBytes += (Long) bytes.invoke(bean, tid) - b0;
        }
        long perUpdate = updateBytes / n;
        long perStart = startBytes / m;
        System.out.println("PEDRO-ALLOC per update(dt) = " + perUpdate + " bytes; per path start = " + perStart + " bytes");
        assertTrue("Pedro allocates per update (expected: it does, inside its allowance) " + perUpdate, perUpdate > 0);
        assertTrue("per update under 64 KB (a gross regression check only; the ratchet is LOG's pedro-alloc.json) "
                + perUpdate, perUpdate < 64 * 1024);
        assertTrue("per path start under 1 MB " + perStart, perStart < 1024 * 1024);
    }

    private static Object threadBean() throws Exception {
        Class<?> mf = Class.forName("java.lang.management.ManagementFactory");
        return mf.getMethod("getThreadMXBean").invoke(null);
    }

    private static Method allocatedBytesMethod() throws Exception {
        Class<?> c = Class.forName("com.sun.management.ThreadMXBean");
        return c.getMethod("getThreadAllocatedBytes", long.class);
    }
}
