package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.AScopeContract;
import org.firstinspires.ftc.teamcode.logging.AScopeFrame;
import org.firstinspires.ftc.teamcode.logging.AScopeView;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.firstinspires.ftc.teamcode.logging.WpiStruct;
import org.firstinspires.ftc.teamcode.logging.WpilogWriter;
import org.firstinspires.ftc.teamcode.nav.PathResult;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Assume;
import org.junit.Test;

import java.util.List;
import java.util.Map;

/**
 * The hub writer's autonomy entries (AUTONOMY.md 14; {@link AScopeView.Autonomy}): with no source set a view writes
 * exactly what it wrote before; each entry is started in the frame where its source first appears (the Pose3d schemas
 * with the first Pose3d entry); one group per frame in turn; the tracks, the ball map by world kind, the sampled path,
 * and the component poses decode to what the sources hold through the frame transform; a frame stays within
 * {@link AScopeView#worstFrameBytes()}; a dropped frame starts its entries again; and a steady frame allocates nothing.
 */
public class AutonomyViewTest {
    static final int BIG = 1 << 16;

    /** A full world table: 3 tracks, 48 balls over the four kinds. */
    static WorldTable fullWorld() {
        WorldTable t = new WorldTable();
        t.robotCount = WorldView.MAX_ROBOTS;
        for (int i = 0; i < t.robotCount; i++) {
            t.robotX[i] = 0.6 + 0.9 * i;
            t.robotY[i] = 2.9;
            t.robotVx[i] = i == 0 ? 0.0 : 0.5;
            t.robotVy[i] = 0.0;
            t.robotKind[i] = i == 0 ? TrackKind.PARTNER : TrackKind.OPPONENT;
        }
        t.ballCount = WorldView.MAX_BALLS;
        for (int i = 0; i < t.ballCount; i++) {
            t.ballX[i] = 0.3 + 0.06 * i;
            t.ballY[i] = 0.5 + 0.01 * i;
            t.ballKind[i] = BallKind.of(i % 4);
        }
        return t;
    }

    /** A two-segment path. */
    static PathResult twoSegments() {
        PathResult p = new PathResult();
        p.valid = true;
        p.seq = 1;
        p.segmentCount = 2;
        double[] xs = {0.5, 0.8, 1.1, 1.4, 1.7, 2.0, 2.3};
        double[] ys = {0.4, 0.4, 0.6, 0.9, 1.2, 1.4, 1.4};
        System.arraycopy(xs, 0, p.pointX, 0, xs.length);
        System.arraycopy(ys, 0, p.pointY, 0, ys.length);
        return p;
    }

    static MatchInputs teleop() {
        MatchInputs m = new MatchInputs();
        m.phase = MatchInputs.Phase.RUNNING;
        m.opModeKind = MatchInputs.Kind.TELEOP;
        return m;
    }

    /** One frame into a fresh-cleared writer; returns its bytes. */
    static byte[] frame(AScopeView v, WpilogWriter w, long us) {
        w.clear();
        v.match(teleop(), us);
        v.write(w, us, true, 1.0, 2.0, 0.3, false, 0, 0, 0);
        return w.toBytes();
    }

    /** A log of {@code n} frames 20 ms apart, with the view's header, read back independently. */
    static IndependentWpilog log(AScopeView v, int n) {
        WpilogWriter all = WpilogWriter.growable();
        all.header("{}");
        WpiStruct.writeSchemas(all, LogSchema.FIRST_VIEW_ID, WpiStruct.POSE2D_AND_TRANSLATION3D_SCHEMAS);
        all.start(LogSchema.ID_ASCOPE_ROBOT, AScopeContract.ROBOT, WpiStruct.POSE2D, AScopeContract.META_ROBOT, 0);
        all.start(LogSchema.ID_ASCOPE_PREDICTED, AScopeContract.PREDICTED_ARC, WpiStruct.TRANSLATION3D_ARRAY,
                AScopeContract.META_SHOT, 0);
        all.start(LogSchema.ID_ASCOPE_PHASE, AScopeContract.PHASE, WpilogWriter.TYPE_STRING, AScopeContract.META_PHASE,
                0);
        all.start(LogSchema.ID_DS_ENABLED, AScopeContract.DS_ENABLED, WpilogWriter.TYPE_BOOLEAN, "", 0);
        all.start(LogSchema.ID_DS_AUTONOMOUS, AScopeContract.DS_AUTONOMOUS, WpilogWriter.TYPE_BOOLEAN, "", 0);
        for (int k = 0; k < n; k++) {
            long us = 20_000L * (k + 1);
            v.match(teleop(), us);
            v.write(all, us, true, 1.0, 2.0, 0.3, false, 0, 0, 0);
        }
        return new IndependentWpilog(all.toBytes());
    }

    @Test
    public void thePathSourceMatchesThePathResult() {
        assertEquals(PathResult.MAX_SEGMENTS, AScopeView.PathSource.MAX_SEGMENTS);
        assertEquals(PathResult.MAX_POINTS, 3 * AScopeView.PathSource.MAX_SEGMENTS + 1);
    }

    @Test
    public void noSourceWritesTheOlderFrame() {
        AScopeView plain = new AScopeView(false);
        AScopeView unset = new AScopeView(false);
        unset.joints(0.1, 0.9, 0.05, 0.1, 0.0); // joints alone (no rig) write nothing
        WpilogWriter a = new WpilogWriter(BIG, false);
        WpilogWriter b = new WpilogWriter(BIG, false);
        for (int k = 1; k <= 30; k++) {
            assertArrayEquals("frame " + k, frame(plain, a, 20_000L * k), frame(unset, b, 20_000L * k));
        }
        assertEquals(0, unset.autonomy().starts);
        assertEquals(0, unset.autonomy().writes);
    }

    @Test
    public void entriesStartLateAndDecodeToTheSources() {
        AScopeView v = new AScopeView(false);
        WorldTable world = fullWorld();
        PathResult path = twoSegments();
        AScopeView.Rig rig = AScopeView.Rig.standard();
        v.setWorld(world);
        v.setPath(new PathResultSource(path));
        v.setRig(rig);
        v.joints(0.7, 1.0, 0.08, 0.15, 0.02);
        IndependentWpilog log = log(v, 40);
        AScopeFrame fr = AScopeFrame.manual();

        IndependentWpilog.Entry tracks = log.entry(AScopeContract.TRACK_ROBOTS);
        assertNotNull(tracks);
        assertEquals(WpiStruct.POSE3D_ARRAY, tracks.type);
        assertEquals(AScopeContract.META_TRACK_ROBOTS, tracks.metadata);
        for (String name : WpiStruct.NAMES) {
            assertNotNull("schema " + name, log.schemas.get(name));
        }
        List<Map<String, Double>> robots = log.decodeAll(tracks.type, tracks.payloads.get(0));
        assertEquals(WorldView.MAX_ROBOTS, robots.size());
        for (int i = 0; i < robots.size(); i++) {
            assertEquals(fr.x(world.robotX[i], world.robotY[i]), robots.get(i).get("translation.x"), 1e-12);
            assertEquals(fr.y(world.robotX[i], world.robotY[i]), robots.get(i).get("translation.y"), 1e-12);
        }
        // a moving track faces its motion (+x of frame P is +Y of the FTC frame: yaw +90 deg)
        assertEquals(Math.cos(Math.PI / 4), robots.get(1).get("rotation.q.w"), 1e-9);
        assertEquals(Math.sin(Math.PI / 4), robots.get(1).get("rotation.q.z"), 1e-9);

        for (int k = 0; k < 4; k++) {
            IndependentWpilog.Entry e = log.entry(AScopeContract.trackBallName(k));
            assertNotNull(AScopeContract.trackBallName(k), e);
            assertEquals(WpiStruct.TRANSLATION3D_ARRAY, e.type);
            assertEquals(AScopeContract.trackBallMeta(k), e.metadata);
            List<Map<String, Double>> pts = log.decodeAll(e.type, e.payloads.get(0));
            assertEquals("12 balls of each kind", WorldView.MAX_BALLS / 4, pts.size());
            assertEquals(fr.x(world.ballX[k], world.ballY[k]), pts.get(0).get("x"), 1e-12);
        }

        IndependentWpilog.Entry p = log.entry(AScopeContract.PATH_ACTIVE);
        assertNotNull(p);
        List<Map<String, Double>> pts = log.decodeAll(p.type, p.payloads.get(0));
        assertEquals(2 * AScopeView.Autonomy.PATH_SAMPLES_PER_SEGMENT + 1, pts.size());
        assertEquals("starts at the first control point", fr.x(0.5, 0.4), pts.get(0).get("x"), 1e-12);
        assertEquals("ends at the last", fr.y(2.3, 1.4), pts.get(pts.size() - 1).get("y"), 1e-12);
        assertEquals("the second segment starts at its knot", fr.x(1.4, 0.9),
                pts.get(AScopeView.Autonomy.PATH_SAMPLES_PER_SEGMENT).get("x"), 1e-12);
        assertEquals("written once while the path is unchanged", 1, p.payloads.size());

        IndependentWpilog.Entry c = log.entry(AScopeContract.COMPONENTS);
        assertNotNull(c);
        assertEquals(AScopeContract.META_COMPONENTS, c.metadata);
        List<Map<String, Double>> comps = log.decodeAll(c.type, c.payloads.get(0));
        assertEquals(AScopeContract.COMPONENT_COUNT, comps.size());
        Map<String, Double> turret = comps.get(AScopeContract.COMPONENT_TURRET);
        assertEquals("the turret turns by its angle", Math.cos(0.35), turret.get("rotation.q.w"), 1e-9);
        assertEquals(Math.sin(0.35), turret.get("rotation.q.z"), 1e-9);
        assertEquals("and rides the lift", 0.08, turret.get("translation.z"), 1e-12);
        assertEquals(0.08, comps.get(AScopeContract.COMPONENT_LIFT).get("translation.z"), 1e-12);
        assertEquals(0.02, comps.get(AScopeContract.COMPONENT_INTAKE).get("translation.z"), 1e-12);

        // every entry started after time 0 (late), in a frame of its own
        assertTrue(tracks.times.get(0) > 0);
        assertFalse("no other AScope entry", log.byName.containsKey("AScope/Field/Partner"));
        assertNull(log.entry(AScopeContract.OPPONENTS));
    }

    @Test
    public void oneGroupPerFrameWithinTheWorstFrame() {
        AScopeView v = new AScopeView(true);
        v.setWorld(fullWorld());
        v.setPath(new PathResultSource(twoSegments()));
        v.setRig(AScopeView.Rig.standard());
        WpilogWriter w = new WpilogWriter(AScopeView.worstFrameBytes() + 64, false);
        long writes = 0;
        for (int k = 1; k <= 200; k++) {
            v.joints(0.01 * k, 1.0, 0.0, 0.1, 0.0);
            w.clear();
            v.match(teleop(), 20_000L * k);
            long before = v.autonomy().writes + v.autonomy().starts;
            v.write(w, 20_000L * k, true, 1.0, 2.0, 0.3, true, 1.0, 2.0, 0.3);
            long after = v.autonomy().writes + v.autonomy().starts;
            assertTrue("at most one group per frame", after - before <= 1);
            assertFalse("frame " + k + " fits", w.overflowed());
            assertTrue(w.size() <= AScopeView.worstFrameBytes() + 64);
            writes = v.autonomy().writes;
        }
        assertEquals("4 groups started", 4, v.autonomy().starts);
        assertTrue("tracks and balls at 10 Hz, components at 20 Hz on change: " + writes, writes > 100);
        assertTrue(AScopeView.Autonomy.worstBytes(false) >= WorldView.MAX_BALLS * WpiStruct.TRANSLATION3D_BYTES);
    }

    @Test
    public void aDroppedStartFrameStartsAgain() {
        AScopeView v = new AScopeView(false);
        v.setPath(new PathResultSource(twoSegments()));
        WpilogWriter w = new WpilogWriter(BIG, false);
        frame(v, w, 20_000L);
        assertTrue(v.autonomy().started(2));
        v.resend(); // that frame was dropped
        assertFalse(v.autonomy().started(2));
        frame(v, w, 40_000L);
        assertTrue("started again", v.autonomy().started(2));
        frame(v, w, 60_000L);
        long writes = v.autonomy().writes;
        assertEquals(1, writes);
        v.resend(); // a data frame dropped: written again, not started again
        frame(v, w, 80_000L);
        assertTrue(v.autonomy().started(2));
        assertEquals(2, v.autonomy().writes);
    }

    @Test
    public void aSteadyFrameAllocatesNothing() {
        AllocMeter meter = AllocMeter.create();
        Assume.assumeTrue(meter != null);
        final AScopeView v = new AScopeView(true);
        final WorldTable world = fullWorld();
        v.setWorld(world);
        v.setPath(new PathResultSource(twoSegments()));
        v.setRig(AScopeView.Rig.standard());
        final MatchInputs m = teleop();
        final WpilogWriter w = new WpilogWriter(AScopeView.worstFrameBytes() + 64, false);
        final long[] us = {0};
        Runnable loop = () -> {
            for (int k = 0; k < 50; k++) {
                us[0] += 20_000L;
                world.robotX[1] = 1.0 + 1e-4 * k;
                v.joints(1e-3 * k, 1.0, 0.0, 0.1, 0.0);
                v.match(m, us[0]);
                w.clear();
                v.write(w, us[0], true, 1.0, 2.0, 0.3, true, 1.0, 2.0, 0.3);
            }
        };
        for (int i = 0; i < 200; i++) {
            loop.run();
        }
        long[] windows = new long[6];
        assertEquals(0L, meter.steadyState(loop, 6, windows));
    }

    @Test
    public void theRigTurnsAboutItsPivotsAndChildrenRideTheirParents() {
        AScopeView.Rig rig = new AScopeView.Rig()
                .pivot(AScopeContract.COMPONENT_TURRET, -0.1, 0.0, 0.0)
                .pivot(AScopeContract.COMPONENT_HOOD, 0.0, 0.0, 0.4)
                .pivot(AScopeContract.COMPONENT_SHOVEL, 0.2, 0.0, 0.05);
        double[] j = {Math.PI / 2, 0.0, 0.1, 0.0, 0.0};
        double[] out = new double[7];
        rig.pose(AScopeContract.COMPONENT_TURRET, j, out);
        // the turret axis stays put: R p + t = p
        double[] p = apply(out, -0.1, 0.0, 0.0);
        assertEquals(-0.1, p[0], 1e-12);
        assertEquals(0.0, p[1], 1e-12);
        assertEquals("raised by the lift", 0.1, p[2], 1e-12);
        rig.pose(AScopeContract.COMPONENT_HOOD, j, out);
        double[] h = apply(out, 0.0, 0.0, 0.4);
        // the hood pivot (0, 0, 0.4) turns with the turret about (-0.1, 0): to (-0.1, 0.1) and up by the lift
        assertEquals(-0.1, h[0], 1e-12);
        assertEquals(0.1, h[1], 1e-12);
        assertEquals(0.5, h[2], 1e-12);
        j[AScopeContract.COMPONENT_SHOVEL] = 0.3;
        rig.pose(AScopeContract.COMPONENT_SHOVEL, j, out);
        double[] s = apply(out, 0.2, 0.0, 0.05);
        assertEquals("the shovel pivot stays put", 0.2, s[0], 1e-12);
        assertEquals(0.05, s[2], 1e-12);
        assertEquals("the shovel does not ride the lift", 0.0, apply(out, 0.2, 0.0, 0.05)[1], 1e-12);
    }

    /** Applies a pose (t, q) to a point. */
    static double[] apply(double[] pose, double x, double y, double z) {
        double w = pose[3];
        double qx = pose[4];
        double qy = pose[5];
        double qz = pose[6];
        // v' = v + 2w (u x v) + 2 u x (u x v)
        double cx = qy * z - qz * y;
        double cy = qz * x - qx * z;
        double cz = qx * y - qy * x;
        double ccx = qy * cz - qz * cy;
        double ccy = qz * cx - qx * cz;
        double ccz = qx * cy - qy * cx;
        return new double[]{x + 2 * w * cx + 2 * ccx + pose[0], y + 2 * w * cy + 2 * ccy + pose[1],
                z + 2 * w * cz + 2 * ccz + pose[2]};
    }
}
