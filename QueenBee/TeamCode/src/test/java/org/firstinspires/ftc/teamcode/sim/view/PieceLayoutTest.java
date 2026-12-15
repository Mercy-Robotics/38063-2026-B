package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimChassis;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.FlowerDrain;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;
import org.firstinspires.ftc.teamcode.sim.ball.RobotTruth;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;
import org.junit.Test;

import java.util.HashSet;
import java.util.Set;

/**
 * {@code PieceLayoutTest} and the flight part of {@code FlightTrackTest} (SIM-3D-DESIGN 10.2, 10.3): a launched ball is
 * drawn on its true path, which ends at the ball world's landing point and re-flies the same way every time without
 * changing the world (same hash with the watcher on or off); its view id holds from the path through the flight; the
 * starting CELL NECTAR and the FLOWER POLLEN are synthesized from counts with unique ids; CELL balls ride the HIVE's
 * tip; a floor ball's roll advances with its travel.
 */
public class PieceLayoutTest {
    private static final long STEP_NS = 2_000_000L;
    private static final double H = STEP_NS * 1e-9;

    private static BallWorld world(RobotTruth.Simple r) {
        return new BallWorld(42L, r, SimWorld.hivesForTest(true, true), Alliance.RED, ShotTruthWorld.Kind.NOMINAL,
                false);
    }

    private static void run(BallWorld w, double seconds) {
        long t = w.nowNs();
        int n = (int) Math.round(seconds / H);
        for (int i = 0; i < n; i++) {
            t += STEP_NS;
            w.step(H, t);
        }
    }

    /** Preloads one POLLEN and opens the gate until it is launched; returns the ball. */
    private static Ball launchOne(BallWorld w, RobotTruth.Simple r) {
        Ball b = w.preload(Ball.POLLEN, Alliance.RED);
        r.indexerMps = 0.5;
        r.wheelMain = 300.0;
        run(w, 0.5);
        r.gate = 1.0;
        for (int i = 0; i < 1000 && w.launcher().launches == 0; i++) {
            run(w, H);
        }
        r.gate = 0.0;
        assertEquals(1, w.launcher().launches);
        return b;
    }

    private static SimChassis chassisAt(RobotTruth.Simple r) {
        SimChassis c = new SimChassis();
        c.place(r.x, r.y, r.heading);
        return c;
    }

    @Test
    public void aFlightIsDrawnOnItsTruePathToItsLanding() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = world(r);
        FlightTrack tracks = new FlightTrack(BallWorld.CAPACITY);
        w.launcher().watcher = tracks;
        PieceLayout layout = new PieceLayout(HiveView.manual());
        SimChassis c = chassisAt(r);
        Ball b = w.preload(Ball.POLLEN, Alliance.RED);
        layout.layout(w, w.hives(), c, tracks, w.nowNs());
        int pathId = layout.slotId(b.id);
        assertTrue(pathId > 0);
        assertEquals(PieceLayout.PATH, stateOf(layout, PieceLayout.POLLEN, pathId));
        r.indexerMps = 0.5;
        r.wheelMain = 300.0;
        run(w, 0.5);
        r.gate = 1.0;
        for (int i = 0; i < 1000 && w.launcher().launches == 0; i++) {
            run(w, H);
        }
        r.gate = 0.0;
        assertEquals(1, tracks.launches);
        assertEquals(b.id, tracks.lastSlot());
        assertEquals(Ball.Where.FLIGHT, b.where);
        assertEquals(b.landNs, tracks.endNs(b.id));
        int n = tracks.count(b.id);
        assertTrue("points " + n, n > 10);
        double[] p = tracks.points(b.id);
        assertTrue("released above the robot", p[2] > 0.1);
        if (!b.landsInCell) {
            // the ball world keeps the end of the flight, held inside the walls, as the landing point
            double rb = b.radius();
            double size = FieldConfig.FIELD_SIZE_M;
            assertEquals("ends at the landing point x", b.x, Math.max(rb, Math.min(size - rb, p[3 * (n - 1)])), 1e-9);
            assertEquals("ends at the landing point y", b.y, Math.max(rb, Math.min(size - rb, p[3 * (n - 1) + 1])),
                    1e-9);
        }
        // re-flying gives the same path
        double[] again = new double[3 * FlightTrack.MAX_POINTS];
        assertEquals(n, w.launcher().sampleLast(FlightTrack.SAMPLE_S, again, FlightTrack.MAX_POINTS));
        for (int i = 0; i < 3 * n; i++) {
            assertEquals(p[i], again[i], 0.0);
        }
        // mid-flight the ball is drawn on the path, above the floor, with the same id
        long mid = (tracks.launchNs(b.id) + tracks.endNs(b.id)) / 2;
        run(w, (mid - w.nowNs()) * 1e-9);
        layout.layout(w, w.hives(), c, tracks, w.nowNs());
        int j = indexOf(layout, PieceLayout.POLLEN, pathId);
        assertTrue("same view id in flight", j >= 0);
        assertEquals(PieceLayout.FLIGHT, layout.state[PieceLayout.POLLEN][j]);
        double[] at = new double[3];
        tracks.at(b.id, w.nowNs(), at);
        assertArrayEquals(at, new double[]{layout.pos[0][3 * j], layout.pos[0][3 * j + 1], layout.pos[0][3 * j + 2]},
                0.0);
        assertTrue(at[2] > b.radius());
    }

    @Test
    public void theWatcherChangesNothing() {
        RobotTruth.Simple r1 = new RobotTruth.Simple();
        BallWorld w1 = world(r1);
        RobotTruth.Simple r2 = new RobotTruth.Simple();
        BallWorld w2 = world(r2);
        w2.launcher().watcher = new FlightTrack(BallWorld.CAPACITY);
        launchOne(w1, r1);
        launchOne(w2, r2);
        run(w1, 3.0);
        run(w2, 3.0);
        assertEquals(w1.hash(), w2.hash());
        assertEquals(r1.wheelMain, r2.wheelMain, 0.0);
    }

    @Test
    public void countsAreSynthesizedWithUniqueIds() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = world(r);
        PieceLayout layout = new PieceLayout(HiveView.manual());
        w.spawn(Ball.POLLEN, Alliance.RED, 0.5, 0.5);
        layout.layout(w, w.hives(), chassisAt(r), null, w.nowNs());
        assertEquals("3 starting NECTAR per HIVE", 3, layout.n[PieceLayout.NECTAR_RED]);
        assertEquals(3, layout.n[PieceLayout.NECTAR_BLUE]);
        assertEquals(1 + FlowerDrain.FLOWERS * FlowerDrain.START_POLLEN, layout.n[PieceLayout.POLLEN]);
        Set<Integer> ids = new HashSet<>();
        for (int k = 0; k < PieceLayout.KINDS; k++) {
            for (int j = 0; j < layout.n[k]; j++) {
                assertTrue("unique id", ids.add(layout.ids[k][j]));
            }
        }
        // the red HIVE starts AUD UP: its NECTAR rests in the audience CELL, above the pivot
        for (int j = 0; j < 3; j++) {
            assertEquals(PieceLayout.CELL, layout.state[PieceLayout.NECTAR_RED][j]);
            assertTrue(layout.pos[PieceLayout.NECTAR_RED][3 * j + 1] < FieldConfig.FIELD_SIZE_M / 2.0);
            assertTrue(layout.pos[PieceLayout.NECTAR_RED][3 * j + 2] > FieldConfig.HIVE_PIVOT_Z_M);
        }
        // ids hold from frame to frame
        int first = layout.ids[PieceLayout.NECTAR_RED][0];
        layout.layout(w, w.hives(), chassisAt(r), null, w.nowNs());
        assertEquals(first, layout.ids[PieceLayout.NECTAR_RED][0]);
    }

    @Test
    public void atTheMatchStartTheBlueCellBallsAreTheHalfTurnOfTheRed() {
        // the manual start: red AUD UP, blue REAR UP; the blue HIVE's NECTAR is the half-turn image of the red one's
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = new BallWorld(42L, r, SimWorld.hivesForTest(true, false), Alliance.RED,
                ShotTruthWorld.Kind.NOMINAL, false);
        PieceLayout layout = new PieceLayout(HiveView.manual());
        layout.layout(w, w.hives(), chassisAt(r), null, w.nowNs());
        assertEquals(3, layout.n[PieceLayout.NECTAR_RED]);
        assertEquals(3, layout.n[PieceLayout.NECTAR_BLUE]);
        double c = FieldConfig.FIELD_SIZE_M / 2.0;
        double[] red = layout.pos[PieceLayout.NECTAR_RED];
        double[] blue = layout.pos[PieceLayout.NECTAR_BLUE];
        for (int j = 0; j < 3; j++) {
            assertEquals(PieceLayout.CELL, layout.state[PieceLayout.NECTAR_BLUE][j]);
            assertEquals(c - red[3 * j], blue[3 * j] - c, 1e-9);
            assertEquals(c - red[3 * j + 1], blue[3 * j + 1] - c, 1e-9);
            assertEquals(red[3 * j + 2], blue[3 * j + 2], 1e-9);
        }
    }

    @Test
    public void cellBallsRideTheTipAndFloorBallsRoll() {
        SimWorld world = new SimWorld(new SimWorld.Options().seed(9L).balls(true));
        BallWorld w = world.balls();
        assertNotNull(w);
        Hives hives = world.hives();
        PieceLayout layout = new PieceLayout(HiveView.manual());
        Ball floor = w.spawn(Ball.POLLEN, Alliance.RED, 2.8, 0.6);
        floor.vx = 0.5;
        layout.layout(w, hives, world.chassis, null, world.nowNs());
        double z0 = layout.pos[PieceLayout.NECTAR_RED][2];
        world.forceTip(Hives.RED, world.nowNs() + 100_000_000L);
        world.advanceToNs(world.nowNs() + 400_000_000L); // mid-swing
        layout.layout(w, hives, world.chassis, null, world.nowNs());
        double s = hives.tipStateAt(Hives.RED, world.nowNs());
        assertTrue("mid-swing " + s, s < 0.9 && s > -0.9);
        assertTrue("the raised CELL comes down", layout.pos[PieceLayout.NECTAR_RED][2] < z0 - 0.02);
        assertTrue("the floor ball rolled", Math.abs(layout.rollW(floor.id)) < 1.0 - 1e-6);
        // a floor ball sits at its radius
        int j = indexOf(layout, PieceLayout.POLLEN, layout.slotId(floor.id));
        assertEquals(floor.radius(), layout.pos[PieceLayout.POLLEN][3 * j + 2], 0.0);
    }

    private static int indexOf(PieceLayout layout, int kind, int id) {
        for (int j = 0; j < layout.n[kind]; j++) {
            if (layout.ids[kind][j] == id) {
                return j;
            }
        }
        return -1;
    }

    private static int stateOf(PieceLayout layout, int kind, int id) {
        int j = indexOf(layout, kind, id);
        return j < 0 ? -1 : layout.state[kind][j];
    }
}
