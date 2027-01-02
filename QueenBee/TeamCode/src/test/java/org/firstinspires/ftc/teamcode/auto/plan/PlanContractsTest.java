package org.firstinspires.ftc.teamcode.auto.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

/** The snapshot, the plan result, the leg times, and the node table's geometry. */
public class PlanContractsTest {
    static final double EXTENT_M = Math.max(QbConfig.Size.EXTENT_FRONT_M, QbConfig.Size.EXTENT_LEFT_M);

    @Test
    public void straightLegTimeGrowsWithDistanceAndTheDetourCostsMore() {
        double near = LegTimes.STRAIGHT.legTimeS(0, 0, 0, 0.5, 0, 0, false);
        double far = LegTimes.STRAIGHT.legTimeS(0, 0, 0, 2.0, 0, 0, false);
        assertTrue(near > 0.0 && far > near);
        DetourLegTimes d = new DetourLegTimes(LegTimes.STRAIGHT);
        double[] c = new double[2 * DetourLegTimes.MAX_CORNERS];
        // straight across the HIVE
        double ax = PlanField.HIVE_X_MIN + 0.1;
        double ay = PlanField.HIVE_Y_MIN - 0.3;
        double bx = PlanField.HIVE_X_MIN + 0.1;
        double by = PlanField.HIVE_Y_MAX + 0.3;
        assertTrue(DetourLegTimes.route(ax, ay, bx, by, c) > 0);
        assertTrue(d.legTimeS(ax, ay, 0, bx, by, 0, false) > LegTimes.STRAIGHT.legTimeS(ax, ay, 0, bx, by, 0, false));
        assertEquals(0, DetourLegTimes.route(0.3, 0.3, 0.6, 0.3, c));
    }

    @Test
    public void snapshotCopiesTheWorldAndTheState() {
        WorldTable w = new WorldTable();
        w.ballCount = 1;
        w.ballX[0] = 1.25;
        w.ballKind[0] = BallKind.NECTAR_RED;
        w.partnerPreset = PartnerPreset.P6_DONOR;
        RobotState s = new RobotState();
        s.xM = 0.5;
        WorldSnapshot a = new WorldSnapshot();
        a.fill(w, s, 3.0, Horizon.AUTO, 7L);
        WorldSnapshot b = new WorldSnapshot();
        b.copyFrom(a);
        assertEquals(1, b.ballCount);
        assertEquals(1.25, b.ballX[0], 0.0);
        assertEquals(WorldSnapshot.KIND_NECTAR_RED, b.ballKind[0]);
        assertEquals(PartnerPreset.P6_DONOR.ordinal(), b.partnerPreset);
        assertEquals(0.5, b.xM, 0.0);
        assertEquals(7L, b.seq);
        assertEquals(1.0, b.fillPmf[15], 0.0);
    }

    @Test
    public void anIntakeHeldForG407LeavesThePlannerNoRoom() {
        RobotState s = new RobotState();
        s.sup.countKnown = true;
        s.sup.heldCount = 3;
        WorldSnapshot a = new WorldSnapshot();
        a.fill(new WorldTable(), s, 1.0, Horizon.AUTO, 1L);
        assertEquals(3, a.heldCount);
        s.sup.ledFlags = SuperState.LED_INTAKE_HELD;
        a.fill(new WorldTable(), s, 1.0, Horizon.AUTO, 2L);
        assertEquals(4, a.heldCount);
    }

    @Test
    public void blueSnapshotsAreInTheRedFrame() {
        WorldTable w = new WorldTable();
        RobotState s = new RobotState();
        s.xM = 3.0;
        s.yM = 3.2;
        s.headingRad = 0.0;
        WorldSnapshot a = new WorldSnapshot();
        a.blue = true;
        a.fill(w, s, 1.0, Horizon.AUTO, 1L);
        assertEquals(FieldFrames.SIZE_M - 3.0, a.xM, 1e-9);
        assertEquals(FieldFrames.SIZE_M - 3.2, a.yM, 1e-9);
        assertEquals(Math.PI, Math.abs(a.headingRad), 1e-9);
    }

    @Test
    public void summariesSortBallsIntoSources() {
        WorldSnapshot s = new WorldSnapshot();
        s.clearToStart();
        for (int i = 0; i < 4; i++) {
            s.addBall(0.1 + 0.1 * i, 0.05, WorldSnapshot.KIND_POLLEN, 1.0, WorldView.SOURCE_PRIOR_GARDEN);
        }
        s.addBall(0.04, 1.9, WorldSnapshot.KIND_POLLEN, 0.9, WorldView.SOURCE_PRIOR_PARTNER_DROP);
        s.addBall(PlanField.GARDEN_START_X + 0.2, 0.06, WorldSnapshot.KIND_NECTAR_RED, 0.5,
                WorldView.SOURCE_PRIOR_SPILL);
        s.addBall(1.2, 1.2, WorldSnapshot.KIND_POLLEN, 0.8, WorldView.SOURCE_SEEN);
        s.addBall(1.3, 1.2, WorldSnapshot.KIND_NECTAR_BLUE, 1.0, WorldView.SOURCE_SEEN);
        s.summarize();
        assertEquals(4.0, s.gardenExp, 1e-9);
        assertEquals(0.9, s.partnerDropExp, 1e-9);
        assertEquals(0.5, s.wallRowExp, 1e-9);
        assertEquals(0.5, s.wallRowNectar, 1e-9);
        assertEquals("theirs never counts", 1, s.seenCount);
        WorldSnapshot c = new WorldSnapshot();
        c.copyFrom(s);
        assertEquals(s.gardenExp, c.gardenExp, 0.0);
        assertEquals(s.seenCount, c.seenCount);
    }

    @Test
    public void planResultCopiesTheSequence() {
        PlanResult a = new PlanResult();
        a.valid = true;
        a.sequence(2).kind = TaskKind.PARK;
        a.sequence(1).kind = TaskKind.COLLECT_LANE;
        PlanResult b = new PlanResult();
        b.copyFrom(a);
        assertTrue(b.valid);
        assertEquals(TaskKind.COLLECT_LANE, b.sequence(1).kind);
    }

    @Test
    public void theNodeTableIsOnOurHalfAndOutsideTheHive() {
        for (int sp = 0; sp < PlanField.SPOT_COUNT; sp++) {
            double x = PlanField.spotX(sp);
            double y = PlanField.spotY(sp);
            // every spot heading is square to the field, so the footprint's x reach is its larger half extent
            assertTrue(PlanField.spotName(sp), x + EXTENT_M < PlanField.HALF_M);
            assertFalse(PlanField.spotName(sp), PlanField.inKeepOut(x, y));
            if (!PlanField.spotOnTheMove(sp)) {
                assertTrue(PlanField.spotName(sp) + " sees its CELL", PlanField.shotQuality(x, y,
                        PlanField.spotH(sp), PlanField.spotAudience(sp)) >= TaskScorer.MIN_QUALITY);
            }
        }
        for (int k = 0; k < 3; k++) {
            assertTrue(PlanField.parkX(k) < PlanField.HALF_M);
        }
        assertTrue("the wall FLOWER's dock pose cannot see the audience CELL (past the turret limit)",
                PlanField.shotQuality(PlanField.dockX(0), PlanField.dockY(0), PlanField.dockH(0), true)
                        < TaskScorer.MIN_QUALITY);
    }

    @Test
public void configDerivedValues() {
        PlannerConfig c = PlannerConfig.defaults();
        assertEquals(24.0, c.thresholdThirds(), 1e-9);
        assertEquals(5, c.nectarThirds());
PlannerConfig d = PlannerConfig.withRates(0.95, 2.5);
        assertEquals(0.95, d.pollenHit, 1e-9);
        assertEquals(2.5, d.flowerPullS, 1e-9);
assertEquals(0.90, d.nectarHit, 1e-9);
    }
}
