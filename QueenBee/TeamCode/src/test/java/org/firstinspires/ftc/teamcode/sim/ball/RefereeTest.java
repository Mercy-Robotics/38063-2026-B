package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.junit.Test;

/** Table 10-2 points and fouls G403, G404, G407, G408, G417, once per episode. */
public class RefereeTest {
    private static final long S = 1_000_000_000L;

    @Test
    public void g403FlagsPoweredMotionInTheTransitionOnly() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        Referee ref = new Referee(Alliance.RED);
        MatchTimeline clock = new MatchTimeline();
        clock.transition(1 * S);
        r.powered = true;
        ref.step(S / 2, clock, r, 0, 0);
        assertEquals("before the transition", 0, ref.fouls(Referee.Rule.G403));
        ref.step(2 * S, clock, r, 0, 0);
        ref.step(2 * S + 1, clock, r, 0, 0);
        assertEquals("one episode", 1, ref.fouls(Referee.Rule.G403));
        assertEquals(2 * S, ref.firstNs(Referee.Rule.G403));
        r.powered = false;
        ref.step(3 * S, clock, r, 0, 0);
        r.powered = true;
        ref.step(4 * S, clock, r, 0, 0);
        assertEquals("a second episode", 2, ref.fouls(Referee.Rule.G403));
        clock.teleop(5 * S);
        ref.step(6 * S, clock, r, 0, 0);
        assertEquals("TELEOP running: no G403", 2, ref.fouls(Referee.Rule.G403));
    }

    @Test
    public void g404FlagsPowerOrMotionAtOrAfterTheEnd() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        Referee ref = new Referee(Alliance.RED);
        MatchTimeline clock = new MatchTimeline();
        clock.teleop(0L);
        r.vx = 0.5;
        ref.step(clock.endNs() - 1, clock, r, 0, 0);
        assertEquals(0, ref.fouls(Referee.Rule.G404));
        r.vx = 0.0;
        ref.step(clock.endNs(), clock, r, 0, 0);
        assertEquals("at rest and unpowered at 0:00", 0, ref.fouls(Referee.Rule.G404));
        r.omega = 0.2;
        ref.step(clock.endNs() + S, clock, r, 0, 0);
        assertEquals("still turning after 0:00", 1, ref.fouls(Referee.Rule.G404));
    }

    @Test
    public void g407AndG408FlagControlAndOpponentNectar() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        Referee ref = new Referee(Alliance.RED);
        MatchTimeline clock = new MatchTimeline();
        ref.step(S, clock, r, Referee.MAX_CONTROLLED, 0);
        assertEquals("4 is legal", 0, ref.fouls(Referee.Rule.G407));
        ref.step(2 * S, clock, r, Referee.MAX_CONTROLLED + 1, 0);
        assertEquals(1, ref.fouls(Referee.Rule.G407));
        assertEquals(Referee.MAX_CONTROLLED + 1, ref.maxControlled);
        ref.step(3 * S, clock, r, 1, 1);
        assertEquals(1, ref.fouls(Referee.Rule.G408));
    }

    /** Manual TU16, section 11.4: five balls twice or more is one MAJOR per MATCH; opponent NECTAR is a card only. */
    @Test
    public void repeatsCostOneMajorPerMatchAndG408OnlyACard() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        MatchTimeline clock = new MatchTimeline();
        Referee five = new Referee(Alliance.RED);
        Referee nectar = new Referee(Alliance.RED);
        for (int i = 1; i <= 3; i++) {
            five.step(2 * i * S, clock, r, Referee.MAX_CONTROLLED + 1, 0);
            five.step((2 * i + 1) * S, clock, r, 0, 0);
            nectar.step(2 * i * S, clock, r, 1, 1);
            nectar.step((2 * i + 1) * S, clock, r, 0, 0);
            assertEquals("a warning first", i > 1, five.yellowCard());
            assertEquals(i > 1 ? Referee.MAJOR : 0, five.penalty());
        }
        assertEquals(0, nectar.penalty());
        assertEquals(true, nectar.yellowCard());
    }

    @Test
    public void theBallWorldCountsOpponentNectarInThePath() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = BallWorldTest.world(r);
        w.preload(Ball.NECTAR, Alliance.RED);
        assertEquals("our own NECTAR is fine", 0, w.opponentNectar());
        w.preload(Ball.NECTAR, Alliance.BLUE);
        assertEquals(1, w.opponentNectar());
        BallWorldTest.run(w, 0.01);
        assertEquals(1, w.referee().fouls(Referee.Rule.G408));
    }

    @Test
    public void g417FlagsTheFootprintOnAHiveLeg() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        r.x = mid + FieldConfig.HIVE_FRAME_WIDTH_M / 2.0;
        r.y = mid + FieldConfig.HIVE_FRAME_DEPTH_M / 2.0;
        assertTrue(Referee.onHiveLeg(r));
        r.x = 0.5;
        r.y = 0.5;
        assertFalse(Referee.onHiveLeg(r));
        r.x = mid + FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 + IntakeCapture.HALF_LENGTH_M
                + FieldConfig.HIVE_LEG_SIZE_M + 0.02;
        r.y = mid + FieldConfig.HIVE_FRAME_DEPTH_M / 2.0;
        assertFalse("clear of the leg by 2 cm", Referee.onHiveLeg(r));
    }

    @Test
    public void theEndAssessmentScoresTheModeledItems() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = BallWorldTest.world(r);
        Hives hives = w.hives();
        // our up CELL starts with 3 NECTAR (manual 10.3.1); one POLLEN more: 4 balls, no tip
        hives.addToUpCell(Hives.RED, Ball.POLLEN, Alliance.RED, S, null);
        // one ball in our GARDEN, one outside it
        w.spawn(Ball.POLLEN, Alliance.RED, 0.5 * (FieldConfig.ZONE_GARDEN_RED_X_MIN_M
                + FieldConfig.ZONE_GARDEN_RED_X_MAX_M), FieldConfig.ZONE_GARDEN_RED_Y_MIN_M + 0.03);
        w.spawn(Ball.POLLEN, Alliance.RED, 1.8, 1.0);
        // parked in our LOADING ZONE
        r.x = 0.5 * (FieldConfig.ZONE_LOADING_RED_X_MIN_M + FieldConfig.ZONE_LOADING_RED_X_MAX_M)
                + IntakeCapture.HALF_LENGTH_M;
        r.y = 0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M);
        w.clock.teleop(0L);
        BallWorldTest.run(w, 0.01);
        w.assessNow();
        Referee ref = w.referee();
        assertTrue(ref.assessed);
        assertEquals(0, ref.tips);
        assertEquals(4, ref.cellBalls);
        assertTrue(ref.parked);
        assertEquals(1, ref.gardenBalls);
        assertEquals(Referee.CELL_POINTS * 4 + Referee.PARK_POINTS + Referee.GARDEN_POINTS, ref.points());
        String rep = ref.report("unit", w);
        assertTrue(rep, rep.contains("| TELEOP PARK | 1 | 5 |"));
        assertTrue(rep, rep.contains("| G407 | 0 |"));
    }

    @Test
    public void eightPollenEquivalentsTipTheHiveForTwentyPoints() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = BallWorldTest.world(r);
        Hives hives = w.hives();
        // 3 NECTAR (15 thirds) + 3 POLLEN (9 thirds) = 24 thirds = 8 POLLEN-equivalents
        assertFalse(hives.addToUpCell(Hives.RED, Ball.POLLEN, Alliance.RED, S, null));
        assertFalse(hives.addToUpCell(Hives.RED, Ball.POLLEN, Alliance.RED, S, null));
        assertTrue(hives.addToUpCell(Hives.RED, Ball.POLLEN, Alliance.RED, S, null));
        assertEquals(1, hives.tipsBy(Hives.RED));
        w.clock.teleop(0L);
        BallWorldTest.run(w, 0.01);
        w.assessNow();
        assertEquals(1, w.referee().tips);
        assertTrue(w.referee().points() >= Referee.TIP_POINTS);
    }

    @Test
    public void aTipOwesTheHumanPlayerOneNectarAfterTheReaction() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = BallWorldTest.world(r);
        w.clock.teleop(0L);
        int floor = w.floorCount();
        for (int i = 0; i < 3; i++) {
            w.hives().addToUpCell(Hives.RED, Ball.POLLEN, Alliance.RED, 0L, null);
        }
        BallWorldTest.run(w, HumanPlayer.REACTION_S - 0.1);
        assertEquals(floor, w.floorCount());
        BallWorldTest.run(w, 0.2);
        assertEquals("one NECTAR on the LOADING ZONE tile", floor + 1, w.floorCount());
        assertEquals(1, w.human().entered[0]);
    }

    @Test
    public void aTipInAutoBringsNoNectarBeforeTeleop() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = BallWorldTest.world(r);
        int floor = w.floorCount();
        for (int i = 0; i < 3; i++) {
            w.hives().addToUpCell(Hives.RED, Ball.POLLEN, Alliance.RED, 0L, null);
        }
        BallWorldTest.run(w, 8.0);
        w.clock.transition(w.nowNs());
        BallWorldTest.run(w, 8.0);
        assertEquals("hands off in AUTO and the transition (G401)", floor, w.floorCount());
        assertEquals(HumanPlayer.AREA_NECTAR, w.human().inArea[0]);
        w.clock.teleop(w.nowNs());
        BallWorldTest.run(w, HumanPlayer.START_S + 0.1);
        assertEquals("the one it earned, from the TELEOP start", floor + 1, w.floorCount());
        assertEquals(1, w.human().entered[0]);
    }

    @Test
    public void allRemainingNectarComesInAtOneMinute() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = BallWorldTest.world(r);
        w.clock.teleop(0L);
        BallWorldTest.run(w, MatchTimeline.TELEOP_S - MatchTimeline.FLOWER_OPENS_LEFT_S + HumanPlayer.REACTION_S
                + HumanPlayer.BATCH_GAP_S * (HumanPlayer.AREA_NECTAR - 1) + 0.5);
        assertEquals(HumanPlayer.AREA_NECTAR, w.human().entered[0]);
        assertEquals(HumanPlayer.AREA_NECTAR, w.human().entered[1]);
        assertEquals(0, w.human().inArea[0]);
    }
}
