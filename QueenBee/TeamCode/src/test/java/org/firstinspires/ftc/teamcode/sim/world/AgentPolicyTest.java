package org.firstinspires.ftc.teamcode.sim.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.junit.Test;

/**
 * {@code AgentPolicyTest} (AUTONOMY.md 11.1): one test per policy. STATIONARY stays put; SCRIPTED meets its waypoints on
 * time; DONOR stages 4 POLLEN touching its face (G304.G), holds, then leaves and parks in the LOADING ZONE; CYCLER
 * collects (never an opponent NECTAR, never more than 4), shoots at its CELL, and parks; DEFENDER holds still in AUTO,
 * shadows our robot in TELEOP without a PIN past the limit, and parks at our HIVE's audience face.
 */
public class AgentPolicyTest {
    static final double S = FieldConfig.FIELD_SIZE_M;

    @Test
    public void stationaryStaysPut() {
        SimWorld w = ArenaFixtures.world(1);
        Arena a = Arena.attach(w);
        SimAgent s = a.add(false, false, 2.9, 2.9, 0.4, AgentPolicy.STATIONARY);
        ArenaFixtures.runTo(w, 3.0);
        assertEquals(2.9, s.xM, 1e-9);
        assertEquals(2.9, s.yM, 1e-9);
        assertEquals(0.4, s.headingRad, 1e-9);
    }

    @Test
    public void scriptedMeetsItsWaypointsOnTime() {
        SimWorld w = ArenaFixtures.world(1);
        Arena a = Arena.attach(w);
        Scripted p = Scripted.of(new double[][]{
                {0.5, 3.0, 0.6, 0.0},
                {2.5, 3.0, 1.6, 0.5 * Math.PI},
                {4.0, 3.3, 1.6, 0.5 * Math.PI}});
        SimAgent s = a.add(false, false, 3.0, 0.6, 0.0, p);
        ArenaFixtures.runTo(w, 2.5);
        assertEquals("on time at 2.5 s", 1.6, s.yM, 0.06);
        assertEquals(3.0, s.xM, 0.03);
        ArenaFixtures.runTo(w, 5.0);
        assertEquals(3.3, s.xM, 0.02);
        assertEquals(1.6, s.yM, 0.02);
        assertEquals(0.5 * Math.PI, s.headingRad, 0.02);
    }

    @Test
    public void donorStagesFourTouchingThenLeavesAndParks() {
        SimWorld w = ArenaFixtures.world(2);
        Arena a = Arena.attach(w);
        double[] p = Donor.recordStart(true);
        Donor d = Donor.recordPartner(true);
        SimAgent s = a.add(true, true, p[0], p[1], p[2], d);
        BallWorld bw = w.balls();
        double r = 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M;
        for (int k = 0; k < Donor.PRELOADS; k++) {
            assertTrue("staged " + k, d.staged[k] >= 0);
            Ball b = bw.ball(d.staged[k]);
            assertEquals(Ball.Where.FLOOR, b.where);
            assertEquals(Ball.POLLEN, b.piece);
            // touching the audience-side face (y below the robot) within a mm
            assertEquals("touching the face", s.yM - s.halfSideM - r, b.y, 0.001);
            assertTrue("along the face", b.x >= s.xM - s.halfSideM - 1e-9 && b.x <= s.xM + s.halfSideM + 1e-9);
        }
        assertEquals("the first touches the alliance wall", r, bw.ball(d.staged[0]).x, 0.003);
        ArenaFixtures.runTo(w, 25.0);
        assertEquals("holds until it leaves", p[1], s.yM, 1e-6);
        ArenaFixtures.runTo(w, 30.0);
        org.firstinspires.ftc.teamcode.sim.ball.RobotTruth.Simple probe =
                new org.firstinspires.ftc.teamcode.sim.ball.RobotTruth.Simple();
        probe.x = s.xM;
        probe.y = s.yM;
        probe.heading = s.headingRad;
        assertTrue("parked in the LOADING ZONE at the AUTO end", Referee.inOwnLoadingZone(probe, Alliance.RED));
        for (int k = 0; k < Donor.PRELOADS; k++) {
            Ball b = bw.ball(d.staged[k]);
            assertEquals("its own pre-loads stay where it staged them (it drives away from them)", Ball.Where.FLOOR,
                    b.where);
        }
    }

    @Test
    public void cyclerCollectsShootsAndParks() {
        SimWorld w = ArenaFixtures.world(3);
        Arena a = Arena.attach(w);
        BallWorld bw = w.balls();
        // a few of its balls and a few it must leave alone
        for (int i = 0; i < 6; i++) {
            bw.spawn(Ball.POLLEN, Alliance.RED, 2.4 + 0.15 * i, 2.9);
        }
        bw.spawn(Ball.NECTAR, Alliance.RED, 2.6, 3.2);     // an opponent NECTAR for a blue cycler: G408
        bw.spawn(Ball.NECTAR, Alliance.BLUE, 3.0, 3.2);    // its own NECTAR
        Cycler c = new Cycler(S - 1.0, S - 1.0, Math.PI, S - 0.25, S - 2.75, Math.PI, 0.0, 40.0);
        SimAgent s = a.add(false, false, 2.8, 2.4, Math.PI / 2, c);
        int maxHeld = 0;
        for (int t = 1; t <= 450; t++) {
            ArenaFixtures.runTo(w, t * 0.1);
            maxHeld = Math.max(maxHeld, c.held());
        }
        assertTrue("collected: " + a.agentCaptures, a.agentCaptures >= 6);
        assertTrue("never more than 4 held (G407)", maxHeld <= 4);
        assertTrue("shot: " + c.shots, c.shots >= 4);
        assertTrue("some went in", a.agentMade >= 1);
        int redNectarLeft = 0;
        for (int i = 0; i < bw.size(); i++) {
            Ball b = bw.ball(i);
            if (b.where == Ball.Where.FLOOR && b.nectarOf(Alliance.RED)) {
                redNectarLeft++;
            }
        }
        assertEquals("the opponent NECTAR was never taken (G408)", 1, redNectarLeft);
        assertEquals("parked", S - 0.25, s.xM, 0.05);
        assertEquals(S - 2.75, s.yM, 0.05);
    }

    @Test
    public void defenderHoldsInAutoShadowsInTeleopWithinThePinRuleThenParks() {
        SimWorld w = ArenaFixtures.world(4);
        Arena a = Arena.attach(w);
        Defender d = Defender.audienceFace(true, Arena.TELEOP_START_S + 20.0);
        SimAgent s = a.add(false, false, 1.6, 0.6, 0.0, d);
        ArenaFixtures.runTo(w, Arena.TELEOP_START_S - 0.1);
        assertEquals("still in AUTO and the transition", 1.6, s.xM, 1e-9);
        double near = Double.POSITIVE_INFINITY;
        for (int t = 1; t <= 150; t++) {
            ArenaFixtures.runTo(w, Arena.TELEOP_START_S + t * 0.1);
            double gap = Math.hypot(s.xM - w.chassis.xM, s.yM - w.chassis.yM) - a.chassisHalfM - s.halfSideM;
            near = Math.min(near, gap);
        }
        assertTrue("it closed on us: " + near, near < 0.12);
        ArenaFixtures.runTo(w, Arena.TELEOP_START_S + 30.0);
        assertTrue("no PIN past the limit: " + a.pinOnThem(s).maxPinS, a.pinOnThem(s).maxPinS <= PinWatch.LIMIT_S);
        assertEquals("parked at the audience face", d.laneX, s.xM, 0.05);
        assertEquals(d.laneY, s.yM, 0.05);
        assertTrue(a.finite());
    }
}
