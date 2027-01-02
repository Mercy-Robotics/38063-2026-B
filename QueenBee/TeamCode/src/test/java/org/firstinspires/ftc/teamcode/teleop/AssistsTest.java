package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.drive.DockController;
import org.firstinspires.ftc.teamcode.drive.DockControllerTest;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.localization.PoseState;
import org.firstinspires.ftc.teamcode.localization.RejectReason;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.junit.Test;

public class AssistsTest {
    /** A spot range that fits the field. */
    private static TestView view() {
        return new TestView();
    }

    private static TeleOpRig playing(TestView v) {
        TeleOpRig r = new TeleOpRig(Bindings.OpMode.QB_TELEOP, v).play();
        r.step();
        return r;
    }

    /** Nose-in to our FLOWER {@code i}, {@code d} m from its axis. */
    static void atFlower(TeleOpRig r, int i, double d) {
        double[] axis = new double[2];
        Assists.flowerAxis(r.intent().alliance(), i, axis);
        double[] n = DockControllerTest.wallNormal(axis);
        r.pose(axis[0] - n[0] * d, axis[1] - n[1] * d, Math.atan2(n[1], n[0]));
    }

    @Test
    public void scoreSpotsFitTheFieldAtTheStarterBotRange() {
        ShotSpots s = new ShotSpots();
        for (Alliance a : Alliance.values()) {
            for (boolean up : new boolean[] {true, false}) {
                s.setAudienceUp(up);
                s.update(a);
                for (int i = 0; i < ShotSpots.COUNT; i++) {
                    assertTrue(a + " " + up + " " + i, s.usable(i));
                    assertEquals(0.99, Math.hypot(s.x(i) - s.aimX(), s.y(i) - s.aimY()), 1e-9);
                }
            }
        }
        // the middle spot points straight out of the CELL; the side spots turn by the spread
        s.setAudienceUp(true);
        s.update(Alliance.RED);
        assertEquals(s.aimX(), s.x(1), 1e-9);
        assertTrue("a positive bearing turns toward our wall", s.x(2) < s.x(0));
        assertTrue(ShotSpots.isClear(s.x(1), s.y(1)));
        assertFalse(ShotSpots.insideHive(0.3, 0.3, 0.0));
    }

    @Test
    public void aHardTurnTakesTheDriveFromAnAssist() {
        TeleOpRig r = playing(view());
        r.pose(1.0, 0.7, 0.0);
        r.rt(1.0).step();
        assertSame(Assists.Kind.SCORE_SPOT, r.intent().assists().kind());
        r.sticks(0, 0, 1.0).run(1.0);
        assertSame(Assists.Kind.NONE, r.intent().assists().kind());
        assertTrue(r.intent().assists().takenOver());
        assertSame(DriveOutputs.Source.STICKS, r.drive.source);
    }

    @Test
    public void anAssistThatDoesNotMoveEndsUntilPressedAgain() {
        TeleOpRig r = playing(view());
        r.pose(1.0, 0.7, 0.0);
        r.rt(1.0).run(2.0); // held against a robot: the pose never changes
        Assists a = r.intent().assists();
        assertSame(Assists.Kind.NONE, a.kind());
        assertEquals(0.0, r.maxPower(), 0.0);
        r.run(1.0);
        assertSame("still held", Assists.Kind.NONE, a.kind());
        r.rt(0.0).step();
        r.rt(1.0).step();
        assertSame(Assists.Kind.SCORE_SPOT, a.kind());
    }

    @Test
    public void anAssistThatNeverArrivesTimesOut() {
        TeleOpRig r = playing(view());
        r.rt(1.0);
        double x = 1.0;
        for (double t = 0.0; t < Assists.DRIVE_TIMEOUT_S + 0.5; t += TeleOpRig.DT) {
            x = x > 1.2 ? 1.0 : x + 0.005; // shoved back and forth: it moves, and never gets there
            r.pose(x, 0.7, 0.0);
            r.step();
        }
        assertSame(Assists.Kind.NONE, r.intent().assists().kind());
    }

    @Test
    public void timeHeldOnTheGoalDoesNotCountTowardTheLimit() {
        TeleOpRig r = playing(view());
        r.pose(1.0, 0.7, 0.0);
        r.rt(1.0).step();
        ShotSpots spots = r.prog.shotSpots();
        int i = spots.nearest(1.0, 0.7);
        r.pose(spots.x(i), spots.y(i), spots.heading(i));
        r.run(Assists.DRIVE_TIMEOUT_S + 1.0);
        r.pose(spots.x(i) + 0.1, spots.y(i), spots.heading(i)).run(0.1); // bumped off
        assertSame(Assists.Kind.SCORE_SPOT, r.intent().assists().kind());
        assertTrue(r.maxPower() > 0.0);
    }

    @Test
    public void rtDrivesToTheNearestScoreSpot() {
        TeleOpRig r = playing(view());
        r.pose(1.0, 0.7, 0.0);
        Requests q = r.rt(1.0).step();
        Assists a = r.intent().assists();
        assertSame(Assists.Kind.SCORE_SPOT, a.kind());
        assertTrue(a.driving());
        assertSame(Goal.SCORE, q.goal());
        assertSame(Requests.Source.ASSIST, q.goalSource());
        r.step();
        assertSame(DriveOutputs.Source.ASSIST, r.drive.source);
        assertTrue(r.maxPower() > 0);
        assertSame(Feedback.Cue.STARTED, r.prog.feedback().lastCue(0));
        // let go: the driver drives again
        r.rt(0.0).step();
        assertSame(Assists.Kind.NONE, a.kind());
        assertSame(DriveOutputs.Source.STICKS, r.drive.source);
    }

    @Test
    public void noUsableSpotRefusesWithZeroAssistPower() {
        TeleOpRig r = playing(new TestView());
        r.prog.shotSpots().rangeM = 3.0;
        r.rt(1.0).step();
        Assists a = r.intent().assists();
        assertSame(Assists.Refusal.NO_SPOT, a.refusal());
        assertFalse(a.driving());
        assertEquals(0.0, a.forward(), 0);
    }

    @Test
    public void ltPullsAtANearFlowerOnly() {
        TeleOpRig r = playing(view());
        atFlower(r, 0, 0.6);
        r.step();
        assertEquals("FLOWER wall", r.intent().assists().ltText());
        Requests q = r.lt(1.0).step();
        Assists a = r.intent().assists();
        assertSame(Assists.Kind.FLOWER, a.kind());
        assertTrue(a.flowerPull());
        assertSame(Requests.ShovelAsk.FLOWER_PULL, q.shovel);
        assertSame(Goal.FLOWER, q.goal());
        assertSame(DockController.State.LINE_UP, a.dock().state());
        // far away: nothing near
        TeleOpRig f = playing(view());
        f.pose(1.0, 0.7, 0.0).step();
        assertEquals("nothing near", f.intent().assists().ltText());
        f.lt(1.0).step();
        assertSame(Assists.Refusal.NOTHING_NEAR, f.intent().assists().refusal());
        assertSame(Requests.ShovelAsk.NONE, f.s.requests.shovel);
        assertSame(Feedback.Cue.REFUSED, f.prog.feedback().lastCue(0));
    }

    @Test
    public void ltNeedsAnEmptyRobotTheLiftDownAndTheShovelOn() {
        TeleOpRig r = playing(view());
        atFlower(r, 1, 0.6);
        r.s.sup.heldCount = 1;
        r.lt(1.0).step();
        assertSame(Assists.Refusal.NOT_EMPTY, r.intent().assists().refusal());
        r.lt(0).step();
        r.s.sup.heldCount = 0;
        r.s.sup.lift = SuperState.Lift.UP;
        r.lt(1.0).step();
        assertSame(Assists.Refusal.LIFT_UP, r.intent().assists().refusal());
        TeleOpRig off = playing(view().setBoolean("Pit.DISABLE_SHOVEL", true));
        atFlower(off, 1, 0.6);
        off.lt(1.0).step();
        assertSame(Assists.Refusal.SHOVEL_OFF, off.intent().assists().refusal());
    }

    @Test
    public void dpadDownParks() {
        TeleOpRig r = playing(view());
        r.pose(0.6, 1.0, 0.0);
        Requests q = r.hold(0, GamepadInputs.DPAD_DOWN).step();
        assertSame(Assists.Kind.PARK, r.intent().assists().kind());
        assertSame(Goal.PARK, q.goal());
        assertSame(Requests.Source.ASSIST, q.goalSource());
        r.step();
        assertTrue(r.maxPower() > 0);
    }

    @Test
    public void theAutoSpinConditionsRefuseWithZeroAssistPowerAndTheSticksStillDrive() {
        String[] names = {"heading SUSPECT", "HEADING_DISAGREE", "ODOM_UNRELIABLE", "trust LOST"};
        Assists.Refusal[] want = {Assists.Refusal.HEADING_SUSPECT, Assists.Refusal.HEADING_DISAGREE,
            Assists.Refusal.ODOM_UNRELIABLE, Assists.Refusal.TRUST_LOST};
        for (int c = 0; c < 4; c++) {
            TeleOpRig r = playing(view());
            r.pose(1.0, 0.7, 0.0);
            PoseState loc = r.s.loc;
            switch (c) {
                case 0:
                    loc.headingSuspect = true;
                    break;
                case 1:
                    loc.headingSource = PoseState.HeadingSource.IMU;
                    loc.trust = Trust.COASTING;
                    break;
                case 2:
                    loc.pathBlocked = true;
                    loc.pathBlockReason = RejectReason.ODOM_UNRELIABLE;
                    break;
                default:
                    loc.trust = Trust.LOST;
                    break;
            }
            r.rt(1.0).step();
            Assists a = r.intent().assists();
            assertSame(names[c], want[c], a.refusal());
            assertFalse(names[c], a.driving());
            assertEquals(names[c], 0.0, a.forward(), 0);
            assertEquals(names[c], 0.0, a.turn(), 0);
            r.sticks(0.5, 0, 0).run(0.3);
            assertSame(names[c], DriveOutputs.Source.STICKS, r.drive.source);
            assertTrue(names[c], r.maxPower() > 0);
            // a refused assist starts when the pose comes back while the button stays held
            r.pose(1.0, 0.7, 0.0);
            r.sticks(0, 0, 0).step();
            assertSame(names[c], Assists.Kind.SCORE_SPOT, a.kind());
        }
    }

    @Test
    public void aBadPoseMidRunStopsTheAssistPower() {
        TeleOpRig r = playing(view());
        r.pose(1.0, 0.7, 0.0);
        r.rt(1.0).run(0.2);
        assertTrue(r.intent().assists().driving());
        r.s.loc.headingSuspect = true;
        r.step();
        assertFalse(r.intent().assists().driving());
        assertSame(Assists.Refusal.HEADING_SUSPECT, r.intent().assists().refusal());
    }

    @Test
    public void thePickedTargetIsUsed() {
        TeleOpRig r = playing(view());
        r.pose(0.6, 1.0, 0.0);
        // gamepad 2 previous: PARK_HIGH
        r.hold(1, GamepadInputs.LEFT_BUMPER).step();
        r.releaseAll().hold(0, GamepadInputs.DPAD_DOWN).step();
        assertEquals(org.firstinspires.ftc.teamcode.game.ParkSpots.HIGH, r.intent().assists().spot());
        // the action ends: the pick clears
        r.releaseAll().step();
        assertEquals(Requests.NO_PICK, r.step().targetPick);
    }
}
