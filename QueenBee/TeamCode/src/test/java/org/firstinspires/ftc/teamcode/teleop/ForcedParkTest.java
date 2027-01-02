package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.shot.ShotRules;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

public class ForcedParkTest {
    @Test
    public void aRefusedTurretConfirmDoesNotRumbleDone() {
        TeleOpRig r = new TeleOpRig();
        r.s.sup.rumbleFlags = SuperState.RUMBLE_TURRET_KEPT;
        r.hold(0, GamepadInputs.RIGHT_STICK_BUTTON).run(1.1);
        assertSame(Feedback.Cue.REFUSED, r.prog.feedback().lastCue(0));
    }

    private static final double EPS = 1e-9;
    /** A start pose clear of the HIVE, south of the RED LOADING ZONE. */
    private static final double X0 = 0.6;
    private static final double Y0 = 1.0;

    /** PLAY, then TeleOp START moved so that {@code leftS} of TeleOp is left. */
    private static TeleOpRig endgame(TeleOpRig r, double leftS) {
        r.pose(X0, Y0, 0.0).play().step();
        r.intent().forcedPark().start(r.ctx.tS + leftS - ForcedPark.TELE_LENGTH_S);
        return r;
    }

    private static ForcedPark fp(TeleOpRig r) {
        return r.intent().forcedPark();
    }

    /** Steps until the forced park reaches {@code s} (or {@code maxS} passes); returns true when it did. */
    private static boolean until(TeleOpRig r, ForcedPark.State s, double maxS) {
        double end = r.ctx.tS + maxS;
        while (r.ctx.tS < end) {
            r.step();
            if (fp(r).state() == s) {
                return true;
            }
        }
        return false;
    }

    @Test
    public void theEndgameCueComesAtOneMinute() {
        TeleOpRig r = new TeleOpRig().pose(X0, Y0, 0).play();
        r.step();
        double t0 = r.ctx.tS;
        assertEquals(t0 + 120.0, fp(r).teleEndS(), EPS);
        r.runTo(t0 + 60.0 - 2 * TeleOpRig.DT);
        assertSame(ForcedPark.State.OFF, fp(r).state());
        boolean cued = false;
        for (int i = 0; i < 4 && !cued; i++) {
            r.step();
            cued = fp(r).endgameEvent();
        }
        assertTrue(cued);
        assertSame(ForcedPark.State.ARMED, fp(r).state());
        assertEquals(60.0, fp(r).teleEndS() - r.ctx.tS, TeleOpRig.DT + EPS);
        assertSame(Feedback.Cue.COUNTDOWN, r.prog.feedback().lastCue(1));
        assertTrue(fp(r).line().toString(), fp(r).line().toString().startsWith("ENDGAME: auto park at 0:0"));
    }

    @Test
    public void forcedStartAndCueStartMatchHandValues() {
        double[] cases = new double[4];
        double base = 0;
        for (int c = 0; c < 4; c++) {
            TeleOpRig r = endgame(new TeleOpRig(), 30.0);
            SuperState sup = r.s.sup;
            if (c == 1) {
                sup.lift = SuperState.Lift.UP;
                sup.liftM = 0.12;
            } else if (c == 2) {
                sup.shovel = SuperState.Shovel.SWEEP_OUT;
            } else if (c == 3) {
                sup.shovel = SuperState.Shovel.DRAIN;
            }
            r.step();
            ForcedPark f = fp(r);
            // the hand value: the best free spot's p90 time from a fresh timer
            TestView v = r.view;
            ParkTimer t = new ParkTimer(new AccelCaps(v));
            double best = Double.POSITIVE_INFINITY;
            double[] p = new double[3];
            double key = Assists.liftKey(sup);
            boolean flower = c == 3;
            for (int s = 0; s < ParkSpots.COUNT; s++) {
                for (int h = 0; h < ParkSpots.HEADINGS; h++) {
                    ParkSpots.pose(Alliance.RED, s, h, p);
                    best = Math.min(best, t.pTime(X0, Y0, 0, 0, p[0], p[1], key, sup.liftM,
                            sup.lift != SuperState.Lift.DOWN, c >= 2, flower));
                }
            }
            assertEquals("case " + c, best, f.tParkS(), EPS);
            double forced = f.teleEndS() - ShotRules.END_STOP_MARGIN_S - 1.5 - best;
            assertEquals(forced, f.forcedStartS(), EPS);
            assertEquals(forced - 3.0, f.cueStartS(), EPS);
            cases[c] = best;
            if (c == 0) {
                base = best;
            }
        }
        assertTrue("the lift-down time, and the careful lift-up box",
                cases[1] - base >= 0.12 / ParkTimer.LIFT_DOWN_MPS + ParkTimer.LIFT_SETTLE_S - 1e-9);
        assertTrue("shovel out adds the retract", cases[2] > base);
        assertTrue("a pull mid-drain adds its exit", cases[3] > cases[2]);
    }

    @Test
    public void parkNowThreeSecondsBeforeAndTheTakeoverOnTheRightLoop() {
        TeleOpRig r = endgame(new TeleOpRig(), 20.0);
        r.step();
        ForcedPark f = fp(r);
        double cueAt = Double.NaN;
        double takeAt = Double.NaN;
        ForcedPark.State before = null;
        while (r.ctx.tS < f.teleEndS() - 1.0 && Double.isNaN(takeAt)) {
            before = f.state();
            r.step();
            if (f.parkNowEvent()) {
                cueAt = r.ctx.tS;
                assertSame(Feedback.Cue.PARK_NOW, r.prog.feedback().lastCue(0));
            }
            if (f.takeoverEvent()) {
                takeAt = r.ctx.tS;
            }
        }
        assertTrue(cueAt >= f.cueStartS() - EPS && cueAt < f.cueStartS() + TeleOpRig.DT);
        assertTrue(takeAt >= f.forcedStartS() - ForcedPark.GUARD_LEAD_S - EPS);
        assertTrue(takeAt < f.forcedStartS() - ForcedPark.GUARD_LEAD_S + TeleOpRig.DT);
        assertSame(ForcedPark.State.CUE, before);
        assertSame(Feedback.Cue.TAKEOVER, r.prog.feedback().lastCue(0));
        assertTrue(f.active());
    }

    @Test
    public void theTakeoverSlewsFromTheRobotsMotionNotTheDriversCommand() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        // full forward sticks, and the robot held still (a wall)
        r.sticks(1.0, 0.0, 0.0);
        for (int i = 0; i < 600 && !fp(r).takeoverEvent(); i++) {
            r.step();
        }
        assertTrue(fp(r).takeoverEvent());
        double forward = 0.0;
        for (int i = 0; i < DriveOutputs.WHEELS; i++) {
            forward += r.drive.power(i) / DriveOutputs.WHEELS;
        }
        assertEquals(0.0, forward, 1e-9);
    }

    @Test
    public void afterTheTakeoverDriverInputsAreIgnoredButStopsJamsAndHoldFireAct() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        assertTrue(until(r, ForcedPark.State.DRIVING, 12.0));
        int pickBefore = r.s.requests.targetPick;
        r.sticks(1.0, 0.0, 1.0).rt(1.0).lt(1.0).hold(0, GamepadInputs.DPAD_DOWN).hold(1, GamepadInputs.RIGHT_BUMPER)
                .hold(0, GamepadInputs.RIGHT_BUMPER);
        Requests q = r.step();
        assertSame(Goal.PARK, q.goal());
        assertSame(Requests.Source.FORCED_PARK, q.goalSource());
        assertFalse(q.fireAsked);
        assertSame(Requests.ShovelAsk.NONE, q.shovel);
        assertEquals(pickBefore, q.targetPick);
        assertSame(DriveOutputs.Source.ASSIST, r.drive.source);
        assertSame(Assists.Kind.NONE, r.intent().assists().kind());
        // the jam hold and HOLD FIRE still act
        r.releaseAll().hold(0, GamepadInputs.Y | GamepadInputs.DPAD_LEFT);
        q = r.step();
        assertTrue(q.jamIndexer);
        assertSame(Goal.EJECT_INDEXER, q.goal());
        assertTrue(q.holdFire);
        assertTrue(q.fireHeld());
        r.releaseAll().hold(0, GamepadInputs.A);
        q = r.step();
        assertTrue(q.reverseRoller);
        assertSame(Goal.EJECT_ROLLER, q.goal());
    }

    @Test
    public void liftDownAndShovelStowedBeforeTheDrive() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        r.s.sup.lift = SuperState.Lift.UP;
        r.s.sup.liftM = 0.1;
        r.s.sup.shovel = SuperState.Shovel.SWEEP_IN;
        assertTrue(until(r, ForcedPark.State.TAKEOVER, 12.0));
        r.run(0.5);
        assertSame(ForcedPark.State.TAKEOVER, fp(r).state());
        assertEquals(0.0, r.maxPower(), 1e-9);
        assertSame(Goal.PARK, r.s.requests.goal());
        r.s.sup.lift = SuperState.Lift.DOWN;
        r.s.sup.liftM = 0.0;
        r.run(0.2);
        assertSame("the shovel is still out", ForcedPark.State.TAKEOVER, fp(r).state());
        r.s.sup.shovel = SuperState.Shovel.STOW;
        r.step();
        r.step();
        assertSame(ForcedPark.State.DRIVING, fp(r).state());
        assertTrue(r.maxPower() > 0.0);
    }

    @Test
    public void theLiftWaitEndsButTheShovelStillStowsFirst() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        r.s.sup.lift = SuperState.Lift.MOVING;
        r.s.sup.liftM = 0.008;
        r.s.sup.shovel = SuperState.Shovel.SWEEP_IN;
        assertTrue(until(r, ForcedPark.State.TAKEOVER, 12.0));
        r.run(ForcedPark.LIFT_WAIT_S + 0.1);
        assertSame("the shovel is still out", ForcedPark.State.TAKEOVER, fp(r).state());
        r.s.sup.shovel = SuperState.Shovel.STOW;
        r.step();
        r.step();
        assertSame(ForcedPark.State.DRIVING, fp(r).state());
    }

    @Test
    public void theDriveIsAlwaysSlowEnoughToStopBeforeTheCut() {
        // far too late to reach the spot
        TeleOpRig r = endgame(new TeleOpRig(), 2.0);
        ForcedPark f = fp(r);
        double accel = new ParkTimer(new AccelCaps(r.view)).accel(Assists.liftKey(r.s.sup));
        double most = 0.0;
        while (r.ctx.tS < f.teleEndS()) {
            r.step();
            double push = Math.hypot(f.forward(), f.left());
            most = Math.max(most, push);
            double brakeS = Math.max(0.0, f.teleEndS() - r.ctx.tS - ShotRules.END_STOP_MARGIN_S - ForcedPark.STOP_LEAD_S);
            assertTrue(push * AccelCaps.FULL_POWER_SPEED_MPS <= accel * brakeS + 1e-9);
            if (brakeS == 0.0) {
                assertEquals(0.0, f.turn(), 0.0);
            }
        }
        assertTrue("it drove at all", most > 0.2);
    }

    /** Flat on a wall with the spot almost along it, a turn would jam the corner into the wall. */
    @Test
    public void theParkLeavesAWallBeforeItTurnsOnAShallowWayOut() {
        offTheWall(0.24, 0.6, ParkSpots.LOW);
        offTheWall(2.2, 3.42, ParkSpots.HIGH);
    }

    private static void offTheWall(double x, double y, int spot) {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        r.pose(x, y, Math.PI / 2.0);
        assertTrue(until(r, ForcedPark.State.DRIVING, 12.0));
        ForcedPark f = fp(r);
        assertEquals(spot, f.spot());
        boolean turned = false;
        for (int i = 0; i < 400 && f.state() == ForcedPark.State.DRIVING; i++) {
            double h = r.s.headingRad;
            double c = Math.cos(h);
            double sn = Math.sin(h);
            double corner = StaticKeepOuts.HALF_SIDE_M * (Math.abs(c) + Math.abs(sn));
            double gap = Math.min(Math.min(r.s.xM, r.s.yM),
                    Math.min(FieldFrames.SIZE_M - r.s.xM, FieldFrames.SIZE_M - r.s.yM)) - corner;
            boolean far = Math.hypot(f.goalX() - r.s.xM, f.goalY() - r.s.yM) > 0.55;
            if (far && Math.abs(f.turn()) > 0.05) {
                turned = true;
                assertTrue("turns " + gap + " m from the wall at (" + r.s.xM + ", " + r.s.yM + ")", gap > 0.04);
            }
            double vx = (c * f.forward() - sn * f.left()) * AccelCaps.FULL_POWER_SPEED_MPS;
            double vy = (sn * f.forward() + c * f.left()) * AccelCaps.FULL_POWER_SPEED_MPS;
            r.pose(r.s.xM + vx * TeleOpRig.DT, r.s.yM + vy * TeleOpRig.DT, h + 6.0 * f.turn() * TeleOpRig.DT);
            r.s.vxMPerS = vx;
            r.s.vyMPerS = vy;
            r.step();
        }
        assertTrue("never turned far from the spot", turned);
        assertSame(ForcedPark.State.PARKED, f.state());
    }

    @Test
    public void withAnOpponentOnEverySpotTheParkStandsBesideIt() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        assertTrue(until(r, ForcedPark.State.DRIVING, 12.0));
        double x = 0.23;
        double y = 0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M);
        for (int s = 0; s < ParkSpots.COUNT; s++) {
            fp(r).spotTaken(s, x, y, true, r.s, r.ctx.tS);
        }
        assertTrue(until(r, ForcedPark.State.DRIVING, 2.0));
        assertEquals(ParkSpotChooser.NONE, fp(r).spot());
        assertTrue(Math.abs(fp(r).goalY() - y) >= 18.0 * 0.0254);
        // a nearer look that has drifted does not pull the goal into the robot
        double goalY = fp(r).goalY();
        fp(r).spotTaken(ParkSpots.MID, x, y + 0.3, true, r.s, r.ctx.tS);
        r.step();
        assertEquals(goalY, fp(r).goalY(), EPS);
    }

    private static final double ZONE_MID_Y =
            0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M);
    private static final double PARTNER_X = FieldConfig.FIELD_RAIL_INSET_M + 0.23;

    /** Steps with a partner reported at height {@code y} on every park spot, until {@code s}. */
    private static boolean seenUntil(TeleOpRig r, double y, ForcedPark.State s, double maxS) {
        double end = r.ctx.tS + maxS;
        while (r.ctx.tS < end && fp(r).state() != s) {
            for (int spot = 0; spot < ParkSpots.COUNT; spot++) {
                fp(r).spotTaken(spot, PARTNER_X, y, false, r.s, r.ctx.tS);
            }
            r.step();
        }
        return fp(r).state() == s;
    }

    private static double spotY(int spot) {
        double[] p = new double[3];
        ParkSpots.pose(Alliance.RED, spot, 0, p);
        return p[1];
    }

    @Test
    public void theParkSideFollowsTheLatestSightingUntilTheTakeover() {
        TeleOpRig r = endgame(new TeleOpRig(), 20.0);
        assertTrue(seenUntil(r, ZONE_MID_Y + 0.05, ForcedPark.State.ARMED, 1.0));
        assertTrue(seenUntil(r, ZONE_MID_Y + 0.05, ForcedPark.State.CUE, 20.0));
        // a better look: the partner is below the middle, so the room is above it
        assertTrue(seenUntil(r, ZONE_MID_Y - 0.05, ForcedPark.State.DRIVING, 20.0));
        assertEquals(spotY(ParkSpots.HIGH), fp(r).goalY(), EPS);
    }

    @Test
    public void aPushStalledBesideAPartnerNoLongerSeenIsDropped() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        assertTrue(seenUntil(r, ZONE_MID_Y + 0.1, ForcedPark.State.DRIVING, 12.0));
        assertEquals("beside it", spotY(ParkSpots.LOW), fp(r).goalY(), EPS);
        // unseen from here on, and the robot does not move
        // the first stall widens the lane (seen 0.3 s ago), the second one gives the push up
        for (int stall = 0; stall < 2; stall++) {
            assertTrue(until(r, ForcedPark.State.RETARGET, 3.0));
            assertTrue(until(r, ForcedPark.State.DRIVING, 2.0));
        }
        assertTrue("no longer beside where it was", Math.abs(fp(r).goalY() - spotY(ParkSpots.LOW)) > 0.1);
    }

    @Test
    public void theParkGivesARobotWayAndParksAgain() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        assertTrue(until(r, ForcedPark.State.DRIVING, 12.0));
        r.pose(fp(r).goalX(), fp(r).goalY(), fp(r).goalHeading());
        assertTrue(until(r, ForcedPark.State.PARKED, 1.0));
        double x = r.s.xM + 0.8;
        double y = r.s.yM;
        // a standing robot's drifting track (4 cm), and one moving away: no yield
        for (int i = 0; i < 12; i++) {
            fp(r).robotSeen(x - 0.16 * Math.min(i, 12) * TeleOpRig.DT, y, -0.16, 0.0, new WorldTable(), Alliance.RED, r.s, r.ctx.tS);
            fp(r).robotSeen(x, y, 0.5, 0.0, new WorldTable(), Alliance.RED, r.s, r.ctx.tS);
            r.step();
        }
        assertSame(ForcedPark.State.PARKED, fp(r).state());
        r.step(0.2);
        for (int i = 0; i < 15; i++) {
            fp(r).robotSeen(x - 0.4 * i * TeleOpRig.DT, y, -0.4, 0.0, new WorldTable(), Alliance.RED, r.s, r.ctx.tS);
            r.step();
        }
        assertSame(ForcedPark.State.YIELD, fp(r).state());
        assertTrue(fp(r).active());
        // shoved out of the zone meanwhile: it drives back in
        r.pose(X0, Y0, 0.0);
        assertTrue("once the way is clear", until(r, ForcedPark.State.DRIVING, 2.0));
    }

    /** Parked, then a robot drives at us from +x; returns the drive power of the yield. */
    private static double yieldPower(double thirdDy, boolean poseValid) {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        assertTrue(until(r, ForcedPark.State.DRIVING, 12.0));
        r.pose(fp(r).goalX(), fp(r).goalY(), fp(r).goalHeading());
        assertTrue(until(r, ForcedPark.State.PARKED, 1.0));
        WorldTable w = new WorldTable();
        w.robotCount = 1;
        w.robotX[0] = r.s.xM;
        w.robotY[0] = r.s.yM + thirdDy;
        r.s.poseValid = poseValid;
        for (int i = 0; i < 15; i++) {
            double x = r.s.xM + 0.8 - 0.4 * i * TeleOpRig.DT;
            // a little below us, so the step out of its path is up, along the wall
            fp(r).robotSeen(x, r.s.yM - 0.1, -0.4, 0.0, w, Alliance.RED, r.s, r.ctx.tS);
            if (fp(r).state() != ForcedPark.State.YIELD) {
                r.step();
                r.s.poseValid = poseValid;
            }
        }
        assertSame(ForcedPark.State.YIELD, fp(r).state());
        r.step();
        r.step(0.2);
        return Math.hypot(fp(r).forward(), fp(r).left());
    }

    @Test
    public void theYieldStepsAsideOnlyOntoClearFloorWithATrustedPose() {
        assertTrue("free floor: it steps", yieldPower(3.0, true) > 0.1);
        assertEquals("a third robot there: it holds", 0.0, yieldPower(0.6, true), 0.05);
        assertEquals("no pose: it holds", 0.0, yieldPower(3.0, false), 0.05);
    }

    @Test
    public void besideAnOpponentSeenAsTwoItClearsTheNearerOne() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        double end = r.ctx.tS + 12.0;
        while (r.ctx.tS < end && fp(r).state() != ForcedPark.State.DRIVING) {
            // the same robot twice, as the camera reports it from close: the farther one comes last
            double near = r.s.yM > ZONE_MID_Y ? ZONE_MID_Y + 0.1 : ZONE_MID_Y - 0.1;
            double far = 2.0 * ZONE_MID_Y - near;
            for (int spot = 0; spot < ParkSpots.COUNT; spot++) {
                fp(r).spotTaken(spot, PARTNER_X, spot == 0 ? near : far, true, r.s, r.ctx.tS);
            }
            r.step();
        }
        double near = r.s.yM > ZONE_MID_Y ? ZONE_MID_Y + 0.1 : ZONE_MID_Y - 0.1;
        assertTrue("clear of the nearer one", Math.abs(fp(r).goalY() - near) > 0.6);
    }

    @Test
    public void theNearerOpponentCountsWhenTheFartherIsReportedFirst() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        double end = r.ctx.tS + 12.0;
        while (r.ctx.tS < end && fp(r).state() != ForcedPark.State.DRIVING) {
            // farther apart than one robot, the farther one first
            double near = r.s.yM > ZONE_MID_Y ? ZONE_MID_Y + 0.3 : ZONE_MID_Y - 0.3;
            double far = 2.0 * ZONE_MID_Y - near;
            for (int spot = 0; spot < ParkSpots.COUNT; spot++) {
                fp(r).spotTaken(spot, PARTNER_X, spot == 0 ? far : near, true, r.s, r.ctx.tS);
            }
            r.step();
        }
        double near = r.s.yM > ZONE_MID_Y ? ZONE_MID_Y + 0.3 : ZONE_MID_Y - 0.3;
        assertTrue("clear of the nearer one", Math.abs(fp(r).goalY() - near) > 0.6);
    }

    @Test
    public void heldByARobotOnTheWayItStepsAroundAndKeepsTheSpot() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        assertTrue(until(r, ForcedPark.State.DRIVING, 12.0));
        int spot = fp(r).spot();
        // a robot 0.6 m to our east, off the spot
        WorldView w = robotEast(r);
        double end = r.ctx.tS + 2.0;
        while (r.ctx.tS < end && fp(r).state() == ForcedPark.State.DRIVING) {
            fp(r).robotsAt(w, r.s.xM, r.s.yM);
            fp(r).avoiderOn(r.ctx.tS);
            r.step();
        }
        assertSame(ForcedPark.State.RETARGET, fp(r).state());
        assertTrue(until(r, ForcedPark.State.DRIVING, 2.0));
        assertEquals("the spot is not blocked", spot, fp(r).spot());
    }

    /** Track robot 0.6 m east of the rig, as {@code robotsAt} reads it. */
    private static WorldView robotEast(TeleOpRig r) {
        double rx = r.s.xM + 0.6;
        double ry = r.s.yM;
        return (WorldView) java.lang.reflect.Proxy.newProxyInstance(WorldView.class.getClassLoader(),
                new Class<?>[] {WorldView.class}, (p, m, a) -> m.getName().equals("robotCount") ? (Object) 1
                        : m.getName().equals("robotXM") ? (Object) rx : (Object) ry);
    }

    @Test
    public void steppingAroundTriesTheOtherSideThenGivesTheSpotUp() {
        TeleOpRig r = endgame(new TeleOpRig(), 20.0);
        // a long way out with the lift up, so the takeover leaves time for every try
        r.pose(3.0, 0.4, 0.0);
        r.s.sup.lift = SuperState.Lift.UP;
        r.s.sup.liftM = QbConfig.Lift.TRAVEL_M;
        assertTrue(until(r, ForcedPark.State.DRIVING, 20.0));
        int spot = fp(r).spot();
        WorldView w = robotEast(r);
        // we never move (a wall or a second robot on that side): each step's side, from its sideways command
        StringBuilder sides = new StringBuilder();
        int inStep = 0;
        double end = r.ctx.tS + 12.0;
        while (r.ctx.tS < end && fp(r).spot() == spot) {
            fp(r).robotsAt(w, r.s.xM, r.s.yM);
            fp(r).avoiderOn(r.ctx.tS);
            r.step();
            inStep = fp(r).state() == ForcedPark.State.RETARGET ? inStep + 1 : 0;
            if (inStep == 3) {
                // a step leans away from the robot (west); the back-off of a blocked spot drives east, from the spot
                sides.append(fp(r).forward() > 0 ? 'B' : fp(r).left() > 0 ? 'L' : 'R');
            }
        }
        assertTrue("two tries, the other side, then blocked: " + sides, sides.toString().matches("(LLR|RRL)B"));
    }

    @Test
    public void aRobotNoLongerReportedDoesNotAdvanceTheTakeover() {
        TeleOpRig r = endgame(new TeleOpRig(), 30.0);
        r.step();
        double free = fp(r).tParkS();
        fp(r).robotsAt(robotEast(r), r.s.xM, r.s.yM);
        r.step();
        assertEquals(free + ForcedPark.AROUND_S, fp(r).tParkS(), 1e-6);
        r.step();
        assertEquals("nobody reports any more", free, fp(r).tParkS(), 1e-6);
    }

    /** Each loop reports the robot on every spot once per entry of {@code kinds} (true: an opponent), in that order. */
    private static void neverPushed(boolean[] first, boolean[] later) {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        double end = r.ctx.tS + 12.0;
        int loops = 0;
        while (r.ctx.tS < end) {
            boolean[] kinds = fp(r).active() && ++loops > 5 ? later : first;
            for (int k = 0; k < kinds.length; k++) {
                for (int spot = 0; spot < ParkSpots.COUNT; spot++) {
                    fp(r).spotTaken(spot, PARTNER_X + 0.1 * k, ZONE_MID_Y, kinds[k], r.s, r.ctx.tS);
                }
            }
            r.step();
            assertTrue("pushing an opponent", fp(r).state() != ForcedPark.State.PUSHING);
            if (fp(r).state() == ForcedPark.State.DRIVING) {
                assertTrue("beside it, not into it: " + fp(r).goalY(), Math.abs(fp(r).goalY() - ZONE_MID_Y) > 0.6);
            }
        }
        assertTrue(loops > 5);
    }

    @Test
    public void anOpponentSeenAlsoAsUnknownIsNotPushed() {
        neverPushed(new boolean[] {true, false}, new boolean[] {true, false});
    }

    @Test
    public void anUnknownTrackReportedBeforeTheOpponentIsNotPushed() {
        neverPushed(new boolean[] {false, true}, new boolean[] {false, true});
    }

    @Test
    public void anOpponentWhoseTrackDropsOutIsStillNotPushed() {
        neverPushed(new boolean[] {true, false}, new boolean[] {false});
    }

    @Test
    public void aStallRetargetsAndMarksTheSpotBlocked() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        assertTrue(until(r, ForcedPark.State.DRIVING, 12.0));
        int spot = fp(r).spot();
        // the robot does not move (a robot in the way): stalled 0.3 s after it starts pushing
        double pushS = pushUntilRetarget(r);
        assertTrue(pushS >= ForcedPark.STALL_S - TeleOpRig.DT && pushS <= ForcedPark.STALL_S + TeleOpRig.DT);
        assertTrue(fp(r).retargetEvent());
        assertTrue(until(r, ForcedPark.State.DRIVING, 2.0));
        assertTrue("the next spot is another one", fp(r).spot() != spot);
    }

    @Test
    public void aSpotTakenFarOutRetargetsToAnotherSpot() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        assertTrue(until(r, ForcedPark.State.DRIVING, 12.0));
        int spot = fp(r).spot();
        fp(r).spotTaken(spot, fp(r).goalX(), fp(r).goalY(), false, r.s, r.ctx.tS);
        assertSame(ForcedPark.State.RETARGET, fp(r).state());
        assertTrue(until(r, ForcedPark.State.DRIVING, 2.0));
        assertTrue("another spot in the zone", fp(r).spot() != spot && fp(r).spot() != ParkSpotChooser.NONE);
        // another spot reported taken is only marked: the drive goes on
        int other = fp(r).spot() == ParkSpots.LOW ? ParkSpots.HIGH : ParkSpots.LOW;
        fp(r).spotTaken(other, fp(r).goalX(), fp(r).goalY(), false, r.s, r.ctx.tS);
        assertSame(ForcedPark.State.DRIVING, fp(r).state());
    }

    @Test
    public void withTheAvoiderOnAStallBesideTheSpotInTheZoneHolds() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        assertTrue(until(r, ForcedPark.State.DRIVING, 12.0));
        ForcedPark f = fp(r);
        // partly in the zone, short of the spot, and not moving (the avoider holds us beside a robot)
        double mid = 0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M);
        double y = f.goalY() + (f.goalY() < mid ? 0.15 : -0.15);   // along the wall, toward the zone's middle
        r.pose(f.goalX(), y, f.goalHeading());
        assertTrue(ParkSpots.partlyInZone(Alliance.RED, f.goalX(), y));
        for (int i = 0; i < 50; i++) {
            f.avoiderOn(r.ctx.tS);
            r.step();
            assertSame("held, not backed out of the zone", ForcedPark.State.DRIVING, f.state());
        }
        // the avoider off (any other mode): the stall re-targets as before
        assertTrue(until(r, ForcedPark.State.RETARGET, 1.0));
    }

    /** Steps a stalled robot until RETARGET; returns how long it pushed (commanded at least STALL_POWER). */
    private static double pushUntilRetarget(TeleOpRig r) {
        double pushS = 0;
        for (int i = 0; i < 100; i++) {
            r.step();
            if (fp(r).state() == ForcedPark.State.RETARGET) {
                return pushS + TeleOpRig.DT;
            }
            if (Math.hypot(fp(r).forward(), fp(r).left()) >= ForcedPark.STALL_POWER) {
                pushS += TeleOpRig.DT;
            }
        }
        throw new AssertionError("no RETARGET");
    }

    @Test
    public void parkedWhenSettledOnTheSpotAndFireAllowedAgain() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        assertTrue(until(r, ForcedPark.State.DRIVING, 12.0));
        ForcedPark f = fp(r);
        r.pose(f.goalX(), f.goalY(), f.goalHeading());
        assertTrue(until(r, ForcedPark.State.PARKED, 1.0));
        Requests q = r.step();
        assertTrue(q.parkedAtSpot);
        assertSame(Goal.PARK, q.goal());
        assertFalse("PARK no longer holds fire once parked", q.fireHeld());
        // bumped out: drives back
        r.pose(f.goalX() + 0.2, f.goalY(), f.goalHeading());
        r.step();
        assertSame(ForcedPark.State.DRIVING, f.state());
    }

    /** Nearly parked and standing: the sticks come back only to a robot that is not in the zone yet. */
    @Test
    public void trustLostWhileStandingInTheZoneStaysParked() {
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        assertTrue(until(r, ForcedPark.State.DRIVING, 12.0));
        ForcedPark f = fp(r);
        r.pose(f.goalX() + 0.06, f.goalY(), f.goalHeading());
        r.s.loc.trust = Trust.LOST;
        r.step();
        assertSame(ForcedPark.State.PARKED, f.state());
        assertTrue(f.active());
        assertEquals(0.0, Math.hypot(f.forward(), f.left()), 0.0);
        // not there yet: as before
        TeleOpRig far = endgame(new TeleOpRig(), 12.0);
        assertTrue(until(far, ForcedPark.State.DRIVING, 12.0));
        far.s.loc.trust = Trust.LOST;
        far.step();
        assertSame(ForcedPark.State.UNAVAILABLE, fp(far).state());
    }

    @Test
    public void trustLostDisableAndCancelGiveTheCueOnly() {
        // trust LOST at the takeover: UNAVAILABLE, nothing drives
        TeleOpRig r = endgame(new TeleOpRig(), 12.0);
        r.s.loc.trust = Trust.LOST;
        assertTrue(until(r, ForcedPark.State.UNAVAILABLE, 12.0));
        assertFalse(fp(r).active());
        assertTrue(fp(r).line().toString().contains("position unknown"));
        r.step();
        assertFalse(r.s.requests.forcedParkActive());
        // it re-arms when the pose returns and a park still fits
        r.pose(X0, Y0, 0);
        r.step();
        assertTrue(fp(r).active());

        // DISABLE_FORCED_PARK: OFF, but the cues still fire
        TestView v = new TestView().setBoolean("Pit.DISABLE_FORCED_PARK", true);
        TeleOpRig d = endgame(new TeleOpRig(Bindings.OpMode.QB_TELEOP, v), 12.0);
        boolean parkNow = false;
        while (d.ctx.tS < fp(d).teleEndS() - 1.0) {
            d.step();
            parkNow |= fp(d).parkNowEvent();
            assertFalse(fp(d).active());
            assertFalse(d.s.requests.forcedParkActive());
        }
        assertTrue(parkNow);

        // the gamepad 2 View cancel (held 1 s after 1:00): OFF, cue only
        TeleOpRig c = endgame(new TeleOpRig(), 30.0);
        c.hold(1, GamepadInputs.BACK).run(1.06);
        assertTrue(fp(c).cancelled());
        assertSame(Feedback.Cue.PARK_CANCELLED, c.prog.feedback().lastCue(1));
        c.releaseAll();
        boolean cue = false;
        while (c.ctx.tS < fp(c).teleEndS() - 1.0) {
            c.step();
            cue |= fp(c).parkNowEvent();
            assertFalse(fp(c).active());
        }
        assertTrue(cue);
    }

    @Test
    public void qbManualTeleOpNeverDrivesItself() {
        TeleOpRig m = endgame(new TeleOpRig(Bindings.OpMode.QB_MANUAL_TELEOP, new TestView()), 12.0);
        while (m.ctx.tS < fp(m).teleEndS() - 1.0) {
            m.step();
            assertFalse(fp(m).active());
            assertFalse(m.s.requests.forcedParkActive());
            assertEquals(0.0, m.maxPower(), 0);
        }
        // the match TeleOp parks with no switch set
        assertTrue(until(endgame(new TeleOpRig(), 12.0), ForcedPark.State.DRIVING, 12.0));
    }

    @Test
    public void theCancelIsRefusedBeforeOneMinute() {
        TeleOpRig r = endgame(new TeleOpRig(), 90.0);
        r.hold(1, GamepadInputs.BACK).run(1.06);
        assertFalse(fp(r).cancelled());
    }

    @Test
    public void intakeOffAtPointSixEveryOutputZeroAtPointThreeAtRestByZero() {
        TeleOpRig r = endgame(new TeleOpRig(), 3.0);
        ForcedPark f = fp(r);
        r.hold(0, GamepadInputs.RIGHT_BUMPER | GamepadInputs.Y).sticks(1, 0, 0);
        boolean sawIntakeCut = false;
        boolean sawStop = false;
        while (r.ctx.tS < f.teleEndS() + 0.2) {
            Requests q = r.step();
            double left = f.teleEndS() - r.ctx.tS;
            if (left <= ForcedPark.INTAKE_CUT_S && left > ShotRules.END_STOP_MARGIN_S) {
                sawIntakeCut = true;
                assertFalse("no COLLECT", q.goal() == Goal.COLLECT);
                assertFalse("no indexer reverse", q.jamIndexer);
                assertTrue(q.holdFire);
            }
            if (left <= ShotRules.END_STOP_MARGIN_S) {
                sawStop = true;
                assertSame(Goal.IDLE, q.goal());
                assertSame(Requests.Source.RULE, q.goalSource());
                assertEquals(0.0, r.maxPower(), 0);
                assertSame(ForcedPark.State.STOPPED, f.state());
            }
        }
        assertTrue(sawIntakeCut);
        assertTrue(sawStop);
    }

    @Test
    public void theSpotPick() {
        TestView v = new TestView();
        ParkSpotChooser c = new ParkSpotChooser(new ParkTimer(new AccelCaps(v)));
        double x = 0.35;
        double y = 2.0;
        // nearest from below the zone: Plow
        int s = c.choose(Alliance.RED, x, y, 0, 0, 0, 0, false, false, false, -1, 0);
        assertEquals(ParkSpots.LOW, s);
        // a picked target wins if free
        assertEquals(ParkSpots.HIGH, c.choose(Alliance.RED, x, y, 0, 0, 0, 0, false, false, false, ParkSpots.HIGH, 0));
        // a spot blocked in the last 3 s is skipped, picked or not
        c.markBlocked(ParkSpots.LOW, 0.0);
        assertEquals(ParkSpots.MID, c.choose(Alliance.RED, x, y, 0, 0, 0, 0, false, false, false, ParkSpots.LOW, 0));
        c.markBlocked(ParkSpots.MID, 0.0);
        assertEquals(ParkSpots.HIGH, c.choose(Alliance.RED, x, y, 0, 0, 0, 0, false, false, false, -1, 1.0));
        // the block expires after 3 s
        c.markBlocked(ParkSpots.HIGH, 3.0);
        assertEquals(ParkSpots.LOW, c.choose(Alliance.RED, x, y, 0, 0, 0, 0, false, false, false, -1, 3.5));
        // every spot blocked: NONE (the forced park drives to the fallback)
        c.markBlocked(ParkSpots.LOW, 4.0);
        c.markBlocked(ParkSpots.MID, 4.0);
        c.markBlocked(ParkSpots.HIGH, 4.0);
        assertEquals(ParkSpotChooser.NONE, c.choose(Alliance.RED, x, y, 0, 0, 0, 0, false, false, false, -1, 4.5));
    }

    @Test
    public void theChoiceHasFivePercentHysteresis() {
        TestView v = new TestView();
        ParkSpotChooser c = new ParkSpotChooser(new ParkTimer(new AccelCaps(v)));
        double[] lo = new double[3];
        double[] mid = new double[3];
        ParkSpots.pose(Alliance.RED, ParkSpots.LOW, 0, lo);
        ParkSpots.pose(Alliance.RED, ParkSpots.MID, 0, mid);
        double x = lo[0] + 0.8;
        double yHalf = 0.5 * (lo[1] + mid[1]);
        c.choose(Alliance.RED, x, yHalf - 0.05, 0, 0, 0, 0, false, false, false, -1, 0);
        assertEquals(ParkSpots.LOW, c.spot());
        // just past the midpoint: the new best is not 5 % better, so the choice stays
        c.choose(Alliance.RED, x, yHalf + 0.01, 0, 0, 0, 0, false, false, false, -1, 0);
        assertEquals(ParkSpots.LOW, c.spot());
        c.choose(Alliance.RED, x, mid[1], 0, 0, 0, 0, false, false, false, -1, 0);
        assertEquals(ParkSpots.MID, c.spot());
    }
}
