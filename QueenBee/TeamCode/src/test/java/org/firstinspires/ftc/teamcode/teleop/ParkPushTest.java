package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.junit.Test;

/** The forced park beside a robot in our LOADING ZONE, on a robot that moves as commanded, less friction. RED frame. */
public class ParkPushTest {
    private static final double MID =
            0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M);
    private static final double PARTNER_X = 0.2286;
    /** Friction eats this much power, about as on the sim chassis. */
    private static final double DEAD_POWER = 0.05;
    private static final double TOUCH_M = 0.2286 + StaticKeepOuts.HALF_SIDE_M;

    /** Our robot, and a partner that stands still, slides when touched, or does not move at all. */
    private static final class Field {
        final TeleOpRig r = new TeleOpRig();
        final ForcedPark f = r.intent().forcedPark();
        double partnerY;
        boolean slides = true;
        double touchedMps;
        double pushedS;
        double mostPower;

        Field(double x, double y, double partnerY) {
            this.partnerY = partnerY;
            r.pose(x, y, 0.0).play().step();
            f.start(r.ctx.tS + 12.0 - ForcedPark.TELE_LENGTH_S);
        }

        void look() {
            for (int k = 0; k < ParkSpots.COUNT; k++) {
                f.spotTaken(k, PARTNER_X, partnerY, false, r.s, r.ctx.tS);
            }
        }

        void step() {
            double power = Math.hypot(f.forward(), f.left());
            double v = power > 0.0 ? AccelCaps.FULL_POWER_SPEED_MPS * Math.max(0.0, power - DEAD_POWER) / power : 0.0;
            double c = Math.cos(r.s.headingRad);
            double sn = Math.sin(r.s.headingRad);
            double vx = (c * f.forward() - sn * f.left()) * v;
            double vy = (sn * f.forward() + c * f.left()) * v;
            double y = r.s.yM + vy * TeleOpRig.DT;
            double x = r.s.xM + vx * TeleOpRig.DT;
            if (Math.abs(x - PARTNER_X) < TOUCH_M && Math.abs(y - partnerY) < TOUCH_M) {
                boolean pushing = f.state() == ForcedPark.State.PUSHING;
                assertTrue("touched only by the push: " + f.state(), pushing
                        || f.state() == ForcedPark.State.PARKED && Math.hypot(f.forward(), f.left()) < 0.1);
                double side = Math.signum(r.s.yM - partnerY);
                if (slides || pushedS == 0.0) {
                    touchedMps = Math.max(touchedMps, Math.abs(vy));
                }
                pushedS += pushing ? TeleOpRig.DT : 0.0;
                if (slides) {
                    partnerY = y - side * TOUCH_M;
                } else {
                    y = partnerY + side * TOUCH_M;
                }
            }
            double turn = f.turn() * 4.0;
            double h = r.s.headingRad + turn * TeleOpRig.DT;
            vy = (y - r.s.yM) / TeleOpRig.DT;
            r.pose(x, y, h);
            r.s.vxMPerS = vx;
            r.s.vyMPerS = vy;
            r.step();
            if (f.state() == ForcedPark.State.PUSHING) {
                mostPower = Math.max(mostPower, Math.hypot(f.forward(), f.left()));
            }
        }

        /** To the end; the partner is seen until {@code lookS} from now. */
        Field play(double lookS) {
            double until = r.ctx.tS + lookS;
            while (r.ctx.tS < f.teleEndS()) {
                if (r.ctx.tS < until) {
                    look();
                }
                step();
            }
            assertSame(ForcedPark.State.STOPPED, f.state());
            assertEquals(0.0, r.maxPower(), 0.0);
            assertTrue("parked", ParkSpots.partlyInZone(Alliance.RED, r.s.xM, r.s.yM));
            assertTrue("gentle: " + touchedMps, touchedMps <= 0.3);
            assertTrue("power: " + mostPower, mostPower <= ParkPush.PUSH_MAX_POWER + 1e-9);
            return this;
        }

        boolean low() {
            return r.s.yM < partnerY;
        }
    }

    private static double spotY(int spot) {
        double[] p = new double[3];
        ParkSpots.pose(Alliance.RED, spot, 0, p);
        return p[1];
    }

    @Test
    public void itTakesTheRoomierSideAndPushesOnlyAsFarAsItNeeds() {
        for (int side = -1; side <= 1; side += 2) {
            Field g = new Field(1.6, side > 0 ? 3.0 : 0.8, MID + side * 0.07).play(99.0);
            assertEquals("partner " + side, side > 0, g.low());
            double spot = spotY(side > 0 ? ParkSpots.LOW : ParkSpots.HIGH);
            assertEquals(spot, g.r.s.yM, 0.03);
            assertTrue("pushed", g.pushedS > 0.0);
            assertTrue("no farther than our footprint needs", Math.abs(g.partnerY - spot) <= TOUCH_M + 1e-6);
        }
    }

    @Test
    public void aTieGoesToTheNearerSideAndTheChoiceStays() {
        assertTrue(new Field(1.0, MID - 0.5, MID).play(99.0).low());
        assertFalse(new Field(1.0, MID + 0.5, MID).play(99.0).low());
        ParkPush p = new ParkPush();
        TeleOpRig r = new TeleOpRig().pose(1.0, MID - 0.3, 0.0);
        p.plan(Alliance.RED, PARTNER_X, MID, r.s);
        assertEquals(spotY(ParkSpots.LOW), p.goalY(), 1e-9);
        // we cross to the other side, and the look wobbles
        r.pose(1.0, MID + 0.3, 0.0);
        p.plan(Alliance.RED, PARTNER_X, MID - 0.05, r.s);
        assertEquals(spotY(ParkSpots.LOW), p.goalY(), 1e-9);
        p.plan(Alliance.RED, PARTNER_X, MID - 0.08, r.s);
        assertEquals("clearly roomier", spotY(ParkSpots.HIGH), p.goalY(), 1e-9);
    }

    @Test
    public void aPartnerThatDoesNotMoveEndsThePushWhereItGot() {
        Field g = new Field(1.6, 1.0, MID);
        g.slides = false;
        g.play(99.0);
        assertEquals(MID, g.partnerY, 0.0);
        assertEquals("against the partner", TOUCH_M, Math.abs(g.r.s.yM - MID), 0.02);
        assertTrue("stopped pushing: " + g.pushedS, g.pushedS <= ParkPush.NO_PROGRESS_S + 0.3);
    }

    @Test
    public void aPartnerThatLeavesOrLeavesRoomIsNeverTouched() {
        Field left = new Field(1.6, 1.0, MID);
        while (left.f.state() != ForcedPark.State.DRIVING) {
            left.look();
            left.step();
        }
        left.partnerY = 0.4;
        left.play(0.0);
        assertEquals(0.0, left.pushedS, 0.0);
        Field room = new Field(1.6, 1.0, MID + 0.2);
        room.play(99.0);
        assertEquals(0.0, room.pushedS, 0.0);
        assertEquals(spotY(ParkSpots.LOW), room.r.s.yM, 0.04);
    }

    @Test
    public void aPartnerThatMovesOverOnTheWayIsPassedOnTheOtherSide() {
        Field g = new Field(2.6, 1.2, MID + 0.08);
        while (g.f.state() != ForcedPark.State.DRIVING) {
            g.look();
            g.step();
        }
        assertEquals(spotY(ParkSpots.LOW), g.f.goalY(), 1e-9);
        g.partnerY = MID - 0.18;
        g.play(99.0);
        assertFalse(g.low());
        assertTrue("not dragged along: " + g.partnerY, g.partnerY > MID - 0.22);
    }

    /** Pushes until the partner is touched. */
    private static Field touching() {
        Field g = new Field(1.6, 1.0, MID);
        while (g.pushedS == 0.0) {
            assertTrue("no push", g.r.ctx.tS < g.f.teleEndS());
            g.look();
            g.step();
        }
        return g;
    }

    @Test
    public void aRobotThatTurnsOutToBeAnOpponentIsLetGo() {
        Field g = touching();
        g.f.spotTaken(ParkSpots.MID, PARTNER_X, g.partnerY, true, g.r.s, g.r.ctx.tS);
        g.r.step();
        assertSame(ForcedPark.State.DRIVING, g.f.state());
        double side = Math.signum(g.r.s.yM - g.partnerY);
        assertTrue("away from it", side * (g.f.goalY() - g.r.s.yM) > 0.0);
    }

    @Test
    public void afterThePushItHoldsNoHarderThanItPushed() {
        Field g = touching();
        while (g.f.state() == ForcedPark.State.PUSHING) {
            g.step();
        }
        assertSame(ForcedPark.State.PARKED, g.f.state());
        // the partner drives back and shoves us out
        g.r.pose(g.r.s.xM, g.r.s.yM - 0.3, 0.0);
        for (int i = 0; i < 25; i++) {
            g.r.step();
            assertTrue(Math.hypot(g.f.forward(), g.f.left()) <= ParkPush.HOLD_POWER + 1e-9);
        }
    }

    @Test
    public void anUnknownSpeedNeverPushes() {
        ParkPush p = new ParkPush();
        TeleOpRig r = new TeleOpRig().pose(0.35, MID - 0.6, 0.0);
        p.plan(Alliance.RED, PARTNER_X, MID, r.s);
        p.begin();
        r.s.vyMPerS = Double.NaN;
        p.step(r.s, 0.02);
        assertEquals(0.0, p.powerY(), 0.0);
    }

    @Test
    public void blueIsRedTurnedHalfATurn() {
        ParkPush red = new ParkPush();
        ParkPush blue = new ParkPush();
        TeleOpRig r = new TeleOpRig().pose(1.0, 2.0, 0.1);
        TeleOpRig b = new TeleOpRig().pose(FieldFrames.SIZE_M - 1.0, FieldFrames.SIZE_M - 2.0, 0.1 + Math.PI);
        red.plan(Alliance.RED, PARTNER_X, MID, r.s);
        blue.plan(Alliance.BLUE, FieldFrames.SIZE_M - PARTNER_X, FieldFrames.SIZE_M - MID, b.s);
        assertEquals(red.nextLeg(r.s), blue.nextLeg(b.s));
        assertEquals(red.leg(), blue.leg());
        assertEquals(FieldFrames.SIZE_M - red.wayX(), blue.wayX(), 1e-9);
        assertEquals(FieldFrames.SIZE_M - red.wayY(), blue.wayY(), 1e-9);
        assertEquals(FieldFrames.SIZE_M - red.goalY(), blue.goalY(), 1e-9);
        assertEquals(0.0, FieldFrames.wrapRad(blue.goalH() - red.goalH() - Math.PI), 1e-9);
        red.begin();
        blue.begin();
        red.step(r.s, 0.02);
        blue.step(b.s, 0.02);
        assertEquals(-red.powerY(), blue.powerY(), 1e-9);
        assertEquals(-red.powerX(), blue.powerX(), 1e-9);
    }
}
