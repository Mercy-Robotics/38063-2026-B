package org.firstinspires.ftc.teamcode.sim.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimChassis;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.FieldBalls;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.junit.Test;

/** Our chassis in contact: pushes reach the Pinpoint and the IMU, walls and the HIVE hold, and the referee hears of it. */
public class ArenaContactTest {
    static final double H = 0.002;

    /** Drives our chassis at a field velocity for {@code seconds} (a stand-in for the wheels, re-set every step). */
    static void push(SimWorld w, double vx, double vy, double seconds) {
        int n = (int) Math.round(seconds / H);
        for (int i = 0; i < n; i++) {
            SimChassis c = w.chassis;
            c.vxMps = vx;
            c.vyMps = vy;
            c.omegaRadPerS = 0.0;
            w.advanceToNs(w.nowNs() + 2_000_000L);
        }
    }

    @Test
    public void aPushMovesUsAndThePinpointAndImuSeeIt() {
        MatchRunner r = new MatchRunner(new SimWorld.Options().seed(11).start(1.2, 1.0, 0.0), SimTiming.Mode.CHARGED,
                KineticPort.NONE, null);
        Arena a = Arena.attach(r.world);
        // an opponent drives into our left side, off center, for 1.5 s
        SimAgent opp = a.add(false, false, 1.25, 1.75, 0.0, Scripted.of(new double[][]{{0.2, 1.25, 1.75, 0.0}, {1.7, 1.25, 0.9, 0.0}}));
        r.loops(5);
        Inputs in = r.robot.inputs();
        double ox0 = in.odometry.xMm;
        double oy0 = in.odometry.yMm;
        double yaw0 = in.imu.yawRad;
        double tx0 = r.world.chassis.xM;
        double ty0 = r.world.chassis.yM;
        double th0 = r.world.chassis.headingRad;
        while (r.world.nowS() < 3.0) { // the push ends at 1.7 s; everything settles
            r.loop();
        }
        double truthMove = Math.hypot(r.world.chassis.xM - tx0, r.world.chassis.yM - ty0);
        double odoMove = Math.hypot(in.odometry.xMm - ox0, in.odometry.yMm - oy0) / 1000.0;
        double truthTurn = r.world.chassis.headingRad - th0;
        double imuTurn = in.imu.yawRad - yaw0;
        assertTrue("the push moved us: " + truthMove, truthMove > 0.05);
        assertTrue("the chassis got contact changes", r.world.chassis.contactApplied > 0);
        assertEquals("the Pinpoint saw the push", truthMove, odoMove, 0.03);
        assertEquals("the IMU saw the turn", truthTurn, Steer.wrap(imuTurn), 0.03);
        assertTrue("we stayed in front of it (no tunneling)",
                opp.yM - r.world.chassis.yM > a.chassisHalfM + opp.halfSideM - 0.01);
    }

    @Test
    public void aBallPinnedOnTheWallPushesUsBackAndNeverSinksInOrJumps() {
        SimWorld w = new SimWorld(new SimWorld.Options().seed(5).spread(false).balls(true).start(0.45, 0.7, 0.0));
        Arena a = Arena.attach(w);
        Ball b = w.balls().spawn(Ball.POLLEN, Alliance.RED, SimTruth.wall[0] + 0.036, 0.7);
        double most = 0.0;
        double x = b.x;
        double y = b.y;
        push(w, -0.5, 0.0, 0.18);
        for (int i = 0; i < 500; i++) {
            w.advanceToNs(w.nowNs() + 2_000_000L);
            double gap = w.chassis.xM - a.chassisHalfM - SimTruth.wall[0];
            most = Math.max(most, 2.0 * b.radius() - gap);
            assertTrue("jumps " + Math.hypot(b.x - x, b.y - y), Math.hypot(b.x - x, b.y - y) < (SimTruth.SQUEEZE_MPS + 0.5) * H + 0.001);
            assertTrue("in the wall: " + b.x, b.x > SimTruth.wall[0] + b.radius() - 0.002);
            x = b.x;
            y = b.y;
        }
        assertTrue("we touched it: " + most, most > 0.0005);
        assertTrue("squash " + most, most < 0.015);
        assertTrue("it holds us off: " + w.chassis.xM,
                w.chassis.xM - a.chassisHalfM - SimTruth.wall[0] > 2.0 * b.radius() - 0.003);
    }

    @Test
    public void theIntakeTakesTheGardenRowOffTheWall() {
        for (double y : new double[] {0.265, 0.27, 0.275}) {
            SimWorld w = new SimWorld(new SimWorld.Options().seed(5).spread(false).balls(true).start(0.75, y, Math.PI));
            Arena.attach(w);
            FieldBalls.garden(w.balls(), Alliance.RED);
            w.runIntake(1.0, 0.5);
            for (int i = 0; i < 1000; i++) {
                // the wheels' grip, not a set speed: a pinned ball can stop us
                push(w, Math.max(-0.5, w.chassis.vxMps - 4.0 * H), 0.0, H);
            }
            assertEquals("taken with our middle at y " + y + ", stopped at x " + w.chassis.xM, 4, w.balls().path().count());
        }
    }

    @Test
    public void theWallAndTheHiveBaseStopUsAndTheHiveFlagsG417() {
        SimWorld w = new SimWorld(new SimWorld.Options().seed(5).spread(false).balls(true).start(0.6, 1.0, 0.0));
        Arena a = Arena.attach(w);
        push(w, -1.0, 0.0, 1.0);
        assertTrue("held off the red wall: " + w.chassis.xM, w.chassis.xM > a.chassisHalfM - 0.004);
        // into the HIVE's red-side foot bar
        push(w, 0.0, 1.0, 0.0);
        w.chassis.place(0.85, 1.83, 0.0);
        push(w, 1.0, 0.0, 1.0);
        double barX = 3.6576 / 2.0 - (1.256284 / 2.0 - 0.0508 / 2.0) - 0.0254;
        assertTrue("stopped at the foot bar: " + w.chassis.xM, w.chassis.xM < barX - a.chassisHalfM + 0.004);
        assertTrue(a.hiveContactSteps > 0);
        push(w, 0.0, 0.0, 0.01);
        assertTrue("G417 from the contact", w.balls().referee().fouls(Referee.Rule.G417) >= 1);
    }

    @Test
    public void aRamIntoAnOpponentFlagsG420ButNotIntoThePartner() {
        SimWorld w = new SimWorld(new SimWorld.Options().seed(6).spread(false).balls(true).start(1.0, 1.0, 0.0));
        Arena a = Arena.attach(w);
        a.add(false, false, 1.8, 1.0, 0.0, AgentPolicy.STATIONARY);
        push(w, 1.6, 0.0, 0.6);
        assertTrue("a ram: " + a.rams, a.rams >= 1);
        assertEquals(1, w.balls().referee().fouls(Referee.Rule.G420));

        SimWorld w2 = new SimWorld(new SimWorld.Options().seed(6).spread(false).balls(true).start(1.0, 1.0, 0.0));
        Arena a2 = Arena.attach(w2);
        a2.add(true, true, 1.8, 1.0, 0.0, AgentPolicy.STATIONARY);
        push(w2, 1.6, 0.0, 0.6);
        assertEquals("a partner hit is no G420", 0, w2.balls().referee().fouls(Referee.Rule.G420));
        assertTrue(a2.partnerContactS > 0.0);
    }

    @Test
    public void aPinPastThreeSecondsFlagsG421WithTheMajorEveryThreeSeconds() {
        SimWorld w = new SimWorld(new SimWorld.Options().seed(7).spread(false).balls(true).start(0.94, 1.0, 0.0));
        Arena a = Arena.attach(w);
        // an opponent against the audience wall; we hold it there
        SimAgent opp = a.add(false, false, 0.94, 0.2296, 0.0, AgentPolicy.STATIONARY);
        push(w, 0.0, -0.4, 2.0);
        assertTrue("touching", a.touchingUs(opp));
        assertTrue("a PIN is timed", a.pinOnThem(opp).active());
        assertEquals("not yet over", 0, w.balls().referee().fouls(Referee.Rule.G421));
        push(w, 0.0, -0.4, 5.0);
        assertEquals("one PIN episode over the limit", 1, w.balls().referee().fouls(Referee.Rule.G421));
        assertTrue("the MAJOR every 3 s: " + a.pinMajors(), a.pinMajors() >= 2);
        assertTrue(w.balls().referee().pinMajors >= 2);
        // we back off 2 ft and wait 3 s: the PIN ends
        push(w, 0.0, 0.8, 1.0);
        push(w, 0.0, 0.0, 3.2);
        assertTrue("released", !a.pinOnThem(opp).active());
    }
}
