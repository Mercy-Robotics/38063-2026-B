package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;
import org.firstinspires.ftc.teamcode.sim.shot.TruthFlight;
import org.firstinspires.ftc.teamcode.sim.world.Arena;
import org.junit.Test;

/**
 * Physical mode: rolling loss, wall and HIVE-leg bounces, and momentum between balls; off, the fixed slide is
 * unchanged.
 */
public class BallRollTest {
    static final double H = 0.002;

    static BallWorld physical() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        r.x = 3.2;     // far from every test ball
        r.y = 3.2;
        BallWorld w = new BallWorld(5L, r, SimWorld.hivesForTest(true, false), Alliance.RED,
                ShotTruthWorld.Kind.NOMINAL, false);
        w.physical = true;
        return w;
    }

    static void run(BallWorld w, double seconds) {
        long t = 0;
        int n = (int) Math.round(seconds / H);
        for (int i = 0; i < n; i++) {
            t += 2_000_000L;
            w.step(H, t);
        }
    }

    /** Closed form: dv/dt = -(a + c v^2) from v0 to rest. */
    static double stopDistance(double v0, ShotTruthWorld truth) {
        double a = truth.crrTile * BallWorld.G;
        double c = new TruthFlight().ball(truth.newBall(0, new ShotTruthWorld.Ball()), truth.rhoKgM3, 9.8).dragPerM() / (1.0 + SimTruth.BALL_K[0]);
        return Math.log(1.0 + c * v0 * v0 / a) / (2.0 * c);
    }

    @Test
    public void aRollingBallStopsWhereRollingResistanceSays() {
        BallWorld w = physical();
        Ball b = w.spawn(Ball.POLLEN, Alliance.RED, 0.5, 1.0);
        b.vx = 0.6;
        b.ux = b.vx;     // already rolling
        run(w, 6.0);
        double want = stopDistance(0.6, w.truth());
        assertEquals("at rest", 0.0, Math.hypot(b.vx, b.vy), 0.0);
        assertEquals("stop distance " + want, want, b.x - 0.5, 0.02 * want);
        assertEquals("straight", 1.0, b.y, 1e-12);
    }

    @Test
    public void theOldSlideIsUnchangedWithThePhysicalModeOff() {
        BallWorld w = physical();
        w.physical = false;
        Ball b = w.spawn(Ball.POLLEN, Alliance.RED, 0.5, 1.0);
        b.vx = 1.2;
        run(w, 4.0);
        double want = 1.2 * 1.2 / (2.0 * BallWorld.ROLL_DECEL);
        assertEquals(want, b.x - 0.5, 0.01);
    }

    @Test
    public void aBallBouncesOffTheWall() {
        BallWorld w = physical();
        Ball b = w.spawn(Ball.NECTAR, Alliance.BLUE, 0.3, 1.5);
        b.vx = -1.0;
        b.vy = 0.5;
        b.ux = b.vx;
        b.uy = b.vy;
        boolean bounced = false;
        double vxAfter = 0.0;
        double vyBefore = 0.0;
        long t = 0;
        for (int i = 0; i < 400 && !bounced; i++) {
            double vyPrev = b.vy;
            t += 2_000_000L;
            w.step(H, t);
            if (b.vx > 0.0) {
                bounced = true;
                vxAfter = b.vx;
                vyBefore = vyPrev;
            }
        }
        assertTrue("it bounced", bounced);
        assertTrue("it stays in the field", b.x >= b.radius() - 1e-12);
        double speedIn = 1.0;   // about: the roll loss before the wall is small
        assertTrue("the wall restitution: " + vxAfter, vxAfter < w.truth().corPlastic * speedIn
                && vxAfter > w.truth().corPlastic * speedIn * 0.7);
        double grip = w.truth().muWall * (1.0 + w.truth().corPlastic) * speedIn;
        assertTrue("the wall's friction slows it, no more than it can: " + b.vy, b.vy < vyBefore && b.vy > vyBefore - grip);
    }

    @Test
    public void twoBallsExchangeMomentum() {
        SimWorld world = new SimWorld(new SimWorld.Options().seed(3).spread(false).balls(true)
                .start(3.2, 3.2, 0.0));
        Arena.attach(world);
        BallWorld w = world.balls();
        Ball a = w.spawn(Ball.POLLEN, Alliance.RED, 0.6, 2.8);
        Ball b = w.spawn(Ball.POLLEN, Alliance.RED, 0.9, 2.8);
        a.vx = 1.2;
        a.ux = a.vx;
        double p0 = a.massKg() * a.vx;
        long t = world.nowNs();
        boolean hit = false;
        double pAfter = 0.0;
        double gain = 0.0;
        for (int i = 0; i < 300; i++) {
            t += 2_000_000L;
            p0 = hit ? p0 : a.massKg() * a.vx;               // what reaches the hit: rolling takes a little on the way
            world.advanceToNs(t);
            if (!hit && b.vx > 0.0) {
                hit = true;
                pAfter = a.massKg() * a.vx + b.massKg() * b.vx;
                gain = b.vx - a.vx;
            }
        }
        assertTrue("they met", hit);
        assertTrue("the struck ball leaves faster than the striker, which its spin then drives on: " + gain, gain > 0.0);
        // momentum right after the hit: what reached it is shared, none made
        assertTrue("momentum kept: " + pAfter + " of " + p0, pAfter <= p0 && pAfter > 0.85 * p0);
        assertEquals("no sideways kick on a straight hit", 0.0, a.vy + b.vy, 1e-9);
    }

    @Test
    public void aBallBouncesOffAHiveLeg() {
        SimWorld world = new SimWorld(new SimWorld.Options().seed(3).spread(false).balls(true)
                .start(3.2, 3.2, 0.0));
        Arena.attach(world);
        BallWorld w = world.balls();
        double mid = 3.6576 / 2.0;
        double legX = mid - (1.256284 / 2.0 - 0.0508 / 2.0);
        double legY = mid - (0.98933 / 2.0 - 0.0508 / 2.0);
        Ball b = w.spawn(Ball.POLLEN, Alliance.RED, legX - 0.4, legY);
        b.vx = 1.0;
        b.ux = b.vx;
        long t = world.nowNs();
        double minGap = Double.POSITIVE_INFINITY;
        boolean back = false;      // its spin may roll it up to the leg again
        for (int i = 0; i < 600; i++) {
            t += 2_000_000L;
            world.advanceToNs(t);
            back |= b.vx < 0.0;
            minGap = Math.min(minGap, (legX - 0.0254) - (b.x + b.radius()));
        }
        assertTrue("it came back off the leg", back);
        assertTrue("it never went into the leg: " + minGap, minGap > -0.005);
    }
}
