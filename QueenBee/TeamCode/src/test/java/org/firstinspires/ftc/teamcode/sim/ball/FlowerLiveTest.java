package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.junit.Test;

/** FLOWER stacks as real bodies: they stand in the tube, fall when the lowest leaves, and roll down the tilted bed. */
public class FlowerLiveTest {
    static BallWorld docked(RobotTruth.Simple r, int f) {
        r.heading = new double[]{StrictMath.PI, 0.5 * StrictMath.PI, 0.0, -0.5 * StrictMath.PI}[f];
        double d = IntakeCapture.HALF_LENGTH_M + SimTruth.RING_R + 0.002;
        r.x = SimTruth.flowerX[f] - d * StrictMath.cos(r.heading);
        r.y = SimTruth.flowerY[f] - d * StrictMath.sin(r.heading);
        BallWorld w = BallWorldTest.world(r);
        w.physical = true;
        return w;
    }

    /** The bed slides under the stack as the robot drives in at the dock's touch-down speed. */
    private static void driveIn(BallWorld w, RobotTruth.Simple r) {
        double x = r.x;
        double y = r.y;
        double v = org.firstinspires.ftc.teamcode.drive.DockController.CONTACT_MPS;
        r.shovelAlpha = 0.0;
        r.vx = v * StrictMath.cos(r.heading);
        r.vy = v * StrictMath.sin(r.heading);
        for (int i = 100; i >= 0; i--) {
            r.x = x - 0.01 * i * r.vx;
            r.y = y - 0.01 * i * r.vy;
            BallWorldTest.run(w, 0.01);
        }
        r.vx = 0.0;
        r.vy = 0.0;
        BallWorldTest.run(w, 0.3);
    }

    private static void inTubes(BallWorld w) {
        int n = 0;
        for (int i = 0; i < w.size(); i++) {
            Ball b = w.ball(i);
            if (b.where == Ball.Where.FLOWER) {
                n++;
                double off = StrictMath.hypot(b.x - SimTruth.flowerX[b.flower], b.y - SimTruth.flowerY[b.flower]);
                assertTrue("ball in the tube, " + off, off < SimTruth.TUBE_R - b.radius() + 0.002);
                assertTrue("on the tiles or a ball, " + b.z, b.z > b.radius() - 0.002 && b.z < 0.30);
            }
        }
        assertEquals(16, n);
    }

    @Test
    public void stacksStandInTheTubesAndLean() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = docked(r, 0);
        r.x = 1.8;
        r.y = 0.6;
        BallWorldTest.run(w, 4.0);
        inTubes(w);
        double lean = 0.0;
        for (int i = 0; i < w.size(); i++) {
            Ball b = w.ball(i);
            if (b.where == Ball.Where.FLOWER) {
                lean = Math.max(lean, StrictMath.hypot(b.x - SimTruth.flowerX[b.flower], b.y - SimTruth.flowerY[b.flower]));
            }
        }
        assertTrue("staggered, " + lean, lean > 0.005);
    }

    @Test
    public void theBedDrainsEveryFlower() {
        for (int f = 0; f < 4; f++) {
            RobotTruth.Simple r = new RobotTruth.Simple();
            BallWorld w = docked(r, f);
            driveIn(w, r);
            assertEquals("the stack counts as CONTROLLED", 4, w.controlled());
            r.intakeMps = 1.0;
            r.indexerMps = 0.5;
            double first = Double.NaN;
            double last = 0.0;
            for (double t = 0.0; t < 6.0 && w.drain().drainedTotal < 4; t += 0.02) {
                r.shovelAlpha = Math.min(org.firstinspires.ftc.teamcode.config.QbTuning.Shovel.DRAIN_DEG, r.shovelAlpha + 0.5);
                int n = w.drain().drainedTotal;
                BallWorldTest.run(w, 0.02);
                if (w.drain().drainedTotal > n) {
                    first = Double.isNaN(first) ? t : first;
                    last = t;
                }
            }
            System.out.printf("FLOWER %d: %d drained, first at %.2f s, last at %.2f s%n", f, w.drain().drainedTotal, first, last);
            for (int i = 0; i < w.size(); i++) {
                Ball b = w.ball(i);
                if (b.where == Ball.Where.BED || b.where == Ball.Where.FLOWER && b.flower == f) {
                    System.out.printf("  %s ahead %.3f z %.3f v %.3f%n", b.where, AirPhysics.ahead(b, r), b.z, b.fly.speed());
                }
            }
            assertEquals("FLOWER " + f, 4, w.drain().drainedTotal);
            assertEquals(4, w.path().count());
        }
    }

    /** A still robot, bed, and FLOWER give nothing: a stack only settles, wherever the bed came in under it. */
    @Test
    public void aStackOnAStillBedGainsNoEnergy() {
        for (int f = 0; f < 4; f++) {
            for (int k = -5; k <= 5; k++) {
                RobotTruth.Simple r = new RobotTruth.Simple();
                BallWorld w = docked(r, f);
                r.x += 0.004 * k * StrictMath.sin(r.heading);
                r.y -= 0.004 * k * StrictMath.cos(r.heading);
                driveIn(w, r);
                for (int i = 0; i < 4; i++) {
                    // the bottom ball starts to the side of the axis, as far as the tube lets it
                    double a = 0.5 * StrictMath.PI * i + 0.3 * k;
                    Ball b = bottom(w, f);
                    b.fly.launch(SimTruth.flowerX[f] + 0.006 * StrictMath.cos(a), SimTruth.flowerY[f] + 0.006 * StrictMath.sin(a),
                            b.fly.s[2], 0.05 * StrictMath.cos(a), 0.05 * StrictMath.sin(a), 0.0, 0.0, 0.0, 0.0);
                    BallWorldTest.run(w, 0.002);
                    double e = w.air().energyJ();
                    for (int n = 0; n < 250; n++) {
                        BallWorldTest.run(w, 0.002);
                        double now = w.air().energyJ();
                        assertTrue("FLOWER " + f + ", bed " + 4 * k + " mm aside, turn " + i + ", step " + n + ": gained "
                                + (now - e) + " J", now < e + 0.001);
                        e = Math.min(e, now);
                    }
                    if (bottom(w, f).z > 0.06) {
                        break;                           // it rolled out of the open side
                    }
                }
            }
        }
    }

    private static Ball bottom(BallWorld w, int f) {
        Ball low = null;
        for (int i = 0; i < w.size(); i++) {
            Ball b = w.ball(i);
            boolean in = b.where == Ball.Where.FLOWER && b.flower == f;
            low = in && (low == null || b.z < low.z) ? b : low;
        }
        return low;
    }

    @Test
    public void aBallDroppedInAtTheTopStacksAndOneAtTheSideBouncesOff() {
        RobotTruth.Simple r = new RobotTruth.Simple();
        BallWorld w = docked(r, 0);
        r.x = 1.8;
        r.y = 0.6;
        BallWorldTest.run(w, 1.0);
        drop(w, SimTruth.flowerX[1] + 0.005, SimTruth.flowerY[1], 0.7, 0.0);
        drop(w, SimTruth.flowerX[1], SimTruth.flowerY[1] - 0.3, 0.45, 2.0);
        BallWorldTest.run(w, 3.0);
        assertEquals(5, w.drain().pollen[1]);
    }

    private static void drop(BallWorld w, double x, double y, double z, double vy) {
        Ball b = w.spawn(Ball.POLLEN, Alliance.RED, x, y);
        w.body(b);
        b.fly.launch(x, y, z, 0.0, vy, 0.0, 0.0, 0.0, 0.0);
        b.where = Ball.Where.FLIGHT;
        assertEquals(FieldConfig.PIECE_POLLEN_DIAMETER_M, 2.0 * b.radius(), 0.0);
    }
}
