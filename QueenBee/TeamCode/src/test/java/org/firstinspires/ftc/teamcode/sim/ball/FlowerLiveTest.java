package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.junit.Test;

/** FLOWER stacks as real bodies: they stand in the tube, fall when the lowest leaves, and roll down the tilted bed. */
public class FlowerLiveTest {
    private static BallWorld docked(RobotTruth.Simple r, int f) {
        r.heading = new double[]{StrictMath.PI, 0.5 * StrictMath.PI, 0.0, -0.5 * StrictMath.PI}[f];
        double d = IntakeCapture.HALF_LENGTH_M + SimTruth.RING_R + 0.002;
        r.x = SimTruth.flowerX[f] - d * StrictMath.cos(r.heading);
        r.y = SimTruth.flowerY[f] - d * StrictMath.sin(r.heading);
        BallWorld w = BallWorldTest.world(r);
        w.physical = true;
        return w;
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
            r.shovelAlpha = 180.0;
            BallWorldTest.run(w, 1.5);
            r.shovelAlpha = 0.0;
            BallWorldTest.run(w, 0.5);
            assertEquals("the stack counts as CONTROLLED", 4, w.controlled());
            r.intakeMps = 1.0;
            r.indexerMps = 0.5;
            double first = Double.NaN;
            double last = 0.0;
            for (double t = 0.0; t < 6.0 && w.drain().drainedTotal < 4; t += 0.02) {
                r.shovelAlpha = Math.min(9.0, r.shovelAlpha + 0.5);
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
