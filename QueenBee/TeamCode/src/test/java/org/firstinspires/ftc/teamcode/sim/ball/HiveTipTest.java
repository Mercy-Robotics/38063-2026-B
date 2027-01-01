package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.firstinspires.ftc.teamcode.sim.shot.ShotRig;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;
import org.junit.Test;

import java.util.SplittableRandom;

/** The live HIVE: when it tips, how long it takes, and where the balls go. Balls are lobbed in one at a time. */
public class HiveTipTest {
    private static final long SEEDS = 6;

    /** One HIVE with {@code nectar} staged and up to {@code pollen} lobbed in, 1.5 s apart. */
    static final class Run {
        final Ball[] balls = new Ball[24];
        final AirPhysics air;
        int thrown;
        double lastS;
        /** From the last release until the HIVE and its new up CELL are at rest (s; NaN: no tip). */
        double settledS = Double.NaN;
        double atStopS;
        int leftInSwing;
        double maxGainJ;

        Run(int nectar, int pollen, long seed) {
            this(nectar, pollen, seed, 1.5);
        }

        /** {@code gapS} apart; a gap under 1 s is a burst that keeps coming while the HIVE swings. */
        Run(int nectar, int pollen, long seed, double gapS) {
            this(nectar, pollen, seed, gapS, false);
        }

        /** A bouncing shot in the up CELL's mouth, moving out along the field's y at {@code vy}. */
        void put(Ball b, double vy) {
            b.set(Ball.POLLEN, Alliance.RED, Ball.Where.FLIGHT, 0, 0);
            ShotTruthWorld.Ball tb = new ShotTruthWorld.Ball();
            world.newBall(ShotTruthWorld.POLLEN, tb);
            b.fly.ball(tb, world.rhoKgM3, world.gMps2);
            air.stage(b, 0, 0.0, 0.15);
            b.where = Ball.Where.FLIGHT;
            b.shot = true;
            b.fly.s[4] = vy;
            b.fly.s[5] = 1.0;
        }

        private ShotTruthWorld world;

        /** {@code toSwing}: stops as the HIVE starts to swing. */
        Run(int nectar, int pollen, long seed, double gapS, boolean toSwing) {
            for (int i = 0; i < balls.length; i++) {
                balls[i] = new Ball(i);
            }
            ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.NOMINAL, seed, ShotRig.RobotModel.robotValues());
            world = w;
            air = new AirPhysics(balls, new Start(), 0L, w);
            ShotTruthWorld.Ball tb = new ShotTruthWorld.Ball();
            SplittableRandom r = new SplittableRandom(seed);
            int n = 0;
            double t = 0.0;
            double next = 0.5;
            double e0 = Double.NaN;
            while (t < 30.0) {
                boolean add = n < nectar || n < nectar + pollen && t >= next && (gapS < 1.0 || air.tips(0) == 0 && !air.moving(0));
                if (add) {
                    Ball b = balls[n];
                    b.set(n < nectar ? Ball.NECTAR : Ball.POLLEN, Alliance.RED, Ball.Where.FLIGHT, 0, 0);
                    w.newBall(n < nectar ? ShotTruthWorld.NECTAR : ShotTruthWorld.POLLEN, tb);
                    b.fly.ball(tb, w.rhoKgM3, w.gMps2);
                    if (n < nectar) {
                        air.stage(b, 0, (n - 1) * FieldConfig.PIECE_NECTAR_DIAMETER_M, 0.0);
                    } else {
                        b.shot = true;
                        b.fly.launch(FieldConfig.HIVE_RED_CENTER_X_M + 0.1 * (r.nextDouble() - 0.5), 1.15, 1.75,
                                0.3 * (r.nextDouble() - 0.5), 2.4, -1.2, 0, 0, 0);
                        next = t + gapS;
                        lastS = t;
                        thrown++;
                    }
                    n++;
                    e0 = Double.NaN;
                }
                if (toSwing && air.swinging(0)) {
                    break;
                }
                int tips = air.tips(0);
                air.step(0.002, (long) (t * 1e9), null);
                t += 0.002;
                double e = air.energyJ();
                if (!Double.isNaN(e0)) {
                    maxGainJ = Math.max(maxGainJ, e - e0);
                }
                e0 = Double.isNaN(e0) ? e : Math.min(e0, e);
                if (air.tips(0) == 1 && tips == 0) {
                    atStopS = t;
                    for (int i = 0; i < n; i++) {        // out of the CELL: past the lip, or below the pivot beam's end
                        double v = SimTruth.toFrameY(balls[i].fly.s[0], balls[i].fly.s[1]);
                        leftInSwing += Math.abs(v) > SimTruth.LIP_A * StrictMath.cos(FieldConfig.HIVE_HALF_SWING_RAD)
                                || balls[i].fly.s[2] < 0.75 ? 1 : 0;
                    }
                }
                if (air.tips(0) > 0 && Double.isNaN(settledS) && !air.moving(0)) {
                    settledS = t - lastS;
                }
                if (air.tips(0) > 0 && t > atStopS + 1.5 || n == nectar + pollen && t > next + 6.0) {
                    break;
                }
            }
        }
    }

    /** Prints the release-to-settled times, for setting SimTruth's HIVE values. */
    public static void main(String[] a) {
        StringBuilder o = new StringBuilder();
        for (int n = 8; n <= 10; n++) {
            o.append(n == 8 ? "one by one:" : "  burst of " + n + ":");
            for (long s = 1; s <= 4; s++) {
                Run r = n == 8 ? new Run(0, 12, s) : new Run(0, n, s, 0.2);
                o.append(String.format(" %.1f/%.1f(%d,%d)", r.settledS, r.air.swingS[0], r.thrown, r.leftInSwing));
            }
        }
        System.out.println("I " + SimTruth.HIVE_INERTIA + " D " + SimTruth.PIVOT_DRAG + "  " + o);
    }

    private static final class Start implements Hives {
        @Override public boolean audUpAt(int h, long t) {
            return true;
        }

        @Override public boolean movingAt(int h, long t) {
            return false;
        }

        @Override public boolean addToUpCell(int h, int p, Alliance c, long t, Spill s) {
            return false;
        }

        @Override public int upCellCount(int h, long t) {
            return 0;
        }

        @Override public int tipsBy(int h) {
            return 0;
        }
    }

    @Test
    public void sevenPollenStayAndTheEighthTips() {
        for (long s = 1; s <= SEEDS; s++) {
            assertEquals("seed " + s + ": 7 stay", 0, new Run(0, 7, s).air.tips(0));
            Run r = new Run(0, 12, s);
            assertEquals("seed " + s + ": tips once", 1, r.air.tips(0));
            assertEquals("seed " + s + ": the 8th", 8, r.thrown);
            System.out.printf("seed %d: swing %.2f s, settled %.2f s after the last release, left in the swing %d, gain %.4f J%n",
                    s, r.air.swingS[0], r.settledS, r.leftInSwing, r.maxGainJ);
            assertEquals("seed " + s + ": filmed 3.4 to 5.0 s", 4.2, r.settledS, 0.8);
            for (Ball b : r.balls) {
                assertTrue("seed " + s + ": the down CELL is empty 1.5 s after the swing", b.where != Ball.Where.HIVE);
            }
            assertTrue("seed " + s + ": energy never grows, " + r.maxGainJ, r.maxGainJ < 0.01);
        }
    }

    @Test
    public void aShotThatWentInCountsOnce() {
        for (long s = 1; s <= SEEDS; s++) {
            Run r = new Run(0, 12, s);
            assertEquals("seed " + s + ": with the one that tips it", r.thrown, r.air.made);
            Run burst = new Run(0, 10, s, 0.2);
            assertTrue("seed " + s + ": " + burst.air.made, burst.air.made >= 8 && burst.air.made <= burst.thrown);
        }
        // one still bouncing in the CELL as the swing starts
        Run r = new Run(0, 12, 1L, 1.5, true);
        Ball late = r.balls[20];
        int before = r.air.made;
        r.put(late, 0.0);
        for (int i = 0; i < 3000; i++) {
            r.air.step(0.002, 0L, null);
        }
        assertEquals(1, r.air.tips(0));
        assertEquals(before + 1, r.air.made);
        // one that goes back out through the mouth of a HIVE at rest
        r = new Run(0, 0, 1L);
        r.put(r.balls[20], -3.0);
        for (int i = 0; i < 1000; i++) {
            r.air.step(0.002, 0L, null);
        }
        assertEquals(0, r.air.made);
    }

    @Test
    public void threeNectarAndThreePollenTip() {
        for (long s = 1; s <= SEEDS; s++) {
            Run r = new Run(3, 5, s);
            assertEquals("seed " + s, 1, r.air.tips(0));
            assertEquals("seed " + s + ": the checklist's 3", 3, r.thrown);
            assertEquals("seed " + s + ": 2 stay", 0, new Run(3, 2, s).air.tips(0));
        }
    }

    @Test
    public void theSetupErrorStaysInItsRangeAndSeedZeroIsPerfect() {
        try {
            for (long s = 0; s < 200; s++) {
                SimTruth.draw(s);
                double k = s == 0 ? 0.0 : 1.0;
                assertEquals(FieldConfig.FIELD_RAIL_INSET_M, SimTruth.wall[0], k * SimTruth.WALL_ERR_M);
                assertEquals(FieldConfig.FLOWER_REAR_AXIS_X_M, SimTruth.flowerX[1], k * SimTruth.FLOWER_ALONG_ERR_M);
                assertEquals(FieldConfig.FLOWER_REAR_AXIS_Y_M, SimTruth.flowerY[1],
                        k * (SimTruth.FLOWER_OFF_ERR_M + SimTruth.WALL_ERR_M) + 1e-12);
                assertEquals(0.0, StrictMath.asin(SimTruth.frameSin), k * SimTruth.HIVE_TURN_ERR_RAD);
                double x = SimTruth.fieldX(0.3, -0.2);
                double y = SimTruth.fieldY(0.3, -0.2);
                assertEquals(0.3, SimTruth.toFrameX(x, y), 1e-12);
                assertEquals(-0.2, SimTruth.toFrameY(x, y), 1e-12);
            }
        } finally {
            SimTruth.draw(0L);
        }
    }

    /** Speed kept (share) by a POLLEN 0.15 m after it flies straight in along the CELL, at x and a height over the lip. */
    private static double keptGoingIn(double x, double up) {
        Run run = new Run(0, 0, 3L);
        Ball b = run.balls[0];
        run.put(b, 0.0);
        double c = StrictMath.cos(FieldConfig.HIVE_HALF_SWING_RAD);
        double s = StrictMath.sin(FieldConfig.HIVE_HALF_SWING_RAD);
        double a = -SimTruth.LIP_A - 0.04;
        double hb = SimTruth.FLOOR_B + AirPhysics.SKIN_M + up;
        double y = a * c + hb * s;
        double at = AirPhysics.centerX(0) + x;
        b.fly.launch(SimTruth.fieldX(at, y), SimTruth.fieldY(at, y), SimTruth.pivotZ - a * s + hb * c, 0.0, 6.0 * c, -6.0 * s, 0, 0, 0);
        for (int i = 0; i < 12; i++) {
            run.air.step(0.002, 40_000_000_000L + i * 2_000_000L, null);
        }
        return (b.fly.s[4] * c - b.fly.s[5] * s) / 6.0;
    }

    /** The official CELL: bars cap its upper side corners, so a ball there comes back; beside and under them it goes in. */
    @Test
    public void theBarsCloseTheUpperSideCorners() {
        for (int side = -1; side <= 1; side += 2) {
            assertTrue("corner: " + keptGoingIn(0.215 * side, 0.181), keptGoingIn(0.215 * side, 0.181) < 0.8);
            assertTrue("under it: " + keptGoingIn(0.205 * side, 0.12), keptGoingIn(0.205 * side, 0.12) > 0.9);
            assertTrue("beside it: " + keptGoingIn(0.12 * side, 0.18), keptGoingIn(0.12 * side, 0.18) > 0.9);
        }
    }
}
