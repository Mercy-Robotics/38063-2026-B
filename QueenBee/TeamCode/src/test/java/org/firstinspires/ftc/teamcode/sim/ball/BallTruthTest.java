package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.firstinspires.ftc.teamcode.sim.shot.CellContact;
import org.firstinspires.ftc.teamcode.sim.shot.TruthFlight;
import org.firstinspires.ftc.teamcode.sim.shot.ShotRig;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;
import org.junit.Test;

import java.util.SplittableRandom;

/** The real balls' air and bounce model against hand calculations. */
public class BallTruthTest {
    private static final double G = 9.80665;

    private static ShotTruthWorld.Ball ball(ShotTruthWorld w, int piece) {
        return w.newBall(piece, new ShotTruthWorld.Ball());
    }

    private static ShotTruthWorld drawn(long seed) {
        return new ShotTruthWorld(ShotTruthWorld.Kind.DRAWN, seed, ShotRig.RobotModel.robotValues());
    }

    @Test
    public void aLongFallReachesTheTerminalSpeed() {
        for (int p = 0; p < 2; p++) {
            ShotTruthWorld w = drawn(3 + p);
            ShotTruthWorld.Ball b = ball(w, p);
            TruthFlight f = new TruthFlight().ball(b, w.rhoKgM3, G).launch(0, 0, 1000, 0, 0, 0, 0, 0, 0);
            for (int i = 0; i < 20000; i++) {
                f.step(0.0005);
            }
            double area = Math.PI * b.radiusM() * b.radiusM();
            double volume = 4.0 / 3.0 * area * b.radiusM();
            double want = Math.sqrt(2.0 * (b.massKg - w.rhoKgM3 * volume) * G / (w.rhoKgM3 * area * b.cd));
            assertEquals(want, -f.s[5], 0.01 * want);
        }
    }

    /** x-z plane, y spin: a plain small-step sum written from the formulas, apart from the simulator's integrator. */
    @Test
    public void aSpinningShotFollowsTheHandSum() {
        ShotTruthWorld w = drawn(11);
        ShotTruthWorld.Ball b = ball(w, 0);
        double r = b.radiusM();
        double k = w.rhoKgM3 * Math.PI * r * r / (2.0 * b.massKg);
        double g = G * (1.0 - w.rhoKgM3 * 4.0 / 3.0 * Math.PI * r * r * r / b.massKg);
        double x = 0.0;
        double z = 0.4;
        double vx = 3.5;
        double vz = 5.5;
        double back = 60.0;
        TruthFlight f = new TruthFlight().ball(b, w.rhoKgM3, G).launch(x, 0, z, vx, 0, vz, 0, -back, 0);
        double h = 1e-5;
        for (int i = 0; i < 90000; i++) {
            double v = Math.hypot(vx, vz);
            double up = vx / v;                                 // backspin lifts square to the path: (-vz, vx) / v
            double cap = 0.5 * (b.clBack * (1.0 + up) + b.clTop * (1.0 - up));
            double cl = Math.min(0.4 * r * back / v, cap);
            double ax = -k * b.cd * v * vx - k * cl * v * vz;
            double az = -g - k * b.cd * v * vz + k * cl * v * vx;
            x += h * vx;
            z += h * vz;
            vx += h * ax;
            vz += h * az;
            back -= h * back / b.spinDecayTauS;
        }
        for (int i = 0; i < 1800; i++) {
            f.step(0.0005);
        }
        assertEquals(x, f.s[0], 0.001);
        assertEquals(z, f.s[2], 0.001);
    }

    @Test
    public void backspinLiftsAndTopspinDrops() {
        ShotTruthWorld w = drawn(11);
        ShotTruthWorld.Ball b = ball(w, 1);
        b.clBack = 0.18;
        double[] z = new double[3];
        for (int i = 0; i < 3; i++) {
            TruthFlight f = new TruthFlight().ball(b, w.rhoKgM3, G).launch(0, 0, 1, 6, 0, 3, 0, (i - 1) * 60.0, 0);
            for (int n = 0; n < 1000; n++) {
                f.step(0.0005);
            }
            z[i] = f.s[2];
        }
        assertTrue("back " + z[0] + " none " + z[1] + " top " + z[2], z[0] > z[1] + 0.02 && z[1] > z[2] + 0.02);
    }

    @Test
    public void aBounceNeverMakesEnergy() {
        SplittableRandom r = new SplittableRandom(5);
        for (int i = 0; i < 2000; i++) {
            double k = SimTruth.BALL_K[i % 2];
            double rb = 0.5 * SimTruth.BALL_D_M[i % 2][1];
            double[] s = new double[9];
            for (int j = 3; j < 9; j++) {
                s[j] = (2.0 * r.nextDouble() - 1.0) * (j < 6 ? 8.0 : 200.0);
            }
            double before = energy(s, k, rb);
            CellContact.impulse(s, 0.0, 0.6, 0.8, rb, k, SimTruth.PLASTIC_COR[2], SimTruth.TILE_MU[2]);
            assertTrue(energy(s, k, rb) <= before * (1.0 + 1e-12));
        }
    }

    private static double energy(double[] s, double k, double r) {
        return s[3] * s[3] + s[4] * s[4] + s[5] * s[5] + k * r * r * (s[6] * s[6] + s[7] * s[7] + s[8] * s[8]);
    }

    /** The climb from the kicker to the lifted wheels: a fast ball arrives slower, a slow one falls back. */
    @Test
    public void aSlowKickFallsBack() {
        assertTrue(climb(3.2) > 0.5);
        assertEquals(0.0, climb(1.5), 0.0);
    }

    /** Balls that fall back into a turning gate: the finger stops at them, and never ends up inside one. */
    @Test
    public void theFingerNeverClosesThroughABall() {
        IndexerPath p = new IndexerPath();
        p.pinchS = IndexerPath.pinchS(0.15);
        for (int i = 0; i < 3; i++) {
            Ball b = new Ball(i);
            b.set(Ball.POLLEN, org.firstinspires.ftc.teamcode.game.Alliance.RED, Ball.Where.PATH, 0.0, 0.0);
            p.enter(b, 0.3 - i * 2.0 * b.radius(), 0L);
        }
        GateCrankTruth gate = new GateCrankTruth(1L, false);
        IndexerPath.Sink none = new IndexerPath.Sink() {
            @Override public void launch(Ball b, long nowNs) {
                throw new AssertionError("1.9 m/s is too slow for the lift");
            }

            @Override public void eject(Ball b, long nowNs) {
            }
        };
        boolean stalled = false;
        for (int i = 1; i < 3000; i++) {
            gate.step(1.0, 0.002);
            stalled |= gate.rateRadPerS == 0.0;
            p.step(0.002, i * 2_000_000L, 0.0, 1.9, gate, none);
            for (int k = 0; k < p.count; k++) {
                double r = p.balls[k].radius();
                double s = p.balls[k].s;
                double off = IndexerPath.fingerStandoff(r, gate.tipX());
                double up = s - IndexerPath.p1(r) - r;
                assertTrue("ball " + k + " at " + s, off == 0.0 || up <= -off + 1e-4
                        || up >= IndexerPath.FINGER_THICK_M + off - 1e-4);
            }
        }
        assertTrue("the crank was held by a ball", stalled);
    }

    /** A slow lane leaves the last POLLEN in the stretch no wheel reaches; a fast one throws it across. */
    @Test
    public void aSlowLaneStrandsTheLastPollen() {
        assertEquals(1, leftAfter(0.8));
        assertEquals(0, leftAfter(2.0));
    }

    private static int leftAfter(double wheelMps) {
        IndexerPath p = new IndexerPath();
        for (int i = 0; i < 3; i++) {
            Ball b = new Ball(i);
            b.set(Ball.POLLEN, org.firstinspires.ftc.teamcode.game.Alliance.RED, Ball.Where.PATH, 0.0, 0.0);
            p.preload(b, 0L);
        }
        GateCrankTruth gate = new GateCrankTruth(1L, false);
        gate.startPhaseDeg(180.0);
        IndexerPath.Sink none = new IndexerPath.Sink() {
            @Override public void launch(Ball b, long nowNs) {
            }

            @Override public void eject(Ball b, long nowNs) {
            }
        };
        for (int i = 1; i < 2500; i++) {
            p.step(0.002, i * 2_000_000L, wheelMps, wheelMps, gate, none);
        }
        return p.count;
    }

    /** The speed (m/s) at the lifted wheels of a POLLEN kicked at {@code mps}; 0 when it fell back. */
    private static double climb(double mps) {
        IndexerPath p = new IndexerPath();
        p.kickShare = 1.0;
        p.rubMps2 = 1.0;
        p.airPerM[0] = 0.05;
        p.pinchS = IndexerPath.pinchS(0.15);
        Ball b = new Ball(1);
        b.set(Ball.POLLEN, org.firstinspires.ftc.teamcode.game.Alliance.RED, Ball.Where.PATH, 0.0, 0.0);
        double v = mps;
        double s = IndexerPath.kickS(b.radius());
        double top = p.pinchS - IndexerPath.rollerReach(b.radius());
        while (s < top && v > 0.0) {
            v = p.rise(v, 0, 0.0005);
            s += v * 0.0005;
        }
        return Math.max(0.0, v);
    }
}
