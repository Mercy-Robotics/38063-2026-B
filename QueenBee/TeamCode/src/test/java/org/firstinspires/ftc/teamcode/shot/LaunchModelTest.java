package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.sim.shot.TruthLaunch;
import org.junit.Test;

public class LaunchModelTest {
    private static final double RPM = 2.0 * Math.PI / 60.0;
    private static final double IW_16T = 3.05e-4;

    private static void pct(String what, double want, double got, double rel) {
        assertEquals(what, want, got, Math.abs(want) * rel);
    }

    private static double[] ideal(LaunchModel lm, BallSpec b, double wheelRadPerS, double feedMps, double iw) {
        double[] out = new double[3];
        TruthLaunch.ideal449(wheelRadPerS, feedMps, 0.0, b.massKg, b.radiusM, b.inertiaFactor, lm.r1, lm.r2, lm.gRatio,
                iw, out);
        return out;
    }

    /** The study's 16T roller pulley (1.35 roller turns per main turn), not the robot's. */
    private static LaunchModel launch16T() {
        return new LaunchModel(ShotFixtures.params(), ShotFixtures.pollen(), ShotFixtures.nectar(), 0.036, 0.024, 1.35);
    }

    @Test
    public void theRobotHasThe23To17RollerBelt() {
        assertEquals(36.0 / 40.0 * 23.0 / 17.0, QbConfig.Shooter.ROLLER_PER_MAIN_RATIO, 1e-5);
        assertEquals(QbConfig.Shooter.ROLLER_PER_MAIN_RATIO, ShotFixtures.launch().gRatio, 0.0);
    }

    /** Exit speed (m/s), wheel drop (%), and spin (rad/s) of a reference row for the 16T pulley. */
    private static void fixtureRow(BallSpec b, double rpm, double feed, double exit, double dropPct, double spin) {
        double wi = rpm * RPM;
        double[] out = ideal(launch16T(), b, wi, feed, IW_16T);
        String row = b.type + " " + rpm + " rpm feed " + feed;
        pct(row + " exit", exit, out[1], 0.01);
        pct(row + " drop", dropPct, 100 * (1 - out[0] / wi), 0.01 + 0.05 / dropPct);
        pct(row + " spin", spin, out[2], 0.01 + 0.05 / spin);
    }

    @Test
    public void the449FixtureOf52() {
        BallSpec p = ShotFixtures.pollen();
        BallSpec n = ShotFixtures.nectar();
        fixtureRow(p, 2454, 3.9, 8.36, 4.9, 12.4);
        fixtureRow(n, 2454, 3.9, 8.09, 7.9, 9.3);
        fixtureRow(p, 2454, 0.0, 8.02, 8.8, 11.9);
        fixtureRow(n, 2454, 0.0, 7.54, 14.2, 8.7);
        fixtureRow(p, 1600, 3.9, 5.57, 2.8, 8.2);
        fixtureRow(n, 1600, 3.9, 5.47, 4.5, 6.3);
        fixtureRow(p, 2000, 3.9, 6.88, 4.0, 10.2);
        fixtureRow(n, 2000, 3.9, 6.70, 6.5, 7.7);
        // the ideal spin ratio
        LaunchModel lm = launch16T();
        assertEquals(0.0526, (lm.r1 - lm.gRatio * lm.r2) / (lm.r1 + lm.gRatio * lm.r2), 0.0001);
    }

    @Test
    public void the18TRowOfTheS3Study() {
        ShotParams p = ShotFixtures.params();
        BallSpec pol = ShotFixtures.pollen();
        BallSpec nec = ShotFixtures.nectar();
        LaunchModel lm18 = new LaunchModel(p, pol, nec, 0.036, 0.024, 1.2);
        double iw18 = 0.0003216;
        assertEquals(0.758, p.eta0Pollen, 0.0005);
        assertEquals(0.7295, p.eta0Nectar, 0.0005);
        // the far shot: 7.37 m/s from 140 in
        double wp = lm18.wheelFor(ShotParams.POLLEN, 7.37, LaunchModel.FEED_REF_MPS);
        double wn = lm18.wheelFor(ShotParams.NECTAR, 7.37, LaunchModel.FEED_REF_MPS);
        pct("POLLEN main rpm", 2579, wp / RPM, 0.001);
        pct("NECTAR main rpm", 2680, wn / RPM, 0.001);
        double[] out = ideal(lm18, pol, wp, 3.9, iw18);
        pct("POLLEN 449 dip", 4.24, 100 * (1 - out[0] / wp), 0.01);
        pct("POLLEN ideal fed exit ratio", 0.8618, out[1] / (wp * 0.036), 0.002);
        out = ideal(lm18, nec, wn, 3.9, iw18);
        pct("NECTAR 449 dip", 7.12, 100 * (1 - out[0] / wn), 0.01);
        pct("NECTAR ideal fed exit ratio", 0.8359, out[1] / (wn * 0.036), 0.002);
        // the spin ratio and the backspin at 140 in
        assertEquals(0.1111, lm18.spinRatio0(ShotParams.POLLEN), 0.0005);
        assertEquals(0.1111, lm18.spinRatio0(ShotParams.NECTAR), 0.0005);
        pct("POLLEN backspin", 23.0, lm18.spinRadPerS(ShotParams.POLLEN, wp), 0.01);
        pct("NECTAR backspin", 17.9, lm18.spinRadPerS(ShotParams.NECTAR, wn), 0.01);
        // the 16T pulley spins the ball about half as much
        assertEquals(0.0555, launch16T().spinRatio0(ShotParams.POLLEN), 0.001);
    }

    @Test
    public void wheelForInvertsExitSpeed() {
        ShotParams p = ShotFixtures.freshParams();
        LaunchModel lm = new LaunchModel(p, ShotFixtures.pollen(), ShotFixtures.nectar());
        double worst = 0.0;
        // first the committed etas (exact), then every term non-zero (needs the Newton steps)
        for (int set = 0; set < 2; set++) {
            if (set == 1) {
                p.eta1Pollen = -0.004;
                p.eta3Pollen = 0.0002;
                p.eta4Pollen = 0.001;
                p.eta1Nectar = -0.005;
                p.eta3Nectar = -0.0002;
                p.eta4Nectar = -0.001;
            }
            for (int piece = 0; piece < 2; piece++) {
                for (double feed : new double[]{3.5, 3.9}) {
                    for (double vs = 3.0; vs <= 9.0; vs += 0.25) {
                        double w = lm.wheelFor(piece, vs, feed);
                        assertTrue(w > 0);
                        double back = lm.exitSpeed(piece, w, feed);
                        worst = Math.max(worst, Math.abs(back - vs) / vs);
                    }
                }
            }
        }
        assertTrue("worst round trip " + worst, worst < 1e-9);
        assertEquals(p.eta0Pollen, lm.eta(ShotParams.POLLEN, 7.0, 3.9), 0.0);
        // a slower feed (lift raised) needs a faster wheel
        assertTrue(lm.wheelFor(ShotParams.NECTAR, 7.0, 3.5) > lm.wheelFor(ShotParams.NECTAR, 7.0, 3.9));
    }

    @Test
    public void kickerFeedSpeedByLiftState() {
        ShotParams p = ShotFixtures.params();
        KickerFeed k = new KickerFeed(p);
        assertEquals(p.feedDownMps, k.speed(false, 1.0), 1e-12);
        assertEquals(p.feedRaisedMps, k.speed(true, 1.0), 1e-12);
        // a sag: slower and later, and short of the raised wheels under 2.27 m/s
        assertTrue(k.speed(true, 0.9) < k.speed(true, 1.0));
        assertEquals(0.0, k.speed(true, 2.2 / KickerFeed.THROW_MPS), 0.0);
        assertEquals(0.0, k.lateS(false, 1.0), 0.0);
        assertEquals("lift up, at 10 V", 0.056, k.lateS(true, 1.0), 0.02);
        assertTrue(k.lateS(true, 0.9) > k.lateS(true, 1.0));
        assertFalse(KickerFeed.raised(0.5 * QbConfig.Lift.TRAVEL_M - 1e-6));
        assertTrue(KickerFeed.raised(0.5 * QbConfig.Lift.TRAVEL_M + 1e-6));
    }
}
