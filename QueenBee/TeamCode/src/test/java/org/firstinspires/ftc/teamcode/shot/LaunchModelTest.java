package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * M4-PLAN.md 1.1, SHOT-PHYSICS.md 5.2, 5.3, 5.8: FRC 449's ideal launch against the 5.2 fixture (G 1.35, the 16T
 * pulley, Iw 3.05e-4) within 1%; the 18T row (G 1.20) of docs/design/tools/s3_pulley.json; the reduced model's inverse
 * (quadratic plus 2 Newton steps) round trip; the spin; the kicker feed speed.
 */
public class LaunchModelTest {
    private static final double RPM = 2.0 * Math.PI / 60.0;
    private static final double IW_16T = 3.05e-4;

    private static void pct(String what, double want, double got, double rel) {
        assertEquals(what, want, got, Math.abs(want) * rel);
    }

    /** Exit speed, wheel drop (%), spin for a 5.2 fixture row. */
    private static void fixtureRow(BallSpec b, double rpm, double feed, double exit, double dropPct, double spin) {
        LaunchModel lm = ShotFixtures.launch();
        double[] out = new double[2];
        double wi = rpm * RPM;
        double v = lm.idealExit449(b, wi, feed, IW_16T, out);
        String row = b.type + " " + rpm + " rpm feed " + feed;
        pct(row + " exit", exit, v, 0.01);
        pct(row + " drop", dropPct, 100 * (1 - out[0] / wi), 0.01 + 0.05 / dropPct);
        pct(row + " spin", spin, out[1], 0.01 + 0.05 / spin);
    }

    @Test
    public void the449FixtureOf52() {
        assertEquals(1.35, QbConfig.Shooter.ROLLER_PER_MAIN_RATIO, 0.0); // the 16T CAD ratio (G10) [VERIFY CAD]
        assertEquals(IW_16T, QbConfig.Shooter.INERTIA_MAIN_KG_M2, 0.0);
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
        // the ideal spin ratio (r1 - G r2) / (r1 + G r2) = 0.053
        LaunchModel lm = ShotFixtures.launch();
        assertEquals(0.0526, (lm.r1 - lm.gRatio * lm.r2) / (lm.r1 + lm.gRatio * lm.r2), 0.0001);
    }

    @Test
    public void the18TRowOfTheS3Study() {
        ShotParams p = ShotFixtures.params();
        BallSpec pol = ShotFixtures.pollen();
        BallSpec nec = ShotFixtures.nectar();
        LaunchModel lm18 = new LaunchModel(p, pol, nec, 0.036, 0.024, 1.2);
        double iw18 = 0.0003216;
        // starting etas = the S3 study's 18T eta0, to 3 places
        assertEquals(0.758, p.eta0Pollen, 0.0005);
        assertEquals(0.7295, p.eta0Nectar, 0.0005);
        // the far 140 in shot: 7.37 m/s, POLLEN 2579 main rpm, NECTAR 2680 main rpm
        double wp = lm18.wheelFor(ShotParams.POLLEN, 7.37, LaunchModel.FEED_REF_MPS);
        double wn = lm18.wheelFor(ShotParams.NECTAR, 7.37, LaunchModel.FEED_REF_MPS);
        pct("POLLEN main rpm", 2579, wp / RPM, 0.001);
        pct("NECTAR main rpm", 2680, wn / RPM, 0.001);
        double[] out = new double[2];
        lm18.idealExit449(pol, wp, 3.9, iw18, out);
        pct("POLLEN 449 dip", 4.24, 100 * (1 - out[0] / wp), 0.01);
        double vIdeal = lm18.idealExit449(pol, wp, 3.9, iw18, out);
        pct("POLLEN ideal fed exit ratio", 0.8618, vIdeal / (wp * 0.036), 0.002);
        double vIdealN = lm18.idealExit449(nec, wn, 3.9, iw18, out);
        pct("NECTAR 449 dip", 7.12, 100 * (1 - out[0] / wn), 0.01);
        pct("NECTAR ideal fed exit ratio", 0.8359, vIdealN / (wn * 0.036), 0.002);
        // the spin ratio S of the 18T row and the backspin at 140 in (23.0 and 17.9 rad/s)
        assertEquals(0.1111, lm18.spinRatio0(ShotParams.POLLEN), 0.0005);
        assertEquals(0.1111, lm18.spinRatio0(ShotParams.NECTAR), 0.0005);
        pct("POLLEN backspin", 23.0, lm18.spinRadPerS(ShotParams.POLLEN, wp), 0.01);
        pct("NECTAR backspin", 17.9, lm18.spinRadPerS(ShotParams.NECTAR, wn), 0.01);
        // the robot's model (16T CAD ratio) gives S about 0.053 until the CAD carries the 18T ratio (G10)
        assertEquals(0.0555, ShotFixtures.launch().spinRatio0(ShotParams.POLLEN), 0.001);
    }

    @Test
    public void wheelForInvertsExitSpeed() {
        ShotParams p = ShotFixtures.freshParams();
        LaunchModel lm = new LaunchModel(p, ShotFixtures.pollen(), ShotFixtures.nectar());
        double worst = 0.0;
        // the committed etas (eta1, eta3, eta4 at 0: exact), then every term non-zero (the quadratic start and 2 Newton
        // steps on the eta3 term)
        for (int set = 0; set < 2; set++) {
            if (set == 1) {
                // fit-sized terms (V8): curvature 2e-4 per (m/s)^2 over a 4 to 12 m/s wheel surface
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
        // eta at the expansion point is eta0
        assertEquals(p.eta0Pollen, lm.eta(ShotParams.POLLEN, 7.0, 3.9), 0.0);
        // the feed term: lift raised (slower feed) needs a faster wheel
        assertTrue(lm.wheelFor(ShotParams.NECTAR, 7.0, 3.5) > lm.wheelFor(ShotParams.NECTAR, 7.0, 3.9));
    }

    @Test
    public void kickerFeedSpeedByLiftState() {
        ShotParams p = ShotFixtures.params();
        KickerFeed k = new KickerFeed(p);
        assertEquals(3.9, k.speed(false), 0.0);
        assertEquals(3.5, k.speed(true), 0.0);
        assertEquals(3.9, k.speedAtLift(0.0), 0.0);
        assertEquals(3.5, k.speedAtLift(QbConfig.Lift.TRAVEL_M), 0.0);
        assertFalse(KickerFeed.raised(0.5 * QbConfig.Lift.TRAVEL_M - 1e-6));
        assertTrue(KickerFeed.raised(0.5 * QbConfig.Lift.TRAVEL_M + 1e-6));
    }
}
