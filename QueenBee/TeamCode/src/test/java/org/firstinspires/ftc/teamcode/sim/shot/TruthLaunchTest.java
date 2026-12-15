package org.firstinspires.ftc.teamcode.sim.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.shot.BallSpec;
import org.firstinspires.ftc.teamcode.shot.LaunchModel;
import org.junit.Test;

/**
 * The truth launch (M4-PLAN.md 6; SHOT-PHYSICS.md 5.2 fixture table): with the slip limit off it is FRC 449's model and
 * gives the fixture's speeds and drops; each ball's mass, diameter, and grip are drawn once per ball; the slip limit and
 * the drain forms behave; the launch velocity carries the chassis and turret motion.
 */
public class TruthLaunchTest {
    /** Sea-level air at 20 C (SHOT-PHYSICS.md 6.4), from the robot's own formula. */
    private static final double RHO = org.firstinspires.ftc.teamcode.shot.AirSpec.seaLevel().rhoKgM3;

    private static final double RPM_2454 = 2454.0 * 2.0 * Math.PI / 60.0;
    private static final double R1 = 0.036;
    private static final double R2 = 0.024;
    private static final double G = 1.35;
    private static final double IW = 3.05e-4;
    private static final double POLLEN_M = 0.025;
    private static final double POLLEN_D = 0.07112;
    private static final double NECTAR_M = 0.043;
    private static final double NECTAR_D = 0.09144;

    /** SHOT-PHYSICS.md 5.2 table rows at 2,454 rpm, Iw 3.05e-4, G 1.35: speed within 0.01 m/s, drop within 0.1 point. */
    @Test
    public void ideal449MatchesFixtureTable() {
        double[] o = new double[3];
        TruthLaunch.ideal449(RPM_2454, 0.0, 0.0, POLLEN_M, 0.5 * POLLEN_D, 0.635, R1, R2, G, IW, o);
        assertEquals(8.02, o[1], 0.01);
        assertEquals(0.088, 1.0 - o[0] / RPM_2454, 0.001);
        TruthLaunch.ideal449(RPM_2454, 0.0, 0.0, NECTAR_M, 0.5 * NECTAR_D, 0.641, R1, R2, G, IW, o);
        assertEquals(7.54, o[1], 0.01);
        assertEquals(0.142, 1.0 - o[0] / RPM_2454, 0.001);
        TruthLaunch.ideal449(RPM_2454, 3.9, 0.0, POLLEN_M, 0.5 * POLLEN_D, 0.635, R1, R2, G, IW, o);
        assertEquals(8.36, o[1], 0.01);
        assertEquals(0.049, 1.0 - o[0] / RPM_2454, 0.001);
    }

    /** The truth's 449 equals CORE's {@code LaunchModel.ideal449} (one formula, two places) to 1e-9. */
    @Test
    public void ideal449AgreesWithLaunchModel() {
        BallSpec b = new BallSpec(BallType.POLLEN, POLLEN_D, POLLEN_M, 0.635, 0.5, 0.0, 0.0, 0.0, 0.0);
        double[] lm = new double[2];
        double v = LaunchModel.ideal449(b, RPM_2454, 3.9, 0.0, IW, R1, R2, G, lm);
        double[] o = new double[3];
        TruthLaunch.ideal449(RPM_2454, 3.9, 0.0, POLLEN_M, 0.5 * POLLEN_D, 0.635, R1, R2, G, IW, o);
        assertEquals(v, o[1], 1e-9);
        assertEquals(lm[0], o[0], 1e-9);
        assertEquals(lm[1], o[2], 1e-9);
    }

    /** {@code launch()} in the FRC449 form with the slip limit off, noise off, and no eta match is the plain 449 result. */
    @Test
    public void launchWithSlipOffEqualsFixture() {
        ShotTruthWorld.RobotValues rv = fixtureValues();
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.NOISE_OFF, 1L, rv);
        w.launchForm = ShotTruthWorld.LaunchForm.FRC449;
        TruthLaunch tl = new TruthLaunch(-0.1, 0.072, 0.399);
        tl.slipLimit = false;
        tl.matchRobotEta = false;
        ShotTruthWorld.Ball ball = w.newBall(ShotTruthWorld.POLLEN, new ShotTruthWorld.Ball());
        ball.inertiaFactor = 0.635;
        TruthLaunch.Mech m = mech(ShotTruthWorld.POLLEN, RPM_2454, 3.9);
        TruthFlight f = new TruthFlight();
        tl.launch(w, ball, m, f);
        assertEquals(8.36, tl.exitMps, 0.01);
        assertEquals(1.0, tl.gripShare, 0.0);
        assertEquals(0.049, 1.0 - tl.omegaAfter449 / RPM_2454, 0.001);
        assertEquals(tl.omegaAfter449, tl.omegaAfter, 0.0);
        // the flight starts at the exit speed (robot still): |v| = V_exit
        assertEquals(tl.exitMps, f.speed(), 1e-12);
    }

    /** The 449 drain conserves the exchange: the momentum form equals the no-slip omega_f exactly. */
    @Test
    public void momentumDrainEqualsIdealOmega() {
        ShotTruthWorld.RobotValues rv = fixtureValues();
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.NOISE_OFF, 2L, rv);
        w.launchForm = ShotTruthWorld.LaunchForm.FRC449;
        TruthLaunch tl = new TruthLaunch(-0.1, 0.072, 0.399);
        tl.slipLimit = false;
        tl.matchRobotEta = false;
        ShotTruthWorld.Ball ball = w.newBall(ShotTruthWorld.NECTAR, new ShotTruthWorld.Ball());
        tl.launch(w, ball, mech(ShotTruthWorld.NECTAR, RPM_2454, 3.5), new TruthFlight());
        double[] o = new double[3];
        TruthLaunch.ideal449(RPM_2454, 3.5, 0.0, ball.massKg, ball.radiusM(), ball.inertiaFactor, R1, R2, G, IW, o);
        assertEquals(o[0], tl.omegaAfter449, 1e-9);
        // the other forms are computed beside it and differ
        assertNotEquals(tl.omegaAfter449, tl.omegaAfterEnergy, 1e-3);
        assertNotEquals(tl.omegaAfter449, tl.omegaAfterMoSim, 1e-3);
        assertTrue(tl.omegaAfterEnergy < RPM_2454 && tl.omegaAfterMoSim < RPM_2454);
    }

    /**
     * Each ball's mass, diameter, Cd, clScale, and grip are drawn once per ball, from the ball stream only: the ball
     * sequence is the same however many shots (and shot-stream draws) happen between balls, and launching one ball
     * twice does not change it.
     */
    @Test
    public void drawsOncePerBall() {
        ShotTruthWorld.RobotValues rv = fixtureValues();
        ShotTruthWorld a = new ShotTruthWorld(ShotTruthWorld.Kind.DRAWN, 77L, rv);
        ShotTruthWorld b = new ShotTruthWorld(ShotTruthWorld.Kind.DRAWN, 77L, rv);
        TruthLaunch tl = new TruthLaunch(-0.1, 0.072, 0.399);
        TruthFlight f = new TruthFlight();
        ShotTruthWorld.Ball ba = new ShotTruthWorld.Ball();
        ShotTruthWorld.Ball bb = new ShotTruthWorld.Ball();
        for (int i = 0; i < 20; i++) {
            int p = i % 2;
            a.newBall(p, ba);
            b.newBall(p, bb);
            double m0 = ba.massKg;
            double d0 = ba.diameterM;
            double mu0 = ba.gripMu;
            double cd0 = ba.cd;
            // world a launches this ball (i % 3 + 1) times; world b never launches
            for (int k = 0; k <= i % 3; k++) {
                tl.launch(a, ba, mech(p, RPM_2454, 3.9), f);
                a.shots++;
            }
            assertEquals(m0, ba.massKg, 0.0);
            assertEquals(d0, ba.diameterM, 0.0);
            assertEquals(mu0, ba.gripMu, 0.0);
            assertEquals(cd0, ba.cd, 0.0);
            assertEquals(bb.massKg, ba.massKg, 0.0);
            assertEquals(bb.diameterM, ba.diameterM, 0.0);
            assertEquals(bb.gripMu, ba.gripMu, 0.0);
        }
        // the per-ball draws vary from ball to ball
        ShotTruthWorld.Ball c = a.newBall(ShotTruthWorld.POLLEN, new ShotTruthWorld.Ball());
        ShotTruthWorld.Ball d = a.newBall(ShotTruthWorld.POLLEN, new ShotTruthWorld.Ball());
        assertNotEquals(c.massKg, d.massKg, 0.0);
    }

    /** The slip limit: a low-grip ball keeps only a share of the gain, and the share rises with mu. */
    @Test
    public void slipLimitCutsTheGainForLowGrip() {
        TruthLaunch tl = new TruthLaunch(-0.1, 0.072, 0.399);
        double n = tl.pinchNormalN(ShotTruthWorld.POLLEN, POLLEN_D, 0.061, 0.027);
        assertTrue("pinch squeezes the ball", n > 0.0);
        double lo = tl.gripShare(0.05, n, POLLEN_M, 3.9, 8.36);
        double mid = tl.gripShare(0.2, n, POLLEN_M, 3.9, 8.36);
        double hi = tl.gripShare(5.0, n, POLLEN_M, 3.9, 8.36);
        assertTrue(lo < mid);
        assertTrue(mid <= hi);
        assertEquals(1.0, hi, 0.0);
        assertEquals(1.0, tl.gripShare(0.05, n, POLLEN_M, 9.0, 8.36), 0.0);   // no gain needed
    }

    /** The FRC449 form, matched to the robot's eta, gives the robot's exit speed at the reference point. */
    @Test
    public void frc449FormMatchesRobotEtaAtReference() {
        ShotTruthWorld.RobotValues rv = fixtureValues();
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.NOISE_OFF, 3L, rv);
        w.launchForm = ShotTruthWorld.LaunchForm.FRC449;
        TruthLaunch tl = new TruthLaunch(-0.1, 0.072, 0.399);
        ShotTruthWorld.Ball ball = w.newBall(ShotTruthWorld.POLLEN, new ShotTruthWorld.Ball());
        ball.gripMu = ShotTruthWorld.GRIP_MU_MEAN;
        tl.launch(w, ball, mech(ShotTruthWorld.POLLEN, 7.0 / R1, 3.9), new TruthFlight());
        assertEquals(rv.eta(ShotTruthWorld.POLLEN, 7.0, 3.9) * 7.0, tl.exitMps, 1e-9);
    }

    /** The launch velocity adds the chassis velocity and the turn levers (SHOT-PHYSICS.md 9.3 b). */
    @Test
    public void launchVelocityCarriesChassisAndTurret() {
        ShotTruthWorld.RobotValues rv = fixtureValues();
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.NOISE_OFF, 4L, rv);
        TruthLaunch tl = new TruthLaunch(-0.1, 0.072, 0.399);
        ShotTruthWorld.Ball ball = w.newBall(ShotTruthWorld.POLLEN, new ShotTruthWorld.Ball());
        TruthFlight still = new TruthFlight();
        TruthFlight moving = new TruthFlight();
        TruthLaunch.Mech m = mech(ShotTruthWorld.POLLEN, 250.0, 3.9);
        tl.launch(w, ball, m, still);
        m.vxMps = 0.5;
        m.vyMps = -0.2;
        tl.launch(w, ball, m, moving);
        assertEquals(0.5, moving.s[3] - still.s[3], 1e-12);
        assertEquals(-0.2, moving.s[4] - still.s[4], 1e-12);
        assertEquals(0.0, moving.s[5] - still.s[5], 1e-12);
        // a robot turn adds omega x r at the release point and spin about z
        m.vxMps = 0.0;
        m.vyMps = 0.0;
        m.omegaRadPerS = 1.0;
        TruthFlight turning = new TruthFlight();
        tl.launch(w, ball, m, turning);
        double rx = tl.releaseXM - m.xM;
        double ry = tl.releaseYM - m.yM;
        assertEquals(-ry, turning.s[3] - still.s[3], 1e-12);
        assertEquals(rx, turning.s[4] - still.s[4], 1e-12);
        assertEquals(1.0, turning.s[8] - still.s[8], 1e-12);
    }

    /** Fixture geometry: the 5.2 table's wheel, roller, ratio, and inertia; the robot's etas from 5.8. */
    static ShotTruthWorld.RobotValues fixtureValues() {
        ShotTruthWorld.RobotValues v = new ShotTruthWorld.RobotValues();
        v.massKg[0] = POLLEN_M;
        v.massKg[1] = NECTAR_M;
        v.diameterM[0] = POLLEN_D;
        v.diameterM[1] = NECTAR_D;
        for (int p = 0; p < 2; p++) {
            v.cd[p] = 0.5;
            v.clScale[p] = 0.0;
            v.inertiaFactor[p] = p == 0 ? 0.635 : 0.641;
            v.spinEta[p] = p == 0 ? 0.842 : 0.811;
        }
        v.eta0[0] = 0.758;
        v.eta0[1] = 0.730;
        v.eta2[0] = 0.012;
        v.eta2[1] = 0.019;
        v.rhoKgM3 = RHO;
        v.gMps2 = 9.80665;
        v.r1M = R1;
        v.r2M = R2;
        v.rollerPerMain = G;
        v.inertiaMainKgM2 = IW;
        v.feedDownMps = 3.9;
        v.feedRaisedMps = 3.5;
        return v;
    }

    static TruthLaunch.Mech mech(int piece, double wheel, double feed) {
        TruthLaunch.Mech m = new TruthLaunch.Mech();
        m.piece = piece;
        m.xM = 1.0;
        m.yM = 1.0;
        m.thetaRad = 0.3;
        m.hoodRad = Math.toRadians(55.0);
        m.wheelRadPerS = wheel;
        m.feedMps = feed;
        return m;
    }
}
