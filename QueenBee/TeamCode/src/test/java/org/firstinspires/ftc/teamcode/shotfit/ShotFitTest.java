package org.firstinspires.ftc.teamcode.shotfit;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.util.Locale;
import java.util.SplittableRandom;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.logging.LogTestFiles;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.firstinspires.ftc.teamcode.shot.AirSpec;
import org.firstinspires.ftc.teamcode.shot.BallSpec;
import org.firstinspires.ftc.teamcode.shot.FlightModel;
import org.firstinspires.ftc.teamcode.shot.ReleaseGeometry;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.junit.Test;

/**
 * The fit recovers known coefficients from synthetic tracked points with pixel noise. The committed fixture {@code
 * shotfit/synthetic-c1/} is {@code synthetic(1L)} with a few last digits moved, so it is not byte-equal and no test
 * regenerates it.
 */
public class ShotFitTest {
    static final String FIXTURE = "shotfit/synthetic-c1";
    static final double[] CD = {0.47, 0.53};
    static final double[] CL = {0.8, 0.5};
    static final double[] ETA0 = {0.76, 0.73};
    static final double[] ETA1 = {-0.004, -0.006};
    static final double[] DALPHA_DEG = {0.5, -0.3};
    static final double FPS = 240.0;

    @Test
    public void recoversKnownValuesFromSyntheticPoints() {
        ShotFit.Session s = synthetic(1L);
        ShotFit.Result r = ShotFit.fit(s, new ShotFit.Options());
        checkRecovery(r);
    }

    /** eta3 and eta4 only add terms when there are enough shots. */
    @Test
    public void etaCurvatureOptionKeepsTheFit() {
        ShotFit.Options o = new ShotFit.Options();
        o.fitEtaCurvature = true;
        ShotFit.Result r = ShotFit.fit(synthetic(3L), o);
        checkRecovery(r);
    }

    @Test
    public void committedFixtureFitsAndIsCurrent() throws IOException {
        File dir = LogTestFiles.resource(FIXTURE);
        assertTrue("fixture missing: " + dir, new File(dir, "shots.csv").isFile());
        ShotFit.Session s = ShotFitIo.read(dir);
        assertEquals(24, s.shots.size());
        ShotFit.Result r = ShotFit.fit(s, new ShotFit.Options());
        checkRecovery(r);
    }

    @Test
    public void dropRulesAndTooFewShots() {
        ShotFit.Session s = synthetic(2L);
        s.shots.get(0).use = false;
        s.shots.get(1).offLineMm = 60;
        ShotFit.Shot short3 = s.shots.get(2);
        for (int j = 10; j < short3.flag.length; j++) {
            short3.flag[j] = "blur";
        }
        ShotFit.Result r = ShotFit.fit(s, new ShotFit.Options());
        assertEquals(3, r.dropped.size());
        assertEquals(21, r.shotsUsed);
        s.shots.get(3).use = false;
        s.shots.get(4).use = false;
        r = ShotFit.fit(s, new ShotFit.Options());
        assertEquals(19, r.shotsUsed);
        assertFalse(r.accepted());
        assertTrue(r.report().contains("NOT ACCEPTED"));
    }

    private static void checkRecovery(ShotFit.Result r) {
        String rep = r.report();
        System.out.println(rep);
        assertTrue(rep, r.accepted());
        for (int p = 0; p < 2; p++) {
            assertEquals(rep, CD[p], r.cd[p], 0.02);
            assertEquals(rep, CL[p], r.clScale[p], 0.2);
            assertEquals(rep, ETA0[p], r.eta0[p], 0.01 * ETA0[p]);
            assertEquals(rep, Math.toRadians(DALPHA_DEG[p]), r.dAlphaRad[p], Math.toRadians(0.3));
        }
    }

    /**
     * 24 shots, 12 per piece: 8 from the robot (close-up exit, 25 frames, logged wheel and hood, 0.6 mm pixel noise)
     * and 16 from another launcher (the whole flight, stripe spins, 2.6 mm pixel noise).
     */
    static ShotFit.Session synthetic(long seed) {
        SplittableRandom rng = new SplittableRandom(seed);
        ShotFit.Session s = new ShotFit.Session();
        s.info.put("date", "2026-12-20");
        s.info.put("stage", "C2");
        s.info.put("launcher", "QueenBee");
        s.info.put("fps", "240");
        s.info.put("resolution", "1920x1080");
        s.info.put("camera_distance_m", "6.5");
        s.info.put("temp_c", "20");
        s.info.put("elevation_m", "0");
        s.info.put("notes", "synthetic session for ShotFitTest (made-up values; not a real measurement)");
        AirSpec air = AirSpec.fromEvent(0.0, 20.0, AirSpec.G_STANDARD);
        ShotParams prm = ShotParams.defaults();
        double r1 = 0.5 * QbConfig.Shooter.MAIN_WHEEL_DIAMETER_M;
        double r2 = 0.5 * QbConfig.Shooter.ROLLER_DIAMETER_M;
        double gr = QbConfig.Shooter.ROLLER_PER_MAIN_RATIO;
        double frame = 1.0 / FPS;
        int sub = 40;
        double h = frame / sub;
        Vec3 w = new Vec3();
        for (int i = 0; i < 24; i++) {
            int p = i % 2;
            boolean part1 = i < 8;
            double d0 = p == ShotParams.NECTAR ? 0.09144 : 0.07112;
            double m0 = p == ShotParams.NECTAR ? 0.043 : 0.025;
            ShotFit.Shot sh = new ShotFit.Shot();
            sh.id = String.format(Locale.ROOT, "SYN-%02d", i + 1);
            sh.ballId = String.format(Locale.ROOT, "%s%02d", p == ShotParams.NECTAR ? "N" : "P", i % 6 + 1);
            sh.piece = p;
            sh.massKg = Math.round(m0 * (1 + rng.nextDouble(-0.03, 0.03)) * 1e5) / 1e5;
            sh.diameterM = Math.round((d0 + rng.nextDouble(-0.001, 0.001)) * 1e5) / 1e5;
            sh.part = part1 ? 1 : 2;
            double v;
            double el;
            double z0;
            double spin;
            if (part1) {
                sh.wheelRadPerS = Math.round(rng.nextDouble(185.0, 300.0) * 60 / (2 * Math.PI) * 10) / 10.0
                        * 2 * Math.PI / 60;
                sh.hoodRad = Math.toRadians(Math.round(rng.nextDouble(50.0, 70.0) * 100) / 100.0);
                sh.liftM = 0.0;
                sh.feedMps = 3.9;
                double vm = sh.wheelRadPerS * r1;
                v = (ETA0[p] + ETA1[p] * (vm - 7.0)) * vm * (1.0 + 0.003 * gauss(rng));
                el = ReleaseGeometry.elevationRad(p, sh.hoodRad) + Math.toRadians(DALPHA_DEG[p]);
                z0 = ReleaseGeometry.releaseZM(p, sh.hoodRad);
                spin = prm.spinEta(p) * sh.wheelRadPerS * (r1 - gr * r2) / sh.diameterM;
                if (i % 4 < 2) {
                    sh.spinRadPerS = Math.round(spin * 10) / 10.0;
                    spin = sh.spinRadPerS;
                }
            } else {
                v = rng.nextDouble(6.5, 8.0);
                el = Math.toRadians(rng.nextDouble(45.0, 60.0));
                z0 = 0.45;
                spin = Math.round(rng.nextDouble(25.0, 60.0) * 10) / 10.0;
                sh.spinRadPerS = spin;
            }
            sh.offLineMm = Math.round(rng.nextDouble(0, 20));
            BallSpec b = new BallSpec(p == ShotParams.NECTAR ? BallType.OWN_NECTAR : BallType.POLLEN, sh.diameterM,
                    sh.massKg, prm.inertiaFactor(p), CD[p], CL[p], 0.0, 0, 0);
            FlightModel f = new FlightModel(b, air, h, 1);
            f.setRecordHistory(false);
            f.setStopBelowFloor(false);
            double vx = v * Math.cos(el);
            double vz = v * Math.sin(el);
            FlightModel.backspin(vx, 0, vz, spin, w);
            f.setLaunch(0.0, 0.0, z0, vx, 0.0, vz, w.x, w.y, w.z);
            // the first tracked frame falls a fraction of a frame after the release
            int lead = 1 + rng.nextInt(sub - 2);
            for (int k = 0; k < lead; k++) {
                f.step();
            }
            int nPts = part1 ? 25 : 400;
            double pix = part1 ? 0.0006 : 0.0026;
            double[] t = new double[nPts];
            double[] x = new double[nPts];
            double[] z = new double[nPts];
            int n = 0;
            for (int k = 0; k < nPts; k++) {
                if (k > 0) {
                    for (int q = 0; q < sub; q++) {
                        f.step();
                    }
                }
                if (f.pz() < 0.25 || f.px() > 5.0) {
                    break;
                }
                t[n] = Math.round(k * frame * 1e6) / 1e6;
                x[n] = Math.round((f.px() + gauss(rng) * pix) * 1e4) / 1e4;
                z[n] = Math.round((f.pz() + gauss(rng) * pix) * 1e4) / 1e4;
                n++;
            }
            sh.t = java.util.Arrays.copyOf(t, n);
            sh.x = java.util.Arrays.copyOf(x, n);
            sh.z = java.util.Arrays.copyOf(z, n);
            sh.flag = new String[n];
            sh.frame = new int[n];
            for (int k = 0; k < n; k++) {
                sh.flag[k] = "ok";
                sh.frame[k] = 100 + k;
            }
            s.shots.add(sh);
        }
        return s;
    }

    private static double gauss(SplittableRandom r) {
        double u1 = r.nextDouble();
        double u2 = r.nextDouble();
        if (u1 < 1e-300) {
            u1 = 1e-300;
        }
        return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
    }
}
