package org.firstinspires.ftc.teamcode.sim.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Locale;
import java.util.SplittableRandom;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.firstinspires.ftc.teamcode.shot.AirSpec;
import org.firstinspires.ftc.teamcode.shot.BallSpec;
import org.firstinspires.ftc.teamcode.shot.Crossing;
import org.firstinspires.ftc.teamcode.shot.FlightModel;
import org.firstinspires.ftc.teamcode.shot.LaunchModel;
import org.firstinspires.ftc.teamcode.shot.ReleaseGeometry;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.junit.Test;

/** Validates the truth sim against the robot's models. {@code -Pqb.simSet=nightly} runs the full sizes. */
public class ShotSimValidationTest {
    private static final double RHO = org.firstinspires.ftc.teamcode.shot.AirSpec.seaLevel().rhoKgM3;

    private static final boolean NIGHTLY = ShotScenarios.nightly();

    /**
     * With the truth's launch set to the robot's reduced model and no noise, the robot's release geometry, launch, and
     * 5 ms flight land within 10 mm of the truth's.
     */
    @Test
    public void v1RobotModelsMatchTruthWithin10mm() throws IOException {
        int n = NIGHTLY ? 2000 : 300;
        ShotTruthWorld.RobotValues rv = ShotTruthWorld.RobotValues.fromRobot();
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.NOISE_OFF, 11L, rv);
        TruthLaunch tl = ShotRig.RobotModel.truthLaunch();
        tl.noise = false;
        TruthFlight tf = new TruthFlight();
        ShotParams params = ShotParams.defaults();
        AirSpec air = AirSpec.fromEvent(params.eventElevationM, params.eventTempC, params.eventG);
        BallSpec[] specs = {BallSpec.of(BallType.POLLEN, params), BallSpec.of(BallType.OWN_NECTAR, params)};
        LaunchModel lm = new LaunchModel(params, specs[0], specs[1]);
        FlightModel[] fm = {new FlightModel(specs[0], air, 0.005), new FlightModel(specs[1], air, 0.005)};
        SplittableRandom rng = new SplittableRandom(11L);
        ShotTruthWorld.Ball ball = new ShotTruthWorld.Ball();
        TruthLaunch.Mech m = new TruthLaunch.Mech();
        Vec3 rel = new Vec3();
        Vec3 spin = new Vec3();
        Crossing c = new Crossing();
        double[] tc = new double[7];
        double[] probe = new double[6];
        double worst = 0.0;
        double sum = 0.0;
        int used = 0;
        int tooLong = 0;
        int robotMissed = 0;
        for (int i = 0; i < n; i++) {
            int p = i % 2;
            w.newBall(p, ball);
            m.piece = p;
            m.xM = rng.nextDouble(0.5, 3.0);
            m.yM = rng.nextDouble(0.5, 3.0);
            m.thetaRad = rng.nextDouble(-Math.PI, Math.PI);
            boolean moving = rng.nextBoolean();
            m.vxMps = moving ? rng.nextDouble(-0.5, 0.5) : 0.0;
            m.vyMps = moving ? rng.nextDouble(-0.5, 0.5) : 0.0;
            m.omegaRadPerS = moving ? rng.nextDouble(-1.05, 1.05) : 0.0;
            m.turretRad = rng.nextDouble(-2.5, 2.5);
            m.turretRateRadPerS = moving ? rng.nextDouble(-1.0, 1.0) : 0.0;
            m.hoodRad = rng.nextDouble(Math.toRadians(46), Math.toRadians(70));
            m.liftM = 0.0;
            m.wheelRadPerS = rng.nextDouble(200.0, 320.0);
            m.feedMps = rv.feedDownMps;
            // a descending point at 1.3 m, to put the plane through
            tl.launch(w, ball, m, tf);
            double[] start = new double[9];
            tf.save(start);
            // the CELL's height band, or lower for a flat low shot
            double cz = 1.30;
            if (!tf.flyToHeightDescending(cz, 2.0, probe)) {
                tf.restore(start);
                tf.tS = 0.0;
                cz = 0.90;
                if (!tf.flyToHeightDescending(cz, 2.0, probe)) {
                    continue;
                }
            }
            double hd = tl.headingRad;
            double nx = -Math.cos(Math.toRadians(30)) * Math.cos(hd);
            double ny = -Math.cos(Math.toRadians(30)) * Math.sin(hd);
            double nz = Math.sin(Math.toRadians(30));
            double cx = probe[0];
            double cy = probe[1];
            tf.restore(start);
            tf.tS = 0.0;
            if (!tf.flyToPlane(cx, cy, cz, nx, ny, nz, 2.0, tc)) {
                continue;
            }
            if (tc[3] > 1.2) {
                tooLong++;                                   // past the robot's flight-time limit
                continue;
            }
            ReleaseGeometry.pointInField(m.xM, m.yM, m.thetaRad, m.turretRad, m.hoodRad, m.liftM, p, rel);
            double v = lm.exitSpeed(p, m.wheelRadPerS, m.feedMps);
            double el = ReleaseGeometry.elevationRad(p, m.hoodRad) + params.dalphaRad(p);
            double h = ReleaseGeometry.shotHeadingRad(m.thetaRad, m.turretRad) + params.dpsiRad;
            double ct = Math.cos(m.thetaRad);
            double st = Math.sin(m.thetaRad);
            double ax = m.xM + ReleaseGeometry.AXIS_X_M * ct;
            double ay = m.yM + ReleaseGeometry.AXIS_X_M * st;
            double vx = v * Math.cos(el) * Math.cos(h) + m.vxMps - m.omegaRadPerS * (rel.y - m.yM)
                    - m.turretRateRadPerS * (rel.y - ay);
            double vy = v * Math.cos(el) * Math.sin(h) + m.vyMps + m.omegaRadPerS * (rel.x - m.xM)
                    + m.turretRateRadPerS * (rel.x - ax);
            double vz = v * Math.sin(el);
            FlightModel.backspin(Math.cos(h), Math.sin(h), 0.0, lm.spinRadPerS(p, m.wheelRadPerS), spin);
            fm[p].setLaunch(rel.x, rel.y, rel.z, vx, vy, vz, spin.x, spin.y,
                    spin.z + m.omegaRadPerS + m.turretRateRadPerS);
            if (!fm[p].runToPlane(cx, cy, cz, nx, ny, nz, 2.0, c)) {
                robotMissed++;
                continue;
            }
            double dx = c.x - tc[0];
            double dy = c.y - tc[1];
            double dz = c.z - tc[2];
            double e = Math.sqrt(dx * dx + dy * dy + dz * dz);
            worst = Math.max(worst, e);
            sum += e;
            used++;
        }
        String msg = String.format(Locale.ROOT, "V1: %d of %d shots compared (%d past the 1.2 s flight limit, %d never "
                + "reached the plane), mean %.2f mm, worst %.2f mm", used, n, tooLong, n - used - tooLong - robotMissed,
                1000.0 * sum / Math.max(1, used), 1000.0 * worst);
        report("v1", msg);
        assertEquals(msg, 0, robotMissed);
        assertTrue(msg, used >= (n - tooLong) * 0.8);
        assertTrue(msg, worst <= 0.010);
    }

    /** Fewer shots than this from a set of wheels means the policy got them for free. */
    private static final int MIN_SHOTS_PER_SET = 500;

    /**
     * P(make) at the fire decision against the truth outcome, with the spread allowances measured as in the runbook. The
     * nightly set checks each 0.1 bin; the small set checks that the policy fires and is not over-confident overall.
     */
    @Test
    public void v2PMakeCalibration() throws IOException {
        calibration("v2-calibration", true);
    }

    /** The same shots with exactly the shipped values: they may be too modest, never too sure, and must not hold fire. */
    @Test
    public void v2ShippedValuesFireAndAreNotOverconfident() throws IOException {
        calibration("v2-shipped", false);
    }

    private static void calibration(String name, boolean measured) throws IOException {
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.DRAWN, 202L, ShotTruthWorld.RobotValues.fromRobot());
        ShotRig rig = new ShotRig(w);
        SolverPolicy solver = new SolverPolicy(rig, measured);
        ShotMonteCarlo mc = ShotScenarios.runStill(name, rig, solver, NIGHTLY ? 1000 : 60);
        mc.write(name + ": P(make) calibration, drawn world, seed 202.");
        double[][] t = mc.calibration();
        double n = 0.0;
        double pred = 0.0;
        double seen = 0.0;
        for (int b = 0; b < 10; b++) {
            n += t[b][0];
            pred += t[b][0] * t[b][1];
            seen += t[b][0] * t[b][2];
        }
        String msg = String.format(Locale.ROOT, "KEY %s: predicted %.3f, observed %.3f; wheel sets %d, shots on each "
                + "worn set %s%n%s", name, n > 0 ? pred / n : Double.NaN, n > 0 ? seen / n : Double.NaN,
                solver.wheelSets, solver.shotsPerSet, mc.calibrationMarkdown());
        report(name, msg);
        for (int b = 0; b < 10; b++) {
            if (t[b][0] >= 200) {
                assertTrue("bin " + b + " too sure: " + msg, t[b][2] >= t[b][1] - 0.05);
                assertTrue("bin " + b + " too modest: " + msg, !measured || t[b][2] <= t[b][1] + 0.05);
            }
        }
        for (int shots : solver.shotsPerSet) {
            assertTrue(msg, shots >= MIN_SHOTS_PER_SET);
        }
        assertTrue(msg, mc.firedShare() >= 0.80);
        assertTrue(msg, n > 0 && seen / n >= pred / n - 0.05);
    }

    /** A shot out of the motor's reach on good wheels is refused, and the good wheels stay on. */
    @Test
    public void wheelLimitAloneNeverBuysNewWheels() {
        ShotRig rig = new ShotRig(new ShotTruthWorld(ShotTruthWorld.Kind.NOMINAL, 204L,
                ShotTruthWorld.RobotValues.fromRobot()));
        rig.batteryV = 5.0;
        SolverPolicy solver = new SolverPolicy(rig);
        for (int i = 0; i < 3; i++) {
            assertTrue(!rig.shoot(solver, ShotScenarios.still(i, 0, new ShotRig.Spot()), new ShotRig.ShotRecord()).fired);
            assertTrue(solver.wheelLimited);
        }
        assertEquals(1, solver.wheelSets);
    }

    /**
     * A wrong model (drag, lift, eta, and air). After 30 calibration shots the policy's own trims and refits must make
     * at least 80% of what it fires, while still firing at least 80% of the attempts.
     */
    @Test
    public void v3RecoversFromModelError() throws IOException {
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.MODEL_ERROR, 303L,
                ShotTruthWorld.RobotValues.fromRobot());
        ShotRig rig = new ShotRig(w);
        SolverPolicy solver = new SolverPolicy(rig);
        ShotScenarios.runStill("v3-calibration", rig, solver, 15);
        ShotMonteCarlo mc = ShotScenarios.runStill("v3-after-calibration", rig, solver, NIGHTLY ? 200 : 36);
        mc.write("V3: model-error world after 30 calibration shots, seed 303.");
        String msg = String.format(Locale.ROOT, "V3: fired %d of %d, made %.3f of fired", mc.fired(), mc.count(),
                mc.makeRateOfFired());
        assertTrue(msg, mc.firedShare() >= 0.80);
        assertTrue(msg, mc.makeRateOfFired() >= 0.80);
    }

    /**
     * The reduced launch model fitted to no-slip-model truth with a slip limit: within 3 mm mean and 10 mm worst in
     * height at the CELL range. Tries the linear form first, then adds eta3 and eta4.
     */
    @Test
    public void v8ReducedLaunchFitsFrc449() throws IOException {
        ShotTruthWorld.RobotValues rv = ShotTruthWorld.RobotValues.fromRobot();
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.NOISE_OFF, 8L, rv);
        w.launchForm = ShotTruthWorld.LaunchForm.FRC449;
        TruthLaunch tl = ShotRig.RobotModel.truthLaunch();
        tl.noise = false;
        StringBuilder out = new StringBuilder();
        boolean pass = true;
        for (int p = 0; p < 2; p++) {
            ShotTruthWorld.Ball ball = w.newBall(p, new ShotTruthWorld.Ball());
            int ns = 0;
            double[][] rows = new double[64][];
            double[] ys = new double[64];
            double[] feeds = {rv.feedDownMps, rv.feedRaisedMps};
            for (double rpm = 1500; rpm <= 3000 + 1e-9; rpm += 100) {
                for (double f : feeds) {
                    double omega = rpm * 2 * Math.PI / 60;
                    double vm = omega * rv.r1M;
                    double v = truthExit(tl, w, ball, p, omega, f);
                    double dv = vm - 7.0;
                    double df = f - 3.9;
                    rows[ns] = new double[] {1, dv, df, dv * dv, dv * df};
                    ys[ns] = v / vm;
                    ns++;
                }
            }
            double[] lin = leastSquares(rows, ys, ns, 3);
            double[] full = leastSquares(rows, ys, ns, 5);
            double[] linErr = heightErrors(tl, w, ball, p, rv, lin);
            boolean linOk = linErr[0] <= 0.003 && linErr[1] <= 0.010;
            double[] fullErr = heightErrors(tl, w, ball, p, rv, full);
            boolean fullOk = fullErr[0] <= 0.003 && fullErr[1] <= 0.010;
            out.append(String.format(Locale.ROOT,
                    "%s: linear eta0 %.4f eta1 %.5f eta2 %.5f -> mean %.2f mm, worst %.2f mm (%s); "
                            + "with eta3/eta4 -> mean %.2f mm, worst %.2f mm (%s)%n",
                    p == 0 ? "POLLEN" : "NECTAR", lin[0], lin[1], lin[2], linErr[0] * 1000, linErr[1] * 1000,
                    linOk ? "pass" : "fail", fullErr[0] * 1000, fullErr[1] * 1000, fullOk ? "pass" : "fail"));
            pass &= linOk || fullOk;
        }
        report("v8", out.toString());
        assertTrue(out.toString(), pass);
    }

    private static double truthExit(TruthLaunch tl, ShotTruthWorld w, ShotTruthWorld.Ball ball, int p, double omega,
                                    double feed) {
        TruthLaunch.Mech m = new TruthLaunch.Mech();
        m.piece = p;
        m.hoodRad = Math.toRadians(52);
        m.wheelRadPerS = omega;
        m.feedMps = feed;
        tl.launch(w, ball, m, new TruthFlight());
        return tl.exitMps;
    }

    /**
     * Mean and worst height difference between the fitted model and the truth at 1.0 to 3.5 m, at the wheel speed where
     * the fitted model hits the aim height on a 52 deg launch.
     */
    private static double[] heightErrors(TruthLaunch tl, ShotTruthWorld w, ShotTruthWorld.Ball ball, int p,
                                         ShotTruthWorld.RobotValues rv, double[] eta) {
        double sum = 0;
        double worst = 0;
        int n = 0;
        TruthFlight f = new TruthFlight().ball(ball, w.rhoKgM3, w.gMps2);
        double el = Math.toRadians(52);
        double z0 = 0.45;
        double zAim = 1.5367;
        double[] out = new double[7];
        for (double feed : new double[] {rv.feedDownMps, rv.feedRaisedMps}) {
            for (double r = 1.0; r <= 3.5 + 1e-9; r += 0.25) {
                double lo = 120;
                double hi = 419;
                for (int it = 0; it < 50; it++) {
                    double mid = 0.5 * (lo + hi);
                    double v = etaOf(eta, mid * rv.r1M, feed) * mid * rv.r1M;
                    double z = heightAt(f, v, el, z0, r, out);
                    if (Double.isNaN(z) || z < zAim) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                double omega = 0.5 * (lo + hi);
                double vFit = etaOf(eta, omega * rv.r1M, feed) * omega * rv.r1M;
                double vTrue = truthExit(tl, w, ball, p, omega, feed);
                double zFit = heightAt(f, vFit, el, z0, r, out);
                double zTrue = heightAt(f, vTrue, el, z0, r, out);
                if (Double.isNaN(zFit) || Double.isNaN(zTrue)) {
                    continue;
                }
                double e = Math.abs(zTrue - zFit);
                sum += e;
                worst = Math.max(worst, e);
                n++;
            }
        }
        return new double[] {sum / Math.max(1, n), worst, n};
    }

    private static double etaOf(double[] c, double vm, double feed) {
        double dv = vm - 7.0;
        double df = feed - 3.9;
        double e = c[0] + c[1] * dv + c[2] * df;
        if (c.length > 3) {
            e += c[3] * dv * dv + c[4] * dv * df;
        }
        return e;
    }

    /** Ball height at horizontal distance {@code r}; NaN if it never gets there in 2 s. */
    private static double heightAt(TruthFlight f, double v, double el, double z0, double r, double[] out) {
        f.launch(0, 0, z0, v * Math.cos(el), 0, v * Math.sin(el), 0, 0, 0);
        if (!f.flyToPlane(r, 0, 0, -1, 0, 0, 2.0, out)) {
            return Double.NaN;
        }
        return out[2];
    }

    static double[] leastSquares(double[][] rows, double[] y, int n, int k) {
        double[][] a = new double[k][k + 1];
        for (int i = 0; i < n; i++) {
            for (int r = 0; r < k; r++) {
                for (int c = 0; c < k; c++) {
                    a[r][c] += rows[i][r] * rows[i][c];
                }
                a[r][k] += rows[i][r] * y[i];
            }
        }
        for (int c = 0; c < k; c++) {
            int piv = c;
            for (int r = c + 1; r < k; r++) {
                if (Math.abs(a[r][c]) > Math.abs(a[piv][c])) {
                    piv = r;
                }
            }
            double[] t = a[c];
            a[c] = a[piv];
            a[piv] = t;
            for (int r = 0; r < k; r++) {
                if (r != c) {
                    double f = a[r][c] / a[c][c];
                    for (int j = c; j <= k; j++) {
                        a[r][j] -= f * a[c][j];
                    }
                }
            }
        }
        double[] x = new double[k];
        for (int i = 0; i < k; i++) {
            x[i] = a[i][k] / a[i][i];
        }
        return x;
    }

    /** The contact law against its closed forms, over random incoming states with spin. */
    @Test
    public void v9GripSlideKnownAnswers() {
        SplittableRandom rng = new SplittableRandom(9L);
        int grips = 0;
        int slides = 0;
        for (int i = 0; i < 2000; i++) {
            double rb = rng.nextDouble(0.03, 0.05);
            double k = rng.nextDouble(0.4, 0.67);
            double e = rng.nextDouble(0.2, 0.8);
            double mu = rng.nextDouble(0.05, 1.0);
            double vt = rng.nextDouble(-5, 5);
            double vn = -rng.nextDouble(0.2, 6);
            double wy = rng.nextDouble(-200, 200);
            double[] s = {0, 0, rb, vt, 0, vn, 0, wy, 0};
            boolean grip = CellContact.impulse(s, 0, 0, 1, rb, k, e, mu);
            // slip u = vt - wy rb at the contact point, J_n = (1 + e)|vn|
            double u = vt - wy * rb;
            double jn = (1 + e) * Math.abs(vn);
            boolean expectGrip = mu * jn >= k / (1 + k) * Math.abs(u);
            assertEquals(expectGrip, grip);
            double vtExp;
            double wyExp;
            if (expectGrip) {
                vtExp = vt - k / (1 + k) * u;
                wyExp = wy + (k / (1 + k) * u) / (k * rb);   // rolling after: vt' = wy' rb
                assertEquals(vtExp, wyExp * rb, Math.abs(vtExp) * 0.01 + 1e-9);
                grips++;
            } else {
                double jt = mu * jn * Math.signum(u);
                vtExp = vt - jt;
                wyExp = wy + jt / (k * rb);
                slides++;
            }
            assertEquals(e * Math.abs(vn), s[5], Math.abs(e * vn) * 0.01 + 1e-12);
            assertEquals(vtExp, s[3], Math.abs(vtExp) * 0.01 + 1e-9);
            assertEquals(wyExp, s[7], Math.abs(wyExp) * 0.01 + 1e-6);
        }
        assertTrue(grips > 100 && slides > 100);
    }

    /** No tunneling: 10,000 hits at 12 to 18 m/s, edge-on and face-on, against the CELL's thinnest parts. */
    @Test
    public void v9NoTunnelingInFastHits() {
        int n = NIGHTLY ? 10000 : 10000;
        SplittableRandom rng = new SplittableRandom(99L);
        CellContact rib = new CellContact();
        rib.add(new ContactShape.Plate("rib", CellContact.RIB_RADIUS_M, 0.5, 0.3,
                0.0, -0.05, 0.0, 0.0, 0.05, 0.0, 0.0, 0.05, 0.3, 0.0, -0.05, 0.3));
        CellContact wall = new CellContact();
        wall.add(new ContactShape.Plate("wall", CellContact.WALL_RADIUS_M, 0.3, 0.35,
                0.0, -0.3, -0.3, 0.0, 0.3, -0.3, 0.0, 0.3, 0.6, 0.0, -0.3, 0.6));
        CellContact rim = new CellContact();
        rim.add(new ContactShape.Rim("rim", CellContact.RIM_RADIUS_M, 0.3, 0.35, 0.0, -0.3, 0.15, 0.0, 0.3, 0.15));
        CellContact[] scenes = {rib, wall, rim};
        TruthFlight f = new TruthFlight();
        double[] nrm = new double[3];
        int hits = 0;
        for (int i = 0; i < n; i++) {
            CellContact sc = scenes[i % 3];
            sc.resetCounters();
            double rb = i % 2 == 0 ? 0.0356 : 0.0457;
            f.ball(0.03, 2 * rb, 0.5, 0.0, 0.0, 0.635, RHO, 9.80665);
            double speed = rng.nextDouble(12.0, 18.0);
            double yy = rng.nextDouble(-0.04, 0.04);
            double zz = rng.nextDouble(0.1, 0.2);
            double ang = rng.nextDouble(-0.3, 0.3);
            f.launch(-0.25, yy, zz, speed * Math.cos(ang), speed * Math.sin(ang), 0.0, 0, 0, 0);
            for (int k = 0; k < 120; k++) {
                sc.advance(f, TruthFlight.STEP_S);
                // the center stays at least r_b + rounding from the core (1 mm slack), and never on a plate's far side
                ContactShape sh = sc.shape(0);
                double d = sh.dist(f.s[0], f.s[1], f.s[2], nrm) - rb - sh.rr;
                assertTrue("overlap " + d + " at hit " + i, d > -0.001);
                if (i % 3 != 2) {
                    assertTrue("tunneled at hit " + i, f.s[0] < 0.0 || Math.abs(f.s[1]) > 0.05 + rb
                            || f.s[2] > 0.3 + rb);
                }
            }
            if (sc.contacts > 0) {
                hits++;
            }
        }
        assertTrue("most launches hit: " + hits, hits > n * 0.9);
    }

    /** A report, not a gate: the three wheel-drain forms side by side. */
    @Test
    public void v9DrainFormsReported() throws IOException {
        ShotTruthWorld.RobotValues rv = ShotTruthWorld.RobotValues.fromRobot();
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.NOISE_OFF, 9L, rv);
        w.launchForm = ShotTruthWorld.LaunchForm.FRC449;
        TruthLaunch tl = ShotRig.RobotModel.truthLaunch();
        tl.noise = false;
        StringBuilder sb = new StringBuilder("| piece | rpm | feed (m/s) | exit (m/s) | 449 drop | FRS energy drop | "
                + "MoSim drop |\n|---|---|---|---|---|---|---|\n");
        for (int p = 0; p < 2; p++) {
            ShotTruthWorld.Ball ball = w.newBall(p, new ShotTruthWorld.Ball());
            for (double rpm : new double[] {1800, 2454, 3000}) {
                double omega = rpm * 2 * Math.PI / 60;
                double v = truthExit(tl, w, ball, p, omega, rv.feedDownMps);
                sb.append(String.format(Locale.ROOT, "| %s | %.0f | %.1f | %.2f | %.1f%% | %.1f%% | %.1f%% |%n",
                        p == 0 ? "POLLEN" : "NECTAR", rpm, rv.feedDownMps, v,
                        100 * (1 - tl.omegaAfter449 / omega), 100 * (1 - tl.omegaAfterEnergy / omega),
                        100 * (1 - tl.omegaAfterMoSim / omega)));
                assertTrue(tl.omegaAfter449 < omega && tl.omegaAfterEnergy < omega && tl.omegaAfterMoSim < omega);
            }
        }
        report("v9-drains", sb.toString());
    }

    private static void report(String name, String body) throws IOException {
        File dir = new File(ShotMonteCarlo.REPORT_DIR);
        if (!dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("cannot create " + dir);
        }
        try (Writer wr = new OutputStreamWriter(Files.newOutputStream(new File(dir, name + ".md").toPath()),
                StandardCharsets.UTF_8)) {
            wr.write("# Shot sim validation: " + name + "\n\n" + body + "\n");
        }
        System.out.println(body);
    }
}
