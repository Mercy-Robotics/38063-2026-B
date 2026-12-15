package org.firstinspires.ftc.teamcode.shotfit;

import java.io.BufferedReader;
import java.io.File;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.firstinspires.ftc.teamcode.shot.AirSpec;
import org.firstinspires.ftc.teamcode.shot.BallSpec;
import org.firstinspires.ftc.teamcode.shot.FlightModel;
import org.firstinspires.ftc.teamcode.shot.LaunchModel;
import org.firstinspires.ftc.teamcode.shot.ReleaseGeometry;
import org.firstinspires.ftc.teamcode.shot.ShotParams;

/**
 * The shot fit (SHOT-PHYSICS.md 17.2; M4-PLAN.md G13): tracked ball points from 240 fps video in, the flight and launch
 * coefficients out, with 95% intervals and the acceptance checks.
 * <p>
 * <b>Joint fit.</b> Levenberg-Marquardt over every usable shot of a session (at least 20): per shot, the launch state
 * in the shot plane at its first tracked frame (x, z, speed, angle: 4 unknowns); shared per piece, Cd and clScale (and
 * optionally one spin decay time). Each shot is flown with the robot's own {@link FlightModel} at 0.5 ms steps; a
 * tracked point's model position comes from the cubic Hermite curve between the two steps around its time. The
 * Jacobian is by forward differences (a shot's own unknowns touch only its own points). clScale is fitted for a piece
 * only when its shots carry spin (stripe counts, or the spin model from a logged wheel speed); otherwise it stays 0 and
 * the report says so.
 * <p>
 * <b>Then</b> (shots with a logged wheel speed, Queen Bee's shooter): each shot's state is flown back to the release
 * height of the CAD table ({@link ReleaseGeometry}) to get the exit speed and angle; exit speed over the main-wheel
 * surface speed gives eta, fitted per piece as {@code eta0 + eta1 (V_m - 7)} (plus {@code eta2 (V_feed - 3.9)} when the
 * session has both feed speeds) by least squares; the angle minus the table's geometric angle at the logged hood gives
 * dAlpha; the stripe spin over the no-slip spin gives spinEta. Every eta is checked against FRC 449's no-slip ceiling.
 * <p>
 * <b>Acceptance</b> (17.2; else repeat the session): Cd 95% interval within +/-0.03; clScale within +/-0.3; eta
 * residual spread at most 1.0%; dAlpha interval within +/-0.3 deg; every eta under the 449 ceiling; at least 20 shots.
 */
public final class ShotFit {
    public static final double STEP_S = 0.0005;
    public static final int MIN_SHOTS = 20;
    public static final int MIN_POINTS = 15;
    public static final double MAX_OFF_LINE_MM = 50.0;
    public static final double CD_CI_MAX = 0.03;
    public static final double CL_CI_MAX = 0.3;
    public static final double ETA_SD_MAX = 0.010;
    public static final double DALPHA_CI_MAX_RAD = Math.toRadians(0.3);

    private ShotFit() {
    }

    // ------------------------------------------------------------------ data

    /** One shot: the shots.csv row and its tracked points. */
    public static final class Shot {
        public String id = "";
        public String ballId = "";
        public int piece;
        public double massKg;
        public double diameterM;
        public int part = 2;
        public double wheelRadPerS = Double.NaN;
        public double hoodRad = Double.NaN;
        public double liftM = Double.NaN;
        public double feedMps = Double.NaN;
        public double spinRadPerS = Double.NaN;
        public double offLineMm;
        public boolean use = true;
        public String notes = "";
        public double[] t = new double[0];
        public double[] x = new double[0];
        public double[] z = new double[0];
        public String[] flag = new String[0];
        public int[] frame = new int[0];

        // results
        public double x0;
        public double z0;
        public double speed0;
        public double angle0;
        public double rmsM;
        public double exitMps = Double.NaN;
        public double exitAngleRad = Double.NaN;
        public double eta = Double.NaN;
        public double etaCeiling = Double.NaN;

        public boolean hasWheel() {
            return Double.isFinite(wheelRadPerS) && wheelRadPerS > 0;
        }

        public double feed() {
            if (Double.isFinite(feedMps)) {
                return feedMps;
            }
            ShotParams p = params();
            return Double.isFinite(liftM) && liftM >= 0.01 ? p.feedRaisedMps : p.feedDownMps;
        }

        /** Usable point count (flag blur dropped). */
        public int usable() {
            int n = 0;
            for (String f : flag) {
                if (!"blur".equals(f)) {
                    n++;
                }
            }
            return n;
        }
    }

    /** A filming session: session.csv values and the shots. */
    public static final class Session {
        public final Map<String, String> info = new LinkedHashMap<>();
        public final List<Shot> shots = new ArrayList<>();

        public double tempC() {
            return num(info.get("temp_c"), 20.0);
        }

        public double elevationM() {
            return num(info.get("elevation_m"), 0.0);
        }

        public double g() {
            return num(info.get("g_mps2"), AirSpec.G_STANDARD);
        }

        public AirSpec air() {
            return AirSpec.fromEvent(elevationM(), tempC(), g());
        }
    }

    /** Fit options. */
    public static final class Options {
        public boolean fitSpinDecay;
        public double spinDecayTauS;
        /** Also fit eta3 (V_m - 7)^2 and eta4 (V_m - 7)(V_feed - 3.9) (the V8 fallback; needs 6 or more shots). */
        public boolean fitEtaCurvature;
        public int maxIterations = 60;
    }

    /** What the fit found. */
    public static final class Result {
        public final double[] cd = {Double.NaN, Double.NaN};
        public final double[] cdCi = {Double.NaN, Double.NaN};
        public final double[] clScale = {0.0, 0.0};
        public final double[] clCi = {Double.NaN, Double.NaN};
        public final boolean[] pieceFitted = new boolean[2];
        public final boolean[] clFitted = new boolean[2];
        public double spinDecayTauS;
        public double spinDecayCi = Double.NaN;
        public final double[] eta0 = {Double.NaN, Double.NaN};
        public final double[] eta0Ci = {Double.NaN, Double.NaN};
        public final double[] eta1 = {0.0, 0.0};
        public final double[] eta1Ci = {Double.NaN, Double.NaN};
        public final double[] eta2 = {Double.NaN, Double.NaN};
        public final double[] eta3 = {Double.NaN, Double.NaN};
        public final double[] eta4 = {Double.NaN, Double.NaN};
        public final double[] etaResidualSdRel = {Double.NaN, Double.NaN};
        public final int[] etaShots = new int[2];
        public final double[] dAlphaRad = {Double.NaN, Double.NaN};
        public final double[] dAlphaCiRad = {Double.NaN, Double.NaN};
        public final double[] spinEta = {Double.NaN, Double.NaN};
        public boolean belowCeiling = true;
        public double rmsM;
        public int iterations;
        public boolean converged;
        public int shotsUsed;
        public final List<String> dropped = new ArrayList<>();
        public final List<String> failures = new ArrayList<>();
        public final List<Shot> shots = new ArrayList<>();

        public boolean accepted() {
            return failures.isEmpty();
        }

        public String report() {
            StringBuilder sb = new StringBuilder();
            sb.append(String.format(Locale.ROOT, "ShotFit: %d shots used, %d dropped, %d iterations (%s), point RMS "
                    + "%.2f mm%n", shotsUsed, dropped.size(), iterations, converged ? "converged" : "NOT converged",
                    rmsM * 1000));
            for (String d : dropped) {
                sb.append("  dropped ").append(d).append('\n');
            }
            for (int p = 0; p < 2; p++) {
                if (!pieceFitted[p]) {
                    continue;
                }
                String name = p == ShotParams.POLLEN ? "POLLEN" : "NECTAR";
                sb.append(String.format(Locale.ROOT, "%s Cd %.4f +/- %.4f%n", name, cd[p], cdCi[p]));
                sb.append(clFitted[p] ? String.format(Locale.ROOT, "%s clScale %.3f +/- %.3f%n", name, clScale[p],
                        clCi[p]) : name + " clScale not fitted (no spin in the shots); stays 0\n");
                if (etaShots[p] > 0) {
                    sb.append(String.format(Locale.ROOT, "%s eta0 %.4f +/- %.4f, eta1 %.5f +/- %.5f /(m/s)%s, residual "
                            + "spread %.2f%% (%d shots)%n", name, eta0[p], eta0Ci[p], eta1[p], eta1Ci[p],
                            (Double.isNaN(eta2[p]) ? "" : String.format(Locale.ROOT, ", eta2 %.5f", eta2[p]))
                                    + (Double.isNaN(eta3[p]) ? "" : String.format(Locale.ROOT, ", eta3 %.6f", eta3[p]))
                                    + (Double.isNaN(eta4[p]) ? "" : String.format(Locale.ROOT, ", eta4 %.6f", eta4[p])),
                            100 * etaResidualSdRel[p], etaShots[p]));
                    sb.append(String.format(Locale.ROOT, "%s dAlpha %.3f +/- %.3f deg%n", name,
                            Math.toDegrees(dAlphaRad[p]), Math.toDegrees(dAlphaCiRad[p])));
                    if (!Double.isNaN(spinEta[p])) {
                        sb.append(String.format(Locale.ROOT, "%s spinEta %.3f%n", name, spinEta[p]));
                    }
                }
            }
            if (spinDecayTauS > 0) {
                sb.append(String.format(Locale.ROOT, "spin decay %.2f s +/- %.2f%n", spinDecayTauS, spinDecayCi));
            }
            sb.append("Per shot (id, piece, x0, z0, speed, angle, RMS mm, exit, eta, 449 ceiling):\n");
            for (Shot s : shots) {
                sb.append(String.format(Locale.ROOT, "  %s %s %.4f %.4f %.3f %.3f deg %.2f %s %s %s%n", s.id,
                        s.piece == ShotParams.POLLEN ? "POLLEN" : "NECTAR", s.x0, s.z0, s.speed0,
                        Math.toDegrees(s.angle0), s.rmsM * 1000, fmt(s.exitMps), fmt(s.eta), fmt(s.etaCeiling)));
            }
            sb.append(accepted() ? "ACCEPTED\n" : "NOT ACCEPTED (repeat the session):\n");
            for (String f : failures) {
                sb.append("  ").append(f).append('\n');
            }
            return sb.toString();
        }
    }

    private static String fmt(double v) {
        return Double.isNaN(v) ? "-" : String.format(Locale.ROOT, "%.4f", v);
    }

    private static ShotParams paramsCache;

    static synchronized ShotParams params() {
        if (paramsCache == null) {
            paramsCache = ShotParams.defaults();
        }
        return paramsCache;
    }

    // ------------------------------------------------------------------ the fit

    /** Fits a session. Drops unusable shots first (use = no, off the line by more than 50 mm, under 15 points). */
    public static Result fit(Session session, Options opt) {
        Result res = new Result();
        List<Shot> shots = res.shots;
        for (Shot s : session.shots) {
            if (!s.use) {
                res.dropped.add(s.id + " (use = no)");
            } else if (s.offLineMm > MAX_OFF_LINE_MM) {
                res.dropped.add(s.id + " (off the line " + s.offLineMm + " mm)");
            } else if (s.usable() < MIN_POINTS) {
                res.dropped.add(s.id + " (" + s.usable() + " usable points)");
            } else {
                shots.add(s);
            }
        }
        res.shotsUsed = shots.size();
        if (shots.size() < MIN_SHOTS) {
            res.failures.add("only " + shots.size() + " usable shots (at least " + MIN_SHOTS + ")");
            if (shots.isEmpty()) {
                return res;
            }
        }
        AirSpec air = session.air();
        ShotParams prm = params();
        double r1 = 0.5 * QbConfig.Shooter.MAIN_WHEEL_DIAMETER_M;
        double r2 = 0.5 * QbConfig.Shooter.ROLLER_DIAMETER_M;
        double gr = QbConfig.Shooter.ROLLER_PER_MAIN_RATIO;
        // spin per shot: stripes, else the spin model from the logged wheel, else none
        double[] spin = new double[shots.size()];
        boolean[] pieceHasSpin = new boolean[2];
        for (int i = 0; i < shots.size(); i++) {
            Shot s = shots.get(i);
            res.pieceFitted[s.piece] = true;
            if (Double.isFinite(s.spinRadPerS)) {
                spin[i] = s.spinRadPerS;
            } else if (s.hasWheel()) {
                spin[i] = prm.spinEta(s.piece) * s.wheelRadPerS * (r1 - gr * r2) / s.diameterM;
            }
            if (spin[i] != 0.0) {
                pieceHasSpin[s.piece] = true;
            }
        }
        // shared unknowns: Cd and clScale per fitted piece, then the decay
        int[] cdIdx = {-1, -1};
        int[] clIdx = {-1, -1};
        int ns = 0;
        for (int p = 0; p < 2; p++) {
            if (res.pieceFitted[p]) {
                cdIdx[p] = ns++;
                if (pieceHasSpin[p]) {
                    clIdx[p] = ns++;
                    res.clFitted[p] = true;
                }
            }
        }
        int tauIdx = opt.fitSpinDecay ? ns++ : -1;
        int nShot = shots.size();
        int np = ns + 4 * nShot;
        double[] par = new double[np];
        for (int p = 0; p < 2; p++) {
            if (cdIdx[p] >= 0) {
                par[cdIdx[p]] = 0.5;
            }
        }
        if (tauIdx >= 0) {
            par[tauIdx] = opt.spinDecayTauS > 0 ? opt.spinDecayTauS : 3.0;
        }
        for (int i = 0; i < nShot; i++) {
            initialGuess(shots.get(i), air.gMps2, par, ns + 4 * i);
        }
        Model model = new Model(shots, spin, air, cdIdx, clIdx, tauIdx, opt.spinDecayTauS, ns);
        int m = model.residualCount();
        double[] r = new double[m];
        double ssr = model.residuals(par, r);
        double lambda = 1e-3;
        double[][] a = new double[np][np];
        double[] grad = new double[np];
        double[] trial = new double[np];
        double[] rTrial = new double[m];
        int it;
        boolean converged = false;
        for (it = 0; it < opt.maxIterations; it++) {
            model.normalEquations(par, r, a, grad);
            boolean improved = false;
            for (int tries = 0; tries < 12; tries++) {
                double[][] aa = new double[np][];
                for (int j = 0; j < np; j++) {
                    aa[j] = a[j].clone();
                    aa[j][j] += lambda * (a[j][j] > 0 ? a[j][j] : 1.0);
                }
                double[] step = solve(aa, negate(grad));
                if (step == null) {
                    lambda *= 10;
                    continue;
                }
                for (int j = 0; j < np; j++) {
                    trial[j] = par[j] + step[j];
                }
                if (tauIdx >= 0 && trial[tauIdx] < 0.05) {
                    trial[tauIdx] = 0.05;
                }
                double ssrT = model.residuals(trial, rTrial);
                if (ssrT < ssr) {
                    double rel = (ssr - ssrT) / ssr;
                    System.arraycopy(trial, 0, par, 0, np);
                    System.arraycopy(rTrial, 0, r, 0, m);
                    ssr = ssrT;
                    lambda = Math.max(lambda / 3.0, 1e-9);
                    improved = true;
                    if (rel < 1e-9) {
                        converged = true;
                    }
                    break;
                }
                lambda *= 4.0;
            }
            if (!improved) {
                converged = true;                  // no step lowers the sum: at the minimum to rounding
                break;
            }
            if (converged) {
                break;
            }
        }
        res.iterations = it + 1;
        res.converged = converged;
        res.rmsM = Math.sqrt(ssr / m);
        // covariance: s^2 (J^T J)^-1
        model.normalEquations(par, r, a, grad);
        double s2 = ssr / Math.max(1, m - np);
        double[][] cov = invert(a);
        for (int p = 0; p < 2; p++) {
            if (cdIdx[p] >= 0) {
                res.cd[p] = par[cdIdx[p]];
                res.cdCi[p] = cov == null ? Double.NaN : 1.96 * Math.sqrt(s2 * cov[cdIdx[p]][cdIdx[p]]);
            }
            if (clIdx[p] >= 0) {
                res.clScale[p] = par[clIdx[p]];
                res.clCi[p] = cov == null ? Double.NaN : 1.96 * Math.sqrt(s2 * cov[clIdx[p]][clIdx[p]]);
            }
        }
        if (tauIdx >= 0) {
            res.spinDecayTauS = par[tauIdx];
            res.spinDecayCi = cov == null ? Double.NaN : 1.96 * Math.sqrt(s2 * cov[tauIdx][tauIdx]);
        } else {
            res.spinDecayTauS = opt.spinDecayTauS;
        }
        double[] speedVar = new double[nShot];
        double[] angleVar = new double[nShot];
        for (int i = 0; i < nShot; i++) {
            Shot s = shots.get(i);
            int o = ns + 4 * i;
            s.x0 = par[o];
            s.z0 = par[o + 1];
            s.speed0 = par[o + 2];
            s.angle0 = par[o + 3];
            s.rmsM = model.shotRms(i, r);
            speedVar[i] = cov == null ? 0 : s2 * cov[o + 2][o + 2];
            angleVar[i] = cov == null ? 0 : s2 * cov[o + 3][o + 3];
        }
        launchFits(res, shots, spin, air, speedVar, angleVar, opt.fitEtaCurvature);
        acceptance(res);
        return res;
    }

    private static double[] negate(double[] g) {
        double[] o = new double[g.length];
        for (int i = 0; i < g.length; i++) {
            o[i] = -g[i];
        }
        return o;
    }

    /** Launch state guess from the first points: x and z of point 0, velocity from a short fit with gravity. */
    private static void initialGuess(Shot s, double g, double[] par, int o) {
        int k = Math.min(s.t.length, 8);
        double t0 = s.t[0];
        double sx = 0;
        double sxx = 0;
        double sz = 0;
        for (int i = 1; i < k; i++) {
            double dt = s.t[i] - t0;
            sx += dt * (s.x[i] - s.x[0]);
            sz += dt * (s.z[i] - s.z[0] + 0.5 * g * dt * dt);
            sxx += dt * dt;
        }
        double vx = sxx > 0 ? sx / sxx : 5.0;
        double vz = sxx > 0 ? sz / sxx : 5.0;
        par[o] = s.x[0];
        par[o + 1] = s.z[0];
        par[o + 2] = Math.hypot(vx, vz);
        par[o + 3] = Math.atan2(vz, vx);
    }

    /** eta, dAlpha, spinEta, and the 449 ceiling from the shots with a logged wheel speed. */
    private static void launchFits(Result res, List<Shot> shots, double[] spin, AirSpec air, double[] speedVar,
                                   double[] angleVar, boolean curvature) {
        ShotParams prm = params();
        double r1 = 0.5 * QbConfig.Shooter.MAIN_WHEEL_DIAMETER_M;
        double r2 = 0.5 * QbConfig.Shooter.ROLLER_DIAMETER_M;
        double gr = QbConfig.Shooter.ROLLER_PER_MAIN_RATIO;
        for (int p = 0; p < 2; p++) {
            List<double[]> rows = new ArrayList<>();
            List<Double> ys = new ArrayList<>();
            List<Double> ws = new ArrayList<>();
            List<Double> dAlpha = new ArrayList<>();
            double spinSum = 0;
            int spinN = 0;
            boolean[] feeds = new boolean[2];
            double feedA = Double.NaN;
            for (int i = 0; i < shots.size(); i++) {
                Shot s = shots.get(i);
                if (s.piece != p || !s.hasWheel()) {
                    continue;
                }
                double cd = res.cd[p];
                double cl = res.clScale[p];
                BallSpec b = new BallSpec(p == ShotParams.NECTAR ? BallType.OWN_NECTAR : BallType.POLLEN, s.diameterM,
                        s.massKg, prm.inertiaFactor(p), cd, cl, res.spinDecayTauS, 0, 0);
                double lift = Double.isFinite(s.liftM) ? s.liftM : 0.0;
                double zRel = Double.isFinite(s.hoodRad) ? ReleaseGeometry.releaseZM(p, s.hoodRad) + lift : s.z0;
                double[] back = flyBack(b, air, s.x0, s.z0, s.speed0 * Math.cos(s.angle0),
                        s.speed0 * Math.sin(s.angle0), zRel);
                s.exitMps = Math.hypot(back[0], back[1]);
                s.exitAngleRad = Math.atan2(back[1], back[0]);
                double vm = s.wheelRadPerS * r1;
                s.eta = s.exitMps / vm;
                double feed = s.feed();
                s.etaCeiling = LaunchModel.ideal449(b, s.wheelRadPerS, feed, 0.0, QbConfig.Shooter.INERTIA_MAIN_KG_M2,
                        r1, r2, gr, null) / vm;
                if (s.eta >= s.etaCeiling) {
                    res.belowCeiling = false;
                    res.failures.add(String.format(Locale.ROOT, "%s: eta %.4f at or above the 449 ceiling %.4f",
                            s.id, s.eta, s.etaCeiling));
                }
                if (Double.isNaN(feedA)) {
                    feedA = feed;
                } else if (Math.abs(feed - feedA) > 0.05) {
                    feeds[1] = true;
                }
                double dv = vm - LaunchModel.V_REF_MPS;
                double df = feed - LaunchModel.FEED_REF_MPS;
                rows.add(curvature ? new double[] {1.0, dv, df, dv * dv, dv * df} : new double[] {1.0, dv, df});
                ys.add(s.eta);
                double sv = Math.sqrt(Math.max(speedVar[i], 1e-8)) / vm;
                ws.add(1.0 / (sv * sv));
                if (Double.isFinite(s.hoodRad)) {
                    dAlpha.add(s.exitAngleRad - ReleaseGeometry.elevationRad(p, s.hoodRad));
                }
                if (Double.isFinite(s.spinRadPerS)) {
                    double ideal = s.wheelRadPerS * (r1 - gr * r2) / s.diameterM;
                    if (ideal != 0) {
                        spinSum += s.spinRadPerS / ideal;
                        spinN++;
                    }
                }
            }
            int n = rows.size();
            res.etaShots[p] = n;
            if (n == 0) {
                continue;
            }
            double vmMin = Double.MAX_VALUE;
            double vmMax = -Double.MAX_VALUE;
            for (double[] row : rows) {
                vmMin = Math.min(vmMin, row[1]);
                vmMax = Math.max(vmMax, row[1]);
            }
            int k = vmMax - vmMin > 0.5 && n >= 3 ? 2 : 1;
            if (feeds[1] && n >= 4) {
                k = 3;
            }
            if (curvature && n >= 6) {
                if (feeds[1]) {
                    k = 5;
                } else {
                    // no feed spread: eta2 and eta4 are not identifiable; keep columns 0, 1, 3
                    for (int i = 0; i < n; i++) {
                        double[] row = rows.get(i);
                        rows.set(i, new double[] {row[0], row[1], row[3]});
                    }
                    k = 3;
                }
            }
            final boolean noFeedCurv = curvature && n >= 6 && !feeds[1];
            double[][] cov = new double[k][k];
            double[] c = weightedLeastSquares(rows, ys, ws, k, cov);
            res.eta0[p] = c[0];
            res.eta1[p] = k > 1 ? c[1] : 0.0;
            if (noFeedCurv) {
                res.eta3[p] = c[2];
            } else {
                res.eta2[p] = k > 2 ? c[2] : Double.NaN;
                res.eta3[p] = k > 3 ? c[3] : Double.NaN;
                res.eta4[p] = k > 4 ? c[4] : Double.NaN;
            }
            double ss = 0;
            for (int i = 0; i < n; i++) {
                double[] row = rows.get(i);
                double f = 0;
                for (int q = 0; q < k; q++) {
                    f += c[q] * row[q];
                }
                double e = ys.get(i) - f;
                ss += e * e;
            }
            double sd = Math.sqrt(ss / Math.max(1, n - k));
            res.etaResidualSdRel[p] = sd / c[0];
            // intervals from the residual spread (the per-shot speed errors are inside it)
            double[][] uw = new double[k][k];
            List<Double> ones = new ArrayList<>();
            for (int i = 0; i < n; i++) {
                ones.add(1.0);
            }
            weightedLeastSquares(rows, ys, ones, k, uw);
            res.eta0Ci[p] = 1.96 * sd * Math.sqrt(uw[0][0]);
            res.eta1Ci[p] = k > 1 ? 1.96 * sd * Math.sqrt(uw[1][1]) : Double.NaN;
            if (!dAlpha.isEmpty()) {
                double mean = 0;
                for (double d : dAlpha) {
                    mean += d;
                }
                mean /= dAlpha.size();
                double v = 0;
                for (double d : dAlpha) {
                    v += (d - mean) * (d - mean);
                }
                double sdA = dAlpha.size() > 1 ? Math.sqrt(v / (dAlpha.size() - 1)) : Double.NaN;
                res.dAlphaRad[p] = mean;
                res.dAlphaCiRad[p] = 1.96 * sdA / Math.sqrt(dAlpha.size());
            }
            if (spinN > 0) {
                res.spinEta[p] = spinSum / spinN;
            }
        }
    }

    /** Flies a state back in time (drag and gravity, RK4 at 0.5 ms) until z falls to {@code zStop}; returns (vx, vz). */
    static double[] flyBack(BallSpec b, AirSpec air, double x, double z, double vx, double vz, double zStop) {
        double kCd = b.k(air) * b.cd;
        double g = b.gEff(air);
        double[] y = {x, z, vx, vz};
        double h = -STEP_S;
        for (int i = 0; i < 80 && y[1] > zStop; i++) {
            double[] prev = y.clone();
            y = rk4Back(y, h, kCd, g);
            if (y[1] <= zStop) {
                double f = (prev[1] - zStop) / (prev[1] - y[1]);
                return new double[] {prev[2] + f * (y[2] - prev[2]), prev[3] + f * (y[3] - prev[3])};
            }
        }
        return new double[] {y[2], y[3]};
    }

    private static double[] rk4Back(double[] y, double h, double kCd, double g) {
        double[] k1 = d4(y, kCd, g);
        double[] k2 = d4(add(y, k1, h / 2), kCd, g);
        double[] k3 = d4(add(y, k2, h / 2), kCd, g);
        double[] k4 = d4(add(y, k3, h), kCd, g);
        double[] o = new double[4];
        for (int i = 0; i < 4; i++) {
            o[i] = y[i] + h / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
        }
        return o;
    }

    private static double[] d4(double[] y, double kCd, double g) {
        double sp = Math.hypot(y[2], y[3]);
        return new double[] {y[2], y[3], -kCd * sp * y[2], -kCd * sp * y[3] - g};
    }

    private static double[] add(double[] y, double[] k, double s) {
        double[] o = new double[y.length];
        for (int i = 0; i < y.length; i++) {
            o[i] = y[i] + s * k[i];
        }
        return o;
    }

    private static void acceptance(Result res) {
        for (int p = 0; p < 2; p++) {
            if (!res.pieceFitted[p]) {
                continue;
            }
            String name = p == ShotParams.POLLEN ? "POLLEN" : "NECTAR";
            if (!(res.cdCi[p] <= CD_CI_MAX)) {
                res.failures.add(String.format(Locale.ROOT, "%s Cd interval +/-%.4f (at most %.2f)", name,
                        res.cdCi[p], CD_CI_MAX));
            }
            if (res.clFitted[p] && !(res.clCi[p] <= CL_CI_MAX)) {
                res.failures.add(String.format(Locale.ROOT, "%s clScale interval +/-%.3f (at most %.1f)", name,
                        res.clCi[p], CL_CI_MAX));
            }
            if (res.etaShots[p] > 0) {
                if (!(res.etaResidualSdRel[p] <= ETA_SD_MAX)) {
                    res.failures.add(String.format(Locale.ROOT, "%s eta residual spread %.2f%% (at most 1.0%%)",
                            name, 100 * res.etaResidualSdRel[p]));
                }
                if (!Double.isNaN(res.dAlphaCiRad[p]) && !(res.dAlphaCiRad[p] <= DALPHA_CI_MAX_RAD)) {
                    res.failures.add(String.format(Locale.ROOT, "%s dAlpha interval +/-%.3f deg (at most 0.3)", name,
                            Math.toDegrees(res.dAlphaCiRad[p])));
                }
            }
        }
        if (!res.converged) {
            res.failures.add("the fit did not converge");
        }
    }

    // ------------------------------------------------------------------ the model and its residuals

    /** The joint model: every shot flown with the robot's FlightModel at 0.5 ms. */
    static final class Model {
        private final List<Shot> shots;
        private final double[] spin;
        private final AirSpec air;
        private final int[] cdIdx;
        private final int[] clIdx;
        private final int tauIdx;
        private final double tauFixed;
        private final int ns;
        private final int[] rowStart;
        private final FlightModel[] fm = new FlightModel[2];
        private final Vec3 w = new Vec3();
        private final double[] prev = new double[6];
        private final double[] cur = new double[6];

        Model(List<Shot> shots, double[] spin, AirSpec air, int[] cdIdx, int[] clIdx, int tauIdx, double tauFixed,
              int ns) {
            this.shots = shots;
            this.spin = spin;
            this.air = air;
            this.cdIdx = cdIdx;
            this.clIdx = clIdx;
            this.tauIdx = tauIdx;
            this.tauFixed = tauFixed;
            this.ns = ns;
            rowStart = new int[shots.size() + 1];
            for (int i = 0; i < shots.size(); i++) {
                rowStart[i + 1] = rowStart[i] + 2 * shots.get(i).usable();
            }
            BallSpec dummy = new BallSpec(BallType.POLLEN, 0.07, 0.025, 0.635, 0.5, 0.0, 0.0, 0, 0);
            for (int p = 0; p < 2; p++) {
                fm[p] = new FlightModel(dummy, air, STEP_S, 1);
                fm[p].setRecordHistory(false);
                fm[p].setStopBelowFloor(false);
            }
        }

        int residualCount() {
            return rowStart[shots.size()];
        }

        double shotRms(int i, double[] r) {
            double s = 0;
            int n = 0;
            for (int j = rowStart[i]; j < rowStart[i + 1]; j++) {
                s += r[j] * r[j];
                n++;
            }
            return Math.sqrt(s / Math.max(1, n));
        }

        /** Fills the residuals of every shot; returns the sum of squares. */
        double residuals(double[] par, double[] r) {
            double ssr = 0;
            for (int i = 0; i < shots.size(); i++) {
                ssr += shotResiduals(i, par, r);
            }
            return ssr;
        }

        /** One shot's residuals (model minus tracked) into r at its rows; returns their sum of squares. */
        double shotResiduals(int i, double[] par, double[] r) {
            Shot s = shots.get(i);
            int p = s.piece;
            double cd = par[cdIdx[p]];
            double cl = clIdx[p] >= 0 ? par[clIdx[p]] : 0.0;
            double tau = tauIdx >= 0 ? par[tauIdx] : tauFixed;
            FlightModel f = fm[p];
            f.setBall(new BallSpec(p == ShotParams.NECTAR ? BallType.OWN_NECTAR : BallType.POLLEN, s.diameterM,
                    s.massKg, params().inertiaFactor(p), cd, cl, tau, 0, 0));
            int o = ns + 4 * i;
            double vx = par[o + 2] * Math.cos(par[o + 3]);
            double vz = par[o + 2] * Math.sin(par[o + 3]);
            FlightModel.backspin(vx, 0.0, vz, spin[i], w);
            f.setLaunch(par[o], 0.0, par[o + 1], vx, 0.0, vz, w.x, w.y, w.z);
            double t0 = s.t[0];
            f.state(cur);
            double tCur = 0.0;
            int row = rowStart[i];
            double ss = 0;
            for (int j = 0; j < s.t.length; j++) {
                if ("blur".equals(s.flag[j])) {
                    continue;
                }
                double tj = s.t[j] - t0;
                while (tCur < tj - 1e-12) {
                    System.arraycopy(cur, 0, prev, 0, 6);
                    f.step();
                    f.state(cur);
                    tCur += STEP_S;
                }
                double xm;
                double zm;
                if (tj <= 0.0) {
                    xm = cur[0];
                    zm = cur[2];
                } else {
                    // cubic Hermite between prev (tCur - h) and cur (tCur)
                    double u = (tj - (tCur - STEP_S)) / STEP_S;
                    double u2 = u * u;
                    double u3 = u2 * u;
                    double h00 = 2 * u3 - 3 * u2 + 1;
                    double h10 = u3 - 2 * u2 + u;
                    double h01 = -2 * u3 + 3 * u2;
                    double h11 = u3 - u2;
                    xm = h00 * prev[0] + h10 * STEP_S * prev[3] + h01 * cur[0] + h11 * STEP_S * cur[3];
                    zm = h00 * prev[2] + h10 * STEP_S * prev[5] + h01 * cur[2] + h11 * STEP_S * cur[5];
                }
                double ex = xm - s.x[j];
                double ez = zm - s.z[j];
                r[row++] = ex;
                r[row++] = ez;
                ss += ex * ex + ez * ez;
            }
            return ss;
        }

        /** J^T J and J^T r by forward differences (block structure: a shot's own unknowns touch only its rows). */
        void normalEquations(double[] par, double[] r, double[][] a, double[] grad) {
            int np = par.length;
            for (double[] row : a) {
                java.util.Arrays.fill(row, 0.0);
            }
            java.util.Arrays.fill(grad, 0.0);
            int m = r.length;
            // shared columns over all rows
            double[][] js = new double[ns][m];
            double[] rp = new double[m];
            for (int c = 0; c < ns; c++) {
                double h = step(c);
                double keep = par[c];
                par[c] = keep + h;
                residuals(par, rp);
                par[c] = keep;
                for (int k = 0; k < m; k++) {
                    js[c][k] = (rp[k] - r[k]) / h;
                }
            }
            for (int c = 0; c < ns; c++) {
                for (int d = c; d < ns; d++) {
                    double s = 0;
                    for (int k = 0; k < m; k++) {
                        s += js[c][k] * js[d][k];
                    }
                    a[c][d] = s;
                    a[d][c] = s;
                }
                double g = 0;
                for (int k = 0; k < m; k++) {
                    g += js[c][k] * r[k];
                }
                grad[c] = g;
            }
            // each shot's own 4 columns over its rows
            double[][] jo = new double[4][];
            for (int i = 0; i < shots.size(); i++) {
                int r0 = rowStart[i];
                int r1 = rowStart[i + 1];
                int o = ns + 4 * i;
                for (int q = 0; q < 4; q++) {
                    double h = q < 2 ? 1e-5 : (q == 2 ? 1e-4 : 1e-5);
                    double keep = par[o + q];
                    par[o + q] = keep + h;
                    shotResiduals(i, par, rp);
                    par[o + q] = keep;
                    jo[q] = new double[r1 - r0];
                    for (int k = r0; k < r1; k++) {
                        jo[q][k - r0] = (rp[k] - r[k]) / h;
                    }
                }
                for (int q = 0; q < 4; q++) {
                    for (int q2 = q; q2 < 4; q2++) {
                        double s = 0;
                        for (int k = 0; k < r1 - r0; k++) {
                            s += jo[q][k] * jo[q2][k];
                        }
                        a[o + q][o + q2] = s;
                        a[o + q2][o + q] = s;
                    }
                    double g = 0;
                    for (int k = 0; k < r1 - r0; k++) {
                        g += jo[q][k] * r[r0 + k];
                    }
                    grad[o + q] = g;
                    for (int c = 0; c < ns; c++) {
                        double s = 0;
                        for (int k = 0; k < r1 - r0; k++) {
                            s += js[c][r0 + k] * jo[q][k];
                        }
                        a[c][o + q] = s;
                        a[o + q][c] = s;
                    }
                }
            }
            if (np != ns + 4 * shots.size()) {
                throw new IllegalStateException("parameter count");
            }
        }

        private double step(int c) {
            return c == tauIdx ? 1e-2 : 1e-4;
        }
    }

    // ------------------------------------------------------------------ linear algebra (small, dense)

    /** Solves a x = b by Gaussian elimination with partial pivoting (a is overwritten); null if singular. */
    static double[] solve(double[][] a, double[] b) {
        int n = b.length;
        double[] x = b.clone();
        for (int c = 0; c < n; c++) {
            int piv = c;
            for (int r = c + 1; r < n; r++) {
                if (Math.abs(a[r][c]) > Math.abs(a[piv][c])) {
                    piv = r;
                }
            }
            if (Math.abs(a[piv][c]) < 1e-300) {
                return null;
            }
            double[] t = a[c];
            a[c] = a[piv];
            a[piv] = t;
            double tb = x[c];
            x[c] = x[piv];
            x[piv] = tb;
            for (int r = c + 1; r < n; r++) {
                double f = a[r][c] / a[c][c];
                if (f != 0.0) {
                    for (int j = c; j < n; j++) {
                        a[r][j] -= f * a[c][j];
                    }
                    x[r] -= f * x[c];
                }
            }
        }
        for (int r = n - 1; r >= 0; r--) {
            double s = x[r];
            for (int j = r + 1; j < n; j++) {
                s -= a[r][j] * x[j];
            }
            x[r] = s / a[r][r];
        }
        return x;
    }

    /** The inverse of a (not changed); null if singular. */
    static double[][] invert(double[][] a) {
        int n = a.length;
        double[][] inv = new double[n][n];
        for (int c = 0; c < n; c++) {
            double[][] aa = new double[n][];
            for (int j = 0; j < n; j++) {
                aa[j] = a[j].clone();
            }
            double[] e = new double[n];
            e[c] = 1.0;
            double[] col = solve(aa, e);
            if (col == null) {
                return null;
            }
            for (int r = 0; r < n; r++) {
                inv[r][c] = col[r];
            }
        }
        return inv;
    }

    /** Weighted least squares on the first k columns; fills cov with (X^T W X)^-1. */
    static double[] weightedLeastSquares(List<double[]> rows, List<Double> y, List<Double> w, int k,
                                         double[][] cov) {
        double[][] a = new double[k][k];
        double[] b = new double[k];
        for (int i = 0; i < rows.size(); i++) {
            double[] row = rows.get(i);
            double wi = w.get(i);
            for (int r = 0; r < k; r++) {
                for (int c = 0; c < k; c++) {
                    a[r][c] += wi * row[r] * row[c];
                }
                b[r] += wi * row[r] * y.get(i);
            }
        }
        double[][] inv = invert(a);
        if (inv == null) {
            double[] nan = new double[k];
            java.util.Arrays.fill(nan, Double.NaN);
            return nan;
        }
        for (int r = 0; r < k; r++) {
            System.arraycopy(inv[r], 0, cov[r], 0, k);
        }
        double[] x = new double[k];
        for (int r = 0; r < k; r++) {
            for (int c = 0; c < k; c++) {
                x[r] += inv[r][c] * b[c];
            }
        }
        return x;
    }

    // ------------------------------------------------------------------ files (data/shotfit/README.md)

    /** Reads a session folder: session.csv, shots.csv, points/<shot_id>.csv. */
    public static Session read(File dir) throws IOException {
        Session s = new Session();
        for (String[] row : csv(new File(dir, "session.csv"))) {
            if (row.length >= 2) {
                s.info.put(row[0].trim(), row[1].trim());
            }
        }
        List<String[]> rows = csv(new File(dir, "shots.csv"));
        String[] head = rows.get(0);
        for (int i = 1; i < rows.size(); i++) {
            String[] r = rows.get(i);
            Shot sh = new Shot();
            sh.id = col(head, r, "shot_id");
            sh.ballId = col(head, r, "ball_id");
            sh.piece = "NECTAR".equalsIgnoreCase(col(head, r, "piece")) ? ShotParams.NECTAR : ShotParams.POLLEN;
            sh.massKg = num(col(head, r, "mass_g"), Double.NaN) / 1000.0;
            sh.diameterM = num(col(head, r, "diameter_mm"), Double.NaN) / 1000.0;
            sh.part = (int) num(col(head, r, "part"), 2);
            double rpm = num(col(head, r, "wheel_feed_rpm"), Double.NaN);
            sh.wheelRadPerS = rpm * 2.0 * Math.PI / 60.0;
            sh.hoodRad = Math.toRadians(num(col(head, r, "hood_meas_deg"), Double.NaN));
            sh.liftM = num(col(head, r, "lift_mm"), Double.NaN) / 1000.0;
            sh.feedMps = num(col(head, r, "feed_mps"), Double.NaN);
            sh.spinRadPerS = num(col(head, r, "spin_rad_s"), Double.NaN);
            sh.offLineMm = num(col(head, r, "off_line_mm"), 0.0);
            sh.use = !"no".equalsIgnoreCase(col(head, r, "use"));
            sh.notes = col(head, r, "notes");
            if (Double.isNaN(sh.massKg) || Double.isNaN(sh.diameterM)) {
                throw new IOException("shots.csv: " + sh.id + " needs mass_g and diameter_mm");
            }
            File pf = new File(new File(dir, "points"), sh.id + ".csv");
            List<String[]> pts = csv(pf);
            String[] ph = pts.get(0);
            int n = pts.size() - 1;
            sh.t = new double[n];
            sh.x = new double[n];
            sh.z = new double[n];
            sh.flag = new String[n];
            sh.frame = new int[n];
            for (int j = 0; j < n; j++) {
                String[] q = pts.get(j + 1);
                sh.frame[j] = (int) num(col(ph, q, "frame"), j);
                sh.t[j] = num(col(ph, q, "t_s"), Double.NaN);
                sh.x[j] = num(col(ph, q, "x_m"), Double.NaN);
                sh.z[j] = num(col(ph, q, "z_m"), Double.NaN);
                String fl = col(ph, q, "flag");
                sh.flag[j] = fl.isEmpty() ? "ok" : fl;
                if (Double.isNaN(sh.t[j]) || Double.isNaN(sh.x[j]) || Double.isNaN(sh.z[j])) {
                    sh.flag[j] = "blur";
                }
            }
            s.shots.add(sh);
        }
        return s;
    }

    /** Writes a session in the README format (the synthetic fixture). */
    public static void write(Session s, File dir) throws IOException {
        File pts = new File(dir, "points");
        if (!pts.isDirectory() && !pts.mkdirs()) {
            throw new IOException("cannot create " + pts);
        }
        StringBuilder sb = new StringBuilder("key,value\n");
        for (Map.Entry<String, String> e : s.info.entrySet()) {
            sb.append(e.getKey()).append(',').append(e.getValue()).append('\n');
        }
        text(new File(dir, "session.csv"), sb.toString());
        sb = new StringBuilder("shot_id,ball_id,piece,mass_g,diameter_mm,part,wheel_feed_rpm,hood_meas_deg,lift_mm,"
                + "feed_mps,spin_rad_s,off_line_mm,use,notes\n");
        for (Shot sh : s.shots) {
            sb.append(String.format(Locale.ROOT, "%s,%s,%s,%.2f,%.2f,%d,%s,%s,%s,%s,%s,%.0f,%s,%s%n", sh.id, sh.ballId,
                    sh.piece == ShotParams.NECTAR ? "NECTAR" : "POLLEN", sh.massKg * 1000, sh.diameterM * 1000,
                    sh.part, opt(sh.wheelRadPerS * 60 / (2 * Math.PI), "%.1f"), opt(Math.toDegrees(sh.hoodRad), "%.2f"),
                    opt(sh.liftM * 1000, "%.0f"), opt(sh.feedMps, "%.2f"), opt(sh.spinRadPerS, "%.1f"), sh.offLineMm,
                    sh.use ? "yes" : "no", sh.notes));
            StringBuilder pb = new StringBuilder("shot_id,frame,t_s,x_m,z_m,stripe_deg,flag\n");
            for (int j = 0; j < sh.t.length; j++) {
                pb.append(String.format(Locale.ROOT, "%s,%d,%.6f,%.4f,%.4f,,%s%n", sh.id, sh.frame[j], sh.t[j], sh.x[j],
                        sh.z[j], sh.flag[j]));
            }
            text(new File(pts, sh.id + ".csv"), pb.toString());
        }
        text(new File(dir, "shots.csv"), sb.toString());
    }

    private static String opt(double v, String f) {
        return Double.isFinite(v) ? String.format(Locale.ROOT, f, v) : "";
    }

    private static void text(File f, String s) throws IOException {
        try (Writer w = new OutputStreamWriter(Files.newOutputStream(f.toPath()), StandardCharsets.UTF_8)) {
            w.write(s);
        }
    }

    private static List<String[]> csv(File f) throws IOException {
        List<String[]> out = new ArrayList<>();
        try (BufferedReader br = Files.newBufferedReader(f.toPath(), StandardCharsets.UTF_8)) {
            String line;
            while ((line = br.readLine()) != null) {
                if (line.trim().isEmpty() || line.startsWith("#")) {
                    continue;
                }
                out.add(line.split(",", -1));
            }
        }
        if (out.isEmpty()) {
            throw new IOException(f + " is empty");
        }
        return out;
    }

    private static String col(String[] head, String[] row, String name) {
        for (int i = 0; i < head.length; i++) {
            if (head[i].trim().equals(name)) {
                return i < row.length ? row[i].trim() : "";
            }
        }
        return "";
    }

    static double num(String s, double dflt) {
        if (s == null || s.trim().isEmpty()) {
            return dflt;
        }
        try {
            return Double.parseDouble(s.trim());
        } catch (NumberFormatException e) {
            return dflt;
        }
    }

    /** Writes the report next to the data. */
    public static File writeReport(Result r, File dir) throws IOException {
        File f = new File(dir, "fit-report.txt");
        text(f, r.report());
        return f;
    }
}
