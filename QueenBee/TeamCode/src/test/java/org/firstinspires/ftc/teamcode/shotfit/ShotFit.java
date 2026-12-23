package org.firstinspires.ftc.teamcode.shotfit;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.shot.AirSpec;
import org.firstinspires.ftc.teamcode.shot.BallSpec;
import org.firstinspires.ftc.teamcode.shot.LaunchModel;
import org.firstinspires.ftc.teamcode.shot.ReleaseGeometry;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.sim.shot.TruthLaunch;

/**
 * Fits the flight and launch coefficients to tracked ball points from 240 fps video, with 95% intervals. <p> First a
 * joint Levenberg-Marquardt fit over every usable shot: each shot's launch state (x, z, speed, angle at its first
 * tracked frame) plus, per piece, Cd and clScale (and optionally one spin decay time). clScale stays 0 for a piece
 * whose shots carry no spin. <p> Then, for shots with a logged wheel speed, each state is flown back to the release
 * height to get the exit speed and angle, which give eta, dAlpha, and spinEta. No eta may pass the no-slip ceiling. <p>
 * Acceptance limits are the constants below; a session that fails them must be repeated.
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

        /** Usable points (blurred ones dropped). */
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

    public static final class Session {
        public final Map<String, String> info = new LinkedHashMap<>();
        public final List<Shot> shots = new ArrayList<>();

        public double tempC() {
            return ShotFitIo.num(info.get("temp_c"), 20.0);
        }

        public double elevationM() {
            return ShotFitIo.num(info.get("elevation_m"), 0.0);
        }

        public double g() {
            return ShotFitIo.num(info.get("g_mps2"), AirSpec.G_STANDARD);
        }

        public AirSpec air() {
            return AirSpec.fromEvent(elevationM(), tempC(), g());
        }
    }

    public static final class Options {
        public boolean fitSpinDecay;
        public double spinDecayTauS;
        /** Also fit eta3 (V_m - 7)^2 and eta4 (V_m - 7)(V_feed - 3.9); needs 6 or more shots. */
        public boolean fitEtaCurvature;
        public int maxIterations = 60;
    }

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
                String name = pieceName(p);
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
                        pieceName(s.piece), s.x0, s.z0, s.speed0,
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

    static String pieceName(int piece) {
        return piece == ShotParams.POLLEN ? "POLLEN" : "NECTAR";
    }

    static BallSpec ball(Shot s, double cd, double clScale, double spinDecayTauS) {
        return new BallSpec(s.piece == ShotParams.NECTAR ? BallType.OWN_NECTAR : BallType.POLLEN, s.diameterM,
                s.massKg, params().inertiaFactor(s.piece), cd, clScale, spinDecayTauS, 0, 0);
    }

    private static ShotParams paramsCache;

    static synchronized ShotParams params() {
        if (paramsCache == null) {
            paramsCache = ShotParams.defaults();
        }
        return paramsCache;
    }

    /** Unusable shots are dropped first. */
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
        ShotFitModel model = new ShotFitModel(shots, spin, air, cdIdx, clIdx, tauIdx, opt.spinDecayTauS, ns);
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
            double[] minusGrad = new double[np];
            for (int j = 0; j < np; j++) {
                minusGrad[j] = -grad[j];
            }
            boolean improved = false;
            for (int tries = 0; tries < 12; tries++) {
                double[][] aa = new double[np][];
                for (int j = 0; j < np; j++) {
                    aa[j] = a[j].clone();
                    aa[j][j] += lambda * (a[j][j] > 0 ? a[j][j] : 1.0);
                }
                double[] step = LeastSquares.solve(aa, minusGrad);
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
                converged = true;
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
        double[][] cov = LeastSquares.invert(a);
        for (int p = 0; p < 2; p++) {
            if (cdIdx[p] >= 0) {
                res.cd[p] = par[cdIdx[p]];
                res.cdCi[p] = ci(cov, s2, cdIdx[p]);
            }
            if (clIdx[p] >= 0) {
                res.clScale[p] = par[clIdx[p]];
                res.clCi[p] = ci(cov, s2, clIdx[p]);
            }
        }
        if (tauIdx >= 0) {
            res.spinDecayTauS = par[tauIdx];
            res.spinDecayCi = ci(cov, s2, tauIdx);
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

    private static double ci(double[][] cov, double s2, int i) {
        return cov == null ? Double.NaN : 1.96 * Math.sqrt(s2 * cov[i][i]);
    }

    /** From the first points: position of point 0, velocity from a short fit with gravity. */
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
            boolean twoFeeds = false;
            double feedA = Double.NaN;
            for (int i = 0; i < shots.size(); i++) {
                Shot s = shots.get(i);
                if (s.piece != p || !s.hasWheel()) {
                    continue;
                }
                BallSpec b = ball(s, res.cd[p], res.clScale[p], res.spinDecayTauS);
                double lift = Double.isFinite(s.liftM) ? s.liftM : 0.0;
                double zRel = Double.isFinite(s.hoodRad) ? ReleaseGeometry.releaseZM(p, s.hoodRad) + lift : s.z0;
                double[] back = flyBack(b, air, s.x0, s.z0, s.speed0 * Math.cos(s.angle0),
                        s.speed0 * Math.sin(s.angle0), zRel);
                s.exitMps = Math.hypot(back[0], back[1]);
                s.exitAngleRad = Math.atan2(back[1], back[0]);
                double vm = s.wheelRadPerS * r1;
                s.eta = s.exitMps / vm;
                double feed = s.feed();
                double[] noSlip = new double[3];
                TruthLaunch.ideal449(s.wheelRadPerS, feed, 0.0, b.massKg, b.radiusM, b.inertiaFactor, r1, r2, gr,
                        QbConfig.Shooter.INERTIA_MAIN_KG_M2, noSlip);
                s.etaCeiling = noSlip[1] / vm;
                if (s.eta >= s.etaCeiling) {
                    res.belowCeiling = false;
                    res.failures.add(String.format(Locale.ROOT, "%s: eta %.4f at or above the 449 ceiling %.4f",
                            s.id, s.eta, s.etaCeiling));
                }
                if (Double.isNaN(feedA)) {
                    feedA = feed;
                } else if (Math.abs(feed - feedA) > 0.05) {
                    twoFeeds = true;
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
            if (twoFeeds && n >= 4) {
                k = 3;
            }
            if (curvature && n >= 6) {
                if (twoFeeds) {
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
            final boolean noFeedCurv = curvature && n >= 6 && !twoFeeds;
            double[][] cov = new double[k][k];
            double[] c = LeastSquares.weighted(rows, ys, ws, k, cov);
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
            LeastSquares.weighted(rows, ys, ones, k, uw);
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

    /** Flies a state back in time until z falls to {@code zStop}; returns (vx, vz). */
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
            String name = pieceName(p);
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
}
