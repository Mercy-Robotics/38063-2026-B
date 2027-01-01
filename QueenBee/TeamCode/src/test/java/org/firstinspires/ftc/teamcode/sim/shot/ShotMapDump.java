package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.shot.AirSpec;
import org.firstinspires.ftc.teamcode.shot.BallSpec;
import org.firstinspires.ftc.teamcode.shot.LaunchModel;
import org.firstinspires.ftc.teamcode.shot.MovingShotSolver;
import org.firstinspires.ftc.teamcode.shot.NoShotReason;
import org.firstinspires.ftc.teamcode.shot.ShotInputs;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceLoader;
import org.firstinspires.ftc.teamcode.shot.ShotTrim;
import org.firstinspires.ftc.teamcode.shot.ShotUncertainty;
import org.firstinspires.ftc.teamcode.sim.SimShotSurfaces;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;

import java.io.File;
import java.io.PrintWriter;
import java.util.Locale;

/** A tool, not a test (maps/png.py draws its tables): maps P(make) of the real solver over the field for a still red robot, and what refuses it. */
public final class ShotMapDump {
    static final double STEP = 0.05;
    static final double MIN_P = 0.70;
    static final String[] VARIANTS = {"base", "approach90", "beta10", "approachAndBeta", "descent5to85", "arrive9",
            "sigmaModel0", "all"};

    static ShotParams params(int v) {
        ShotParams p = ShotParams.defaults();
        if (v == 1 || v == 3 || v == 7) p.approachLimitRad = Math.toRadians(89);
        if (v == 2 || v == 3 || v == 7) p.betaMinRad = Math.toRadians(10);
        if (v == 4 || v == 7) { p.descentMinRad = Math.toRadians(5); p.descentMaxRad = Math.toRadians(85); }
        if (v == 5 || v == 7) p.arriveMaxMps = 9;
        if (v == 6) { p.sigmaModelLatM = 0; p.sigmaModelVertM = 0; }
        return p;
    }

    public static void main(String[] args) throws Exception {
        File dir = new File(args[0]);
        dir.mkdirs();
        int n = (int) Math.floor(FieldConfig.FIELD_SIZE_M / STEP);
        System.out.println("case,variant,drivable,front,accepted,acceptedShareFront");
        for (int cellAud = 1; cellAud >= 0; cellAud--) {
            for (BallType piece : new BallType[]{BallType.POLLEN, BallType.OWN_NECTAR}) {
                for (int raised = 0; raised < 2; raised++) {
                    String name = (cellAud == 1 ? "aud" : "rear") + "-" + (piece == BallType.POLLEN ? "pollen" : "nectar")
                            + (raised == 1 ? "-raised" : "-down");
                    float[][] pm = null;
                    int[][] bits = null;
                    boolean[][][] okBy = new boolean[VARIANTS.length][n][n];
                    for (int v = 0; v < VARIANTS.length; v++) {
                        Solver s = new Solver(params(v), cellAud == 1, piece, raised == 1);
                        float[][] q = new float[n][n];
                        int[][] b = new int[n][n];
                        int drivable = 0, front = 0, acc = 0;
                        for (int i = 0; i < n; i++) {
                            for (int j = 0; j < n; j++) {
                                double x = (i + 0.5) * STEP, y = (j + 0.5) * STEP;
                                q[i][j] = -1;
                                if (!ShotSpots.isClear(x, y)) continue;
                                drivable++;
                                boolean inFront = cellAud == 1 ? y < s.aimY() : y > s.aimY();
                                if (inFront) front++;
                                ShotSolution o = s.solve(x, y);
                                q[i][j] = o.feasible ? (float) o.pMake : 0f;
                                b[i][j] = o.feasible ? 0 : o.noShotBits;
                                if (o.feasible && o.pMake >= MIN_P) { acc++; okBy[v][i][j] = true; }
                            }
                        }
                        System.out.printf(Locale.ROOT, "%s,%s,%d,%d,%d,%.3f%n", name, VARIANTS[v], drivable, front, acc,
                                acc / (double) front);
                        if (v == 0) {
                            pm = q;
                            bits = b;
                        }
                    }
                    write(dir, name, pm, bits, n);
                    why(name, pm, bits, n);
                }
            }
        }
    }

    /** The refused cells in front by the first limit that refused them. */
    static void why(String name, float[][] pm, int[][] bits, int n) {
        int[] c = new int[16];
        int low = 0;
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) {
                if (pm[i][j] < 0 || pm[i][j] >= MIN_P) continue;
                if (bits[i][j] == 0) low++;
                else c[Integer.numberOfTrailingZeros(bits[i][j])]++;
            }
        }
        StringBuilder s = new StringBuilder("why " + name + " lowP=" + low);
        for (int k = 0; k < 16; k++) if (c[k] > 0) s.append(' ').append(NoShotReason.name(1 << k)).append('=').append(c[k]);
        System.out.println(s);
    }

    static void write(File dir, String name, float[][] pm, int[][] bits, int n) throws Exception {
        try (PrintWriter w = new PrintWriter(new File(dir, name + ".csv"))) {
            w.println("x,y,pMake,noShotBits");
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                    if (pm[i][j] >= 0) w.printf(Locale.ROOT, "%.3f,%.3f,%.3f,%d%n", (i + 0.5) * STEP, (j + 0.5) * STEP, pm[i][j], bits[i][j]);
        }
    }

    static final class Solver {
        final ShotParams p;
        final HiveModel hive = new HiveModel();
        final MovingShotSolver solver;
        final ShotInputs in = new ShotInputs();
        final ShotSolution out = new ShotSolution();
        final BallType piece;
        final double liftM;

        Solver(ShotParams p, boolean aud, BallType piece, boolean raised) {
            this.p = p;
            this.piece = piece;
            this.liftM = raised ? QbConfig.Lift.SOFT_HIGH_M : 0;
            BallSpec pollen = BallSpec.of(BallType.POLLEN, p), nectar = BallSpec.of(BallType.OWN_NECTAR, p);
            AirSpec air = AirSpec.of(p);
            ShotSurfaceLoader loader = new ShotSurfaceLoader(new org.firstinspires.ftc.teamcode.core.Alerts());
            solver = new MovingShotSolver(p, SimShotSurfaces.COMMITTED.surface(0, loader, pollen, air),
                    SimShotSurfaces.COMMITTED.surface(1, loader, nectar, air),
                    SimShotSurfaces.COMMITTED.surface(2, loader, nectar, air), new LaunchModel(p, pollen, nectar),
                    new ShotUncertainty(p), new ShotTrim(p, false), null);
            hive.setShotParams(p);
            hive.assume(TagMap.HIVE_RED, aud);
        }

        double aimY() {
            hive.target(Alliance.RED, 0L, in.target);
            return in.target.aim.y;
        }

        /** A still robot, its back to the aim point, settled on the command. */
        ShotSolution solve(double x, double y) {
            return solve(x, y, 0.0);
        }

        /** The same with the robot turned {@code turnRad} from that. */
        ShotSolution solve(double x, double y, double turnRad) {
            solver.reset();
            double turret = 0, hood = 0.5 * (QbConfig.Hood.SOFT_LOW_RAD + QbConfig.Hood.SOFT_HIGH_RAD), wheel = 0;
            for (int k = 0; k < 12; k++) {
                fill(x, y, 0.02 * k);
                in.thetaRad += turnRad;
                in.turretRad = turret;
                in.hoodRad = hood;
                in.wheelRadPerS = wheel;
                in.wheelAtReleaseRadPerS = wheel;
                solver.step(in, out);
                if (!out.feasible) break;
                turret = out.turretRad;
                hood = out.hoodRad;
                wheel = out.wheelRadPerS;
            }
            return out;
        }

        void fill(double x, double y, double t) {
            in.reset();
            hive.target(Alliance.RED, (long) (t * 1e9), in.target);
            in.tNowS = t;
            in.poseValid = true;
            in.poseTrusted = true;
            in.xM = x;
            in.yM = y;
            in.thetaRad = StrictMath.atan2(y - in.target.aim.y, x - in.target.aim.x);
            in.velocityValid = true;
            in.velSdMps = 0.02;
            in.omegaSdRadPerS = Math.toRadians(1);
            in.covXX = 0.025 * 0.025;
            in.covYY = 0.025 * 0.025;
            in.covTT = Math.pow(Math.toRadians(0.5), 2);
            in.fixAgeS = 0.2;
            in.turretValid = true;
            in.turretZeroValid = true;
            in.hoodFeedbackValid = true;
            in.wheelValid = true;
            in.wheelVarRel = 0.01 * 0.01;
            in.liftKnown = true;
            in.liftM = liftM;
            in.piece = piece;
            in.ballStaged = true;
            in.gateKnown = true;
            in.batteryValid = true;
            in.batteryV = 12.6;
            in.imuValid = true;
        }
    }
}
