package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;
import org.firstinspires.ftc.teamcode.sim.shot.TruthFlight;

/**
 * Every ball off the floor and both HIVEs, as rigid bodies: balls fly with drag and lift, hit the CELL walls, each
 * other, the robots, the field walls, and the tiles, and push back on the HIVE. A HIVE turns only from those pushes, its
 * own top-heavy balance, and its end dampers. FLOWER stacks, the shovel bed under them, and floor balls near
 * anything they can hit are bodies too. Sizes and
 * contact values: {@link SimTruth}. Body frame of a HIVE: x along the pivot,
 * a along the beam (rear positive), b up, angle phi (rad) with the audience CELL up positive. Frame F, SI.
 */
public final class AirPhysics {
    static final double STEP_S = 0.0005;
    /** Where another robot's made shot comes in: out from the pivot and above it (m). */
    private static final double SHOT_FROM_M = 0.68;
    private static final double SHOT_ABOVE_M = 0.63;
    static final double G = 9.80665;
    static final double SIDE_RAD = FieldConfig.HIVE_HALF_SWING_RAD;
    static final double SKIN_M = 0.001;
    static final double REST_MPS = 0.08;
    /** A slower ball starts nothing (m/s). */
    static final double CALM_MPS = 0.02;
    /** The FLOWER base plate: half its length along the wall, and out from the tube's axis. */
    private static final double PLATE_ALONG = 0.5 * FieldConfig.FLOWER_BRACKET_ALONG_WALL_M;
    private static final double PLATE_OUT = FieldConfig.FLOWER_AXIS_FROM_WALL_M;
    private static final double PLATE_REACH = Math.sqrt(PLATE_ALONG * PLATE_ALONG + PLATE_OUT * PLATE_OUT);
    private static final int HIST = 4096;

    /** A flat convex wall in the HIVE's body frame. */
    private static final class Plate {
        final double[][] v;
        final double[] n = new double[3];

        Plate(double[]... v) {
            this.v = v;
            double[] p = sub(v[1], v[0]);
            double[] q = sub(v[2], v[0]);
            n[0] = p[1] * q[2] - p[2] * q[1];
            n[1] = p[2] * q[0] - p[0] * q[2];
            n[2] = p[0] * q[1] - p[1] * q[0];
            double l = Math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
            for (int i = 0; i < 3; i++) {
                n[i] /= l;
            }
        }

        /** Distance from p; the unit vector from the wall to p goes to {@code out}. Past {@code far}: some distance over it. */
        double dist(double px, double py, double pz, double[] out, double far) {
            double d = (px - v[0][0]) * n[0] + (py - v[0][1]) * n[1] + (pz - v[0][2]) * n[2];
            if (Math.abs(d) > far) {
                return Math.abs(d);
            }
            double best = Double.MAX_VALUE;
            boolean in = true;
            for (int i = 0; i < v.length; i++) {
                double[] a = v[i];
                double[] b = v[(i + 1) % v.length];
                double ex = b[0] - a[0];
                double ey = b[1] - a[1];
                double ez = b[2] - a[2];
                double rx = px - a[0];
                double ry = py - a[1];
                double rz = pz - a[2];
                if ((ey * rz - ez * ry) * n[0] + (ez * rx - ex * rz) * n[1] + (ex * ry - ey * rx) * n[2] < 0.0) {
                    in = false;
                }
                double t = Math.max(0.0, Math.min(1.0, (rx * ex + ry * ey + rz * ez) / (ex * ex + ey * ey + ez * ez)));
                double cx = rx - t * ex;
                double cy = ry - t * ey;
                double cz = rz - t * ez;
                double m = Math.sqrt(cx * cx + cy * cy + cz * cz);
                if (m < best && m > 1e-9) {
                    best = m;
                    out[0] = cx / m;
                    out[1] = cy / m;
                    out[2] = cz / m;
                }
            }
            if (in) {
                double s = d < 0.0 ? -1.0 : 1.0;
                out[0] = s * n[0];
                out[1] = s * n[1];
                out[2] = s * n[2];
                return Math.abs(d);
            }
            return best;
        }
    }

    private static double[] sub(double[] a, double[] b) {
        return new double[]{a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    }

    private static double[] p(double x, double a, double b) {
        return new double[]{x, a, b};
    }

    private static final Plate[] PLATES = plates();
    private static final Plate[] PANELS = {new Plate(SimTruth.PANELS[0]), new Plate(SimTruth.PANELS[1])};

    private static Plate[] plates() {
        Plate[] out = new Plate[21];
        int k = 0;
        double w = SimTruth.HALF_W;
        for (int s = -1; s <= 1; s += 2) {
            double in = s * SimTruth.BACK_A;
            double lip = s * SimTruth.LIP_A;
            double roof = s * SimTruth.ROOF_A;
            out[k++] = new Plate(p(-w, in, SimTruth.FLOOR_B), p(w, in, SimTruth.FLOOR_B), p(w, lip, SimTruth.FLOOR_B), p(-w, lip, SimTruth.FLOOR_B));
            out[k++] = new Plate(p(-w, in, SimTruth.FLOOR_B), p(w, in, SimTruth.FLOOR_B), p(w, in, SimTruth.SIDE_B), p(0.0, in, SimTruth.PEAK_B), p(-w, in, SimTruth.SIDE_B));
            for (int e = -1; e <= 1; e += 2) {
                out[k++] = new Plate(p(e * w, roof, SimTruth.CAP_SIDE_B), p(e * w, lip, SimTruth.CAP_SIDE_B), p(0.0, lip, SimTruth.CAP_PEAK_B), p(0.0, roof, SimTruth.CAP_PEAK_B));
                double[][] bar = SimTruth.CORNER_BAR;
                double[] end = SimTruth.CORNER_BAR_A;
                out[k++] = new Plate(p(e * bar[0][0], s * end[0], bar[0][1]), p(e * bar[0][0], s * end[1], bar[0][1]),
                        p(e * bar[1][0], s * end[1], bar[1][1]), p(e * bar[1][0], s * end[0], bar[1][1]));
                out[k++] = new Plate(p(e * w, in, SimTruth.FLOOR_B), p(e * w, lip, SimTruth.FLOOR_B), p(e * w, lip, SimTruth.SIDE_B), p(e * w, in, SimTruth.SIDE_B));
                out[k++] = new Plate(p(e * w, in, SimTruth.SIDE_B), p(e * w, roof, SimTruth.SIDE_B), p(0.0, roof, SimTruth.PEAK_B), p(0.0, in, SimTruth.PEAK_B));
            }
        }
        out[k] = new Plate(p(-0.015, -SimTruth.BACK_A, SimTruth.FLOOR_B), p(0.015, -SimTruth.BACK_A, SimTruth.FLOOR_B), p(0.015, SimTruth.BACK_A, SimTruth.FLOOR_B),
                p(-0.015, SimTruth.BACK_A, SimTruth.FLOOR_B));
        return out;
    }

    private final double[] phi = new double[2];
    private final double[] om = new double[2];
    private final double[] stillS = new double[2];
    private final boolean[] audUp = new boolean[2];
    private final int[] tips = new int[2];
    /** When each HIVE last left a stop, and how long the swing took (s). */
    public final double[] leftS = new double[2];
    public final double[] swingS = new double[2];
    private final double[][] hist = new double[2][HIST];
    private final long[] histNs = new long[HIST];
    private int histN;
    private final Ball[] balls;
    private final ShotTruthWorld truth;
    private final double toppleNm;
    private final double wallCor;
    private final double wallMu;
    private final double[] nb = new double[3];
    private double timeS;
    /** The bail works as a bed up to here (deg); above, it swings through free air. */
    private static final double BED_MAX_DEG = 60.0;
    private double bailDeg = Double.NaN;
    private double bailRate;
    private final double[] stackStillS = new double[4];
    /** The other robots; one is there when its half side is not 0. */
    RobotTruth.Simple[] others = {};
    double[] otherHalf = {};
    /** A bumped FLOWER's shake: first speed (m/s), start (s), and its surface speed now. */
    private final double[][] shake = new double[4][2];
    private final double[] shakeS = {-1e9, -1e9, -1e9, -1e9};
    private final double[][] shakeNow = new double[4][2];
    /** Per robot (ours last): touching each FLOWER, and its speed one step ago. */
    private final boolean[][] touching = new boolean[5][4];
    private final double[][] before = new double[5][2];
    /** While measuring ({@link #depth}): the deepest overlap so far (m), and nothing moves. NaN: not measuring. */
    private double probe = Double.NaN;
    private double grow;
    private final Ball[] act;
    private int nAct;
    /** NECTAR our robot put in a FLOWER (G410), NECTAR it took out of one (G418), and balls it pushed off the field (G405). */
    int nectarIn;
    int nectarOut;
    int ejected;
    /** Our robot touches a ball that fell out of a tipped HIVE and has touched nothing else (G409). */
    boolean caughtSpill;
    /** Balls that came to rest in a red or blue up CELL after a launch. */
    public int made;

    AirPhysics(Ball[] balls, Hives start, long nowNs, ShotTruthWorld truth) {
        this.balls = balls;
        this.act = new Ball[balls.length];
        this.truth = truth;
        this.wallCor = truth.corCell;
        this.wallMu = truth.muCell;
        this.toppleNm = SimTruth.HIVE_TOPPLE_NM * truth.massMeanKg[0] / SimTruth.BALL_KG[0][1];
        for (int h = 0; h < 2; h++) {
            audUp[h] = start.audUpAt(h, nowNs);
            phi[h] = audUp[h] ? SIDE_RAD : -SIDE_RAD;
        }
        record(nowNs);
    }

    /** The HIVE center along the frame, from the frame's center. */
    static double centerX(int hive) {
        return (hive == Hives.RED ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M)
                - 0.5 * FieldConfig.FIELD_SIZE_M;
    }

    /** Puts a resting ball in {@code hive}'s up CELL at body-frame x. */
    void stage(Ball b, int hive, double x, double ahead) {
        double a = (audUp[hive] ? -1.0 : 1.0) * (SimTruth.BACK_A + b.radius() + ahead);
        double hb = SimTruth.FLOOR_B + b.radius() + 0.002;
        double c = StrictMath.cos(phi[hive]);
        double s = StrictMath.sin(phi[hive]);
        double v = a * c + hb * s;
        b.fly.launch(SimTruth.fieldX(centerX(hive) + x, v), SimTruth.fieldY(centerX(hive) + x, v),
                SimTruth.pivotZ - a * s + hb * c, 0, 0, 0, 0, 0, 0);
        b.where = Ball.Where.HIVE;
        publish(b);
    }

    /** Another robot's made shot: a real ball that drops into {@code hive}'s up CELL. */
    void drop(Ball b, int hive) {
        double side = audUp[hive] ? -1.0 : 1.0;
        double x = centerX(hive);
        double y = side * SHOT_FROM_M;
        b.fly.launch(SimTruth.fieldX(x, y), SimTruth.fieldY(x, y), SimTruth.pivotZ + SHOT_ABOVE_M, 0.0, -side * 2.4, -1.2, 0, 0, 0);
        b.where = Ball.Where.FLIGHT;
        b.lively = false;
        b.asleep = false;
        publish(b);
    }

    public boolean audUp(int hive) {
        return audUp[hive];
    }

    public int tips(int hive) {
        return tips[hive];
    }

    public boolean moving(int hive) {
        return Math.abs(Math.abs(phi[hive]) - SIDE_RAD) > StrictMath.toRadians(1.5) || Math.abs(om[hive]) > 0.05;
    }

    /** Well off its stop: a hit only jolts it. */
    boolean swinging(int hive) {
        return Math.abs(phi[hive]) < SIDE_RAD - StrictMath.toRadians(1.5);
    }

    /** Tip state (+1 audience up, -1 rear up) at a past or present time. */
    public double state(int hive, long tNs) {
        int i = histN - 1;
        int low = Math.max(0, histN - HIST);
        while (i > low && histNs[i % HIST] > tNs) {
            i--;
        }
        return Math.max(-1.0, Math.min(1.0, hist[hive][i % HIST] / SIDE_RAD));
    }

    /** The HIVE whose CELL holds the ball (hive * 2 + 0 audience, 1 rear), or -1. */
    public int cellOf(Ball b) {
        for (int h = 0; h < 2; h++) {
            double x = SimTruth.toFrameX(b.fly.s[0], b.fly.s[1]) - centerX(h);
            double y = SimTruth.toFrameY(b.fly.s[0], b.fly.s[1]);
            double z = b.fly.s[2] - SimTruth.pivotZ;
            double c = StrictMath.cos(phi[h]);
            double s = StrictMath.sin(phi[h]);
            double a = y * c - z * s;
            double hb = y * s + z * c;
            if (Math.abs(x) < SimTruth.HALF_W && Math.abs(a) > SimTruth.BACK_A && Math.abs(a) < SimTruth.LIP_A && hb > SimTruth.FLOOR_B && hb < SimTruth.PEAK_B) {
                return 2 * h + (a < 0.0 ? 0 : 1);
            }
        }
        return -1;
    }

    /** POLLEN, red NECTAR, and blue NECTAR resting in a CELL. */
    public void contents(int hive, boolean audience, int[] out) {
        out[0] = 0;
        out[1] = 0;
        out[2] = 0;
        for (Ball b : balls) {
            if (b.where == Ball.Where.HIVE && cellOf(b) == 2 * hive + (audience ? 0 : 1)) {
                out[b.piece == Ball.POLLEN ? 0 : b.color == Alliance.RED ? 1 : 2]++;
            }
        }
    }

    void step(double h, long endNs, RobotTruth robot) {
        int n = Math.max(1, (int) Math.ceil(h / STEP_S - 1e-9));
        ours = robot;
        caughtSpill = false;
        double to = robot == null ? 180.0 : robot.shovelAlphaDeg();
        bailRate = Double.isNaN(bailDeg) ? 0.0 : StrictMath.toRadians(to - bailDeg) / h;
        bailDeg = to;
        nAct = 0;
        for (Ball b : balls) {
            if (b.live()) {
                act[nAct++] = b;
            }
        }
        for (int i = 0; i < others.length; i++) {
            if (otherHalf[i] > 0.0) {
                bump(i, others[i], otherHalf[i]);
            }
        }
        if (robot != null) {
            bump(4, robot, IntakeCapture.HALF_LENGTH_M);
        }
        for (Ball b : balls) {
            b.fromX = b.fly.s[0];
            b.fromY = b.fly.s[1];
            b.byX = 0.0;
            b.byY = 0.0;
        }
        for (int i = 0; i < n; i++) {
            substep(h / n, robot);
        }
        for (Ball b : balls) {
            // a ball that a robot pushed has the speed it was pushed at
            double[] q = b.fly.s;
            double vx = (q[0] - b.fromX) / h;
            double vy = (q[1] - b.fromY) / h;
            if (b.live() && b.driven && Ball.pushed(vx, vy, q[3], q[4])) {
                // no more than the push itself: being moved out of a fixed part gives no speed
                double most = Math.max(Math.hypot(b.byX, b.byY) / h, Math.hypot(q[3], q[4]));
                double keep = Math.min(Ball.keep(Math.hypot(vx, vy), q[3], q[4]), most / Math.hypot(vx, vy));
                q[3] = keep * vx;
                q[4] = keep * vy;
            }
        }
        for (Ball b : balls) {
            if (b.where == Ball.Where.HIVE || b.where == Ball.Where.FLIGHT) {
                int cell = cellOf(b);
                boolean up = cell >= 0 && audUp[cell / 2] == (cell % 2 == 0);
                if (b.where == Ball.Where.FLIGHT && up && !moving(cell / 2) && b.fly.speed() < 0.5) {
                    b.where = Ball.Where.HIVE;
                    made += b.shot ? 1 : 0;
                    b.shot = false;
                } else if (b.shot && b.where == Ball.Where.FLIGHT && cell >= 0 && swinging(cell / 2)) {
                    made++; // it went in, and the HIVE swung before it came to rest
                    b.shot = false;
                } else if (b.where == Ball.Where.HIVE && cell < 0) {
                    b.where = Ball.Where.FLIGHT;
                    b.spilling = true;
                }
                publish(b);
            }
            boolean floor = b.where == Ball.Where.FLOOR && b.lively;
            if (floor || b.where == Ball.Where.FLIGHT || b.where == Ball.Where.FLOWER || b.where == Ball.Where.BED) {
                int f = tubeOf(b);
                boolean was = b.where == Ball.Where.FLOWER;
                if (f >= 0) {
                    nectarIn += !was && b.where != Ball.Where.BED && b.piece == Ball.NECTAR && (b.shot || b.driven) ? 1 : 0;
                    b.spilling = false;
                    b.where = Ball.Where.FLOWER;
                    b.lively = false;
                    b.flower = f;
                    b.shot = false;
                } else if (b.where == Ball.Where.FLOWER || b.where == Ball.Where.BED) {
                    b.where = robot != null && bailDeg < BED_MAX_DEG && ahead(b, robot) < bedTipX() + b.radius()
                            && Math.abs(aside(b, robot)) < SimTruth.BED_HALF_Y_M ? Ball.Where.BED : Ball.Where.FLIGHT;
                    b.asleep = false;
                }
                nectarOut += was && f < 0 && b.piece == Ball.NECTAR && b.where == Ball.Where.BED ? 1 : 0;
                publish(b);
                ground(b, h, endNs, robot);
            }
        }
        for (Ball b : balls) {
            b.driven &= !b.live();
        }
        for (int f = 0; f < 4; f++) {
            boolean still = robot == null || Math.hypot(robot.xM() - SimTruth.flowerX[f], robot.yM() - SimTruth.flowerY[f]) > 0.5;
            for (Ball b : balls) {
                still &= b.where != Ball.Where.FLOWER || b.flower != f || b.asleep || b.fly.speed() < 0.05;
            }
            stackStillS[f] = still ? stackStillS[f] + h : 0.0;
            for (Ball b : balls) {
                if (b.where == Ball.Where.FLOWER && b.flower == f) {
                    rest(b, stackStillS[f] > 1.0);
                }
            }
        }
        record(endNs);
    }

    /** Names a ball that is down on the tiles, lets it go to the plain floor roll when nothing is near, or counts it out. */
    private void ground(Ball b, double h, long endNs, RobotTruth robot) {
        double[] w = SimTruth.wall;
        double r = b.radius();
        boolean down = b.z < r + FieldConfig.FLOWER_BASE_PLATE_TOP_M + 0.001 && Math.abs(b.fly.s[5]) < 0.35;
        if (b.x < w[0] || b.x > w[1] || b.y < w[2] || b.y > w[3]) {
            if (down && b.outNs == Long.MIN_VALUE) {
                b.outNs = endNs;
                ejected += b.shot || !b.swept ? 0 : 1;
                b.swept = false;
            }
            if (b.outNs != Long.MIN_VALUE && endNs >= b.outNs + (long) (SimTruth.RETURN_S * 1e9)) {
                b.where = Ball.Where.OUT;                 // a person picks it up
            }
            return;
        }
        b.outNs = Long.MIN_VALUE;
        if (b.where == Ball.Where.FLIGHT && down) {
            b.where = Ball.Where.FLOOR;
            b.lively = true;
            b.shot = false;
            b.spilling = false;
            b.missedCapture = false;
        }
        if (b.where == Ball.Where.FLOOR && b.z < r + 0.001 && Math.abs(b.fly.s[5]) < 0.05 && !stirred(b, 0.03, h, robot)
                && !BallWorld.meetsWall(b, h)) {
            b.lively = false;
            b.z = r;
            b.ux = b.fly.s[7] * r;
            b.uy = -b.fly.s[6] * r;
        }
    }

    private static void rest(Ball b, boolean on) {
        b.asleep = on;
        if (on) {
            java.util.Arrays.fill(b.fly.s, 3, 9, 0.0);
        }
    }

    /** Runs every body until it rests, before anything is seen; time does not pass. */
    void settle(long tNs) {
        for (int i = 0; i < 600; i++) {
            step(0.002, tNs, null);
        }
        bailDeg = Double.NaN;
    }

    /** A robot that drives into a FLOWER shakes it. */
    private void bump(int k, RobotTruth t, double half) {
        double c = StrictMath.cos(t.headingRad());
        double s = StrictMath.sin(t.headingRad());
        for (int f = 0; f < 4; f++) {
            double dx = SimTruth.flowerX[f] - t.xM();
            double dy = SimTruth.flowerY[f] - t.yM();
            double ox = Math.max(0.0, Math.abs(c * dx + s * dy) - half);
            double oy = Math.max(0.0, Math.abs(c * dy - s * dx) - half);
            boolean touch = Math.hypot(ox, oy) < SimTruth.RING_R + 0.005;
            if (touch && !touching[k][f]) {
                shake[f][0] = SimTruth.SHAKE_SHARE * before[k][0];
                shake[f][1] = SimTruth.SHAKE_SHARE * before[k][1];
                shakeS[f] = timeS;
                stackStillS[f] = 0.0;
                for (Ball b : balls) {
                    b.asleep &= b.where != Ball.Where.FLOWER || b.flower != f;
                }
            }
            touching[k][f] = touch;
        }
        before[k][0] = t.vxMps();
        before[k][1] = t.vyMps();
    }

    /** True when (x, y) is inside the square of half side {@code half} around a robot. */
    static boolean inside(RobotTruth t, double x, double y, double half) {
        double c = StrictMath.cos(t.headingRad());
        double s = StrictMath.sin(t.headingRad());
        double dx = x - t.xM();
        double dy = y - t.yM();
        return Math.abs(c * dx + s * dy) < half && Math.abs(c * dy - s * dx) < half;
    }

    /** Puts a plain floor ball's body where the ball is, to measure from. */
    private static void place(Ball b) {
        if (!b.live()) {
            b.fly.launch(b.x, b.y, b.radius(), 0, 0, 0, 0, 0, 0);
        }
    }

    /** Within {@code m} of something it can hit in the next {@code h} s, with either of them moving. */
    boolean stirred(Ball b, double m, double h, RobotTruth robot) {
        place(b);
        double v = b.speedMps();
        if (robot != null && bailDeg < BED_MAX_DEG && ahead(b, robot) > 0.1 && ahead(b, robot) < 0.5
                && Math.abs(aside(b, robot)) < SimTruth.BED_HALF_Y_M + 0.05) {
            return true;
        }
        double r = b.radius();
        for (int f = 0; f < 4 && v > CALM_MPS; f++) {
            if (Math.hypot(b.x - SimTruth.flowerX[f], b.y - SimTruth.flowerY[f]) < PLATE_REACH + r + m) {
                return true;
            }
        }
        // a moving robot pushes plain balls in 2D; a standing one is hit in 3D
        for (int i = 0; i < others.length && v > CALM_MPS; i++) {
            if (otherHalf[i] > 0.0 && Math.hypot(others[i].vx, others[i].vy) < CALM_MPS
                    && inside(others[i], b.x, b.y, otherHalf[i] + r + m + h * v)) {
                return true;
            }
        }
        if (v > CALM_MPS) {
            probe = 0.0;
            grow = m;
            frame(b);
            boolean near = probe > 0.0;
            grow = 0.0;
            probe = Double.NaN;
            if (near) {
                return true;
            }
        }
        for (Ball o : balls) {
            double reach = r + o.radius() + m + h * (v + FASTEST_MPS);
            if (Math.abs(b.x - o.x) > reach || Math.abs(b.y - o.y) > reach || o == b || o.where != Ball.Where.FLOOR && !o.live()) {
                continue;
            }
            double vo = o.speedMps();
            double dz = b.fly.s[2] - (o.live() ? o.fly.s[2] : o.radius());
            double d = Math.sqrt((b.x - o.x) * (b.x - o.x) + (b.y - o.y) * (b.y - o.y) + dz * dz) - r - o.radius();
            if ((v > CALM_MPS || vo > CALM_MPS) && d < m + h * (v + vo) || d < -0.0005 && (b.live() || o.live())) {
                return true;
            }
        }
        return false;
    }

    /** No ball goes faster (m/s): a ball farther away than this brings it cannot be met in this step. */
    private static final double FASTEST_MPS = 25.0;

    /** How deep a ball is in any solid now (m; 0: in none). Other balls are not counted. */
    double depth(Ball b, RobotTruth robot) {
        place(b);
        probe = 0.0;
        if (b.where == Ball.Where.HIVE || b.where == Ball.Where.FLIGHT) {
            hives(b, 0);
        }
        flowers(b, 0);
        if (bailDeg < BED_MAX_DEG) {
            bed(b, robot, 0);
        }
        tile(b, 0);
        if (b.where != Ball.Where.FLOWER && b.where != Ball.Where.BED) {
            field(b, robot, 0.0);
        }
        double d = probe;
        probe = Double.NaN;
        return d;
    }

    private void record(long ns) {
        histNs[histN % HIST] = ns;
        hist[0][histN % HIST] = phi[0];
        hist[1][histN % HIST] = phi[1];
        histN++;
    }

    private static void publish(Ball b) {
        b.x = b.fly.s[0];
        b.y = b.fly.s[1];
        b.z = b.fly.s[2];
        b.vx = b.fly.s[3];
        b.vy = b.fly.s[4];
    }

    /** Energy of both HIVEs, their stops, and every live ball (J), for the tests. */
    double energyJ() {
        double e = 0.0;
        for (int h = 0; h < 2; h++) {
            double over = Math.max(0.0, Math.abs(phi[h]) - SIDE_RAD);
            e += 0.5 * SimTruth.HIVE_INERTIA * om[h] * om[h] + toppleNm * StrictMath.cos(phi[h])
                    + 0.5 * SimTruth.STOP_K * over * over;
        }
        for (Ball b : balls) {
            if (b.live()) {
                double[] q = b.fly.s;
                double m = b.fly.massKg();
                double r = b.radius();
                e += m * G * q[2] + 0.5 * m * (q[3] * q[3] + q[4] * q[4] + q[5] * q[5])
                        + 0.5 * b.fly.inertiaFactor() * m * r * r * (q[6] * q[6] + q[7] * q[7] + q[8] * q[8]);
            }
        }
        return e;
    }

    private static boolean live(Ball b) {
        return b.live() && !b.asleep;
    }

    /** Puts POLLEN {@code i} of a stack in FLOWER {@code f}, a little off the axis; it settles by itself. */
    void stack(Ball b, int f, int i) {
        double a = 2.1 * f + 2.6 * i;
        double r = b.radius();
        b.fly.launch(SimTruth.flowerX[f] + 0.002 * StrictMath.cos(a), SimTruth.flowerY[f] + 0.002 * StrictMath.sin(a),
                r + 2.02 * r * i, 0, 0, 0, 0, 0, 0);
        b.flower = f;
        b.asleep = false;
        publish(b);
    }

    /** Robot-frame x of a ball (m ahead of the robot's center). */
    static double ahead(Ball b, RobotTruth t) {
        return StrictMath.cos(t.headingRad()) * (b.fly.s[0] - t.xM()) + StrictMath.sin(t.headingRad()) * (b.fly.s[1] - t.yM());
    }

    private static double aside(Ball b, RobotTruth t) {
        return -StrictMath.sin(t.headingRad()) * (b.fly.s[0] - t.xM()) + StrictMath.cos(t.headingRad()) * (b.fly.s[1] - t.yM());
    }

    /** The FLOWER whose tube holds the ball's center, or -1. */
    private static int tubeOf(Ball b) {
        for (int f = 0; f < 4; f++) {
            double dx = b.fly.s[0] - SimTruth.flowerX[f];
            double dy = b.fly.s[1] - SimTruth.flowerY[f];
            if (dx * dx + dy * dy < SimTruth.LOW_R * SimTruth.LOW_R && b.fly.s[2] < SimTruth.tubeTopZ) {
                return f;
            }
        }
        return -1;
    }

    private void substep(double dt, RobotTruth robot) {
        timeS += dt;
        for (int f = 0; f < 4; f++) {
            double t = timeS - shakeS[f];
            double k = t > 1.0 ? 0.0 : StrictMath.exp(-t / SimTruth.SHAKE_DECAY_S)
                    * StrictMath.cos(2.0 * StrictMath.PI * SimTruth.SHAKE_HZ * t);
            shakeNow[f][0] = k * shake[f][0];
            shakeNow[f][1] = k * shake[f][1];
        }
        for (Ball b : balls) {
            if (live(b)) {
                b.fly.step(dt);
                b.inVz = b.fly.s[5];
            }
        }
        for (int h = 0; h < 2; h++) {
            if (stillS[h] > 1.0) {
                continue;
            }
            double over = Math.abs(phi[h]) - SIDE_RAD;
            double t = toppleNm * StrictMath.sin(phi[h]) - SimTruth.PIVOT_DRAG * om[h];
            if (over > 0.0) {
                t -= Math.signum(phi[h]) * SimTruth.STOP_K * over + SimTruth.STOP_C * om[h];
            }
            om[h] += t / SimTruth.HIVE_INERTIA * dt;
            phi[h] += om[h] * dt;
            if (audUp[h] == phi[h] > 0.0 && Math.abs(phi[h]) > SIDE_RAD - 0.02) {
                leftS[h] = timeS;
            }
            if (audUp[h] != phi[h] > 0.0 && Math.abs(phi[h]) >= SIDE_RAD) {
                audUp[h] = !audUp[h];
                tips[h]++;
                swingS[h] = timeS - leftS[h];
            }
        }
        for (int pass = 0; pass < 6; pass++) {
            for (int i = 0; i < nAct; i++) {
                Ball b = act[i];
                if (!b.live()) {
                    continue;
                }
                if (!b.asleep) {
                    if (b.where == Ball.Where.HIVE || b.where == Ball.Where.FLIGHT) {
                        hives(b, pass);
                    }
                    if (b.where != Ball.Where.HIVE) {
                        flowers(b, pass);
                        if (robot != null && bailDeg < BED_MAX_DEG) {
                            bed(b, robot, pass);
                        }
                        if (b.where != Ball.Where.FLIGHT) {
                            tile(b, pass);
                        }
                    }
                }
                for (int j = i + 1; j < nAct; j++) {
                    Ball o = act[j];
                    if (o.live() && !(b.asleep && o.asleep)) {
                        pair(b, o, pass);
                    }
                }
            }
        }
        for (int h = 0; h < 2; h++) {
            boolean still = Math.abs(om[h]) < 0.01;
            for (Ball b : balls) {
                if (b.where == Ball.Where.HIVE && cellOf(b) / 2 == h && b.fly.speed() > 0.03
                        || b.where == Ball.Where.FLIGHT && near(b, h)) {
                    still = false;
                }
            }
            stillS[h] = still ? stillS[h] + dt : 0.0;
            for (Ball b : balls) {
                if (b.where == Ball.Where.HIVE && cellOf(b) / 2 == h) {
                    rest(b, stillS[h] > 1.0);
                }
            }
        }
        for (Ball b : balls) {
            if (live(b) && b.where != Ball.Where.FLOWER && b.where != Ball.Where.BED) {
                field(b, robot, dt);
            }
        }
    }

    private static boolean near(Ball b, int h) {
        double x = SimTruth.toFrameX(b.fly.s[0], b.fly.s[1]) - centerX(h);
        double y = SimTruth.toFrameY(b.fly.s[0], b.fly.s[1]);
        double z = b.fly.s[2] - SimTruth.pivotZ;
        return x * x + y * y + z * z < 0.64;
    }

    private void hives(Ball b, int pass) {
        for (int h = 0; h < 2; h++) {
            if (!near(b, h)) {
                continue;
            }
            double[] q = b.fly.s;
            double c = StrictMath.cos(phi[h]);
            double s = StrictMath.sin(phi[h]);
            for (Plate w : PLATES) {
                double y = SimTruth.toFrameY(q[0], q[1]);
                double z = q[2] - SimTruth.pivotZ;
                double gap = w.dist(SimTruth.toFrameX(q[0], q[1]) - centerX(h), y * c - z * s, y * s + z * c, nb,
                        b.radius() + 2.0 * SKIN_M) - b.radius() - SKIN_M;
                if (gap < 0.0) {
                    double nx = nb[0];
                    double ny = nb[1] * c + nb[2] * s;
                    double nz = -nb[1] * s + nb[2] * c;
                    double ry = y - b.radius() * ny;
                    double rz = z - b.radius() * nz;
                    double arm = ny * rz - nz * ry;
                    double wx = SimTruth.frameCos * nx - SimTruth.frameSin * ny;
                    double wy = SimTruth.frameSin * nx + SimTruth.frameCos * ny;
                    double jn = contact(b, wx, wy, nz, -SimTruth.frameSin * om[h] * rz, SimTruth.frameCos * om[h] * rz,
                            -om[h] * ry, arm * arm / SimTruth.HIVE_INERTIA, wallCor,
                            wallMu, pass);
                    om[h] -= ((SimTruth.frameCos * jy - SimTruth.frameSin * jx) * rz - jz * ry) / SimTruth.HIVE_INERTIA;
                    push(b, wx, wy, nz, -gap);
                    if (jn != 0.0) {
                        stillS[h] = Math.min(stillS[h], 1.0);
                    }
                }
            }
        }
    }

    private double ru;
    private double rz;
    private double rd;

    /** From the closest point of a rectangle to (u, z): the unit vector in ru, rz and the distance in rd. */
    private void rect(double u, double z, double u0, double u1, double z0, double z1) {
        double du = u - Math.max(u0, Math.min(u1, u));
        double dz = z - Math.max(z0, Math.min(z1, z));
        rd = Math.sqrt(du * du + dz * dz);
        if (rd < 1e-9) {
            boolean in = u - u0 < u1 - u;
            ru = in ? -1.0 : 1.0;
            rz = 0.0;
            rd = -(in ? u - u0 : u1 - u);
        } else {
            ru = du / rd;
            rz = dz / rd;
        }
    }

    /** The FLOWER rings and tube, open at the top and at the retrieval opening. */
    private void flowers(Ball b, int pass) {
        double[] q = b.fly.s;
        double r = b.radius();
        for (int f = 0; f < 4; f++) {
            double dx = q[0] - SimTruth.flowerX[f];
            double dy = q[1] - SimTruth.flowerY[f];
            double d = Math.sqrt(dx * dx + dy * dy);
            if (d > Math.max(PLATE_REACH, SimTruth.RING_R) + r) {
                continue;
            }
            double tc = StrictMath.cos(SimTruth.flowerTurn[f]);
            double ts = StrictMath.sin(SimTruth.flowerTurn[f]);
            if (d > SimTruth.LOW_R && d < PLATE_REACH + r && q[2] < FieldConfig.FLOWER_BASE_PLATE_TOP_M + r) {
                double hx = f % 2 == 0 ? PLATE_OUT : PLATE_ALONG;
                double hy = f % 2 == 0 ? PLATE_ALONG : PLATE_OUT;
                double lx = tc * dx + ts * dy;
                double ly = tc * dy - ts * dx;
                double px = lx - Math.max(-hx, Math.min(hx, lx));
                double py = ly - Math.max(-hy, Math.min(hy, ly));
                double pz = q[2] - Math.min(FieldConfig.FLOWER_BASE_PLATE_TOP_M, q[2]);
                double l = Math.sqrt(px * px + py * py + pz * pz);
                if (l < r && l > 1e-9) {
                    double nx = (tc * px - ts * py) / l;
                    double ny = (ts * px + tc * py) / l;
                    contact(b, nx, ny, pz / l, 0.0, 0.0, 0.0, 0.0, truth.corPlastic, truth.muPlastic, pass);
                    push(b, nx, ny, pz / l, r - l);
                }
            }
            if (d > SimTruth.RING_R + r || q[2] > SimTruth.tubeTopZ + r) {
                continue;
            }
            double ex = d < 1e-9 ? 1.0 : dx / d;
            double ey = d < 1e-9 ? 0.0 : dy / d;
            double lx = tc * dx + ts * dy;
            double ly = tc * dy - ts * dx;
            posts(b, f % 2 == 0 ? f == 0 ? -lx : lx : f == 1 ? ly : -ly, f % 2 == 0 ? ly : lx, f, pass);
            for (int k = 0; k < 3; k++) {
                if (k == 0) {
                    rect(d, q[2], SimTruth.LOW_R, SimTruth.RING_R, 0.0, FieldConfig.FLOWER_BASE_PLATE_TOP_M);
                } else if (k == 1) {
                    rect(d, q[2], SimTruth.MID_R, SimTruth.RING_R, SimTruth.MID_LO_Z, SimTruth.MID_HI_Z);
                } else {
                    rect(d, q[2], SimTruth.TUBE_R, SimTruth.RING_R, SimTruth.MID_HI_Z, SimTruth.tubeTopZ);
                }
                if (rd < r) {
                    contact(b, ru * ex, ru * ey, rz, shakeNow[f][0], shakeNow[f][1], 0.0, 0.0, truth.corPlastic, truth.muPlastic, pass);
                    push(b, ru * ex, ru * ey, rz, r - rd);
                }
            }
        }
    }

    /** The two posts beside the retrieval opening; (back, along): from the axis toward the wall, and along it. */
    private void posts(Ball b, double back, double along, int f, int pass) {
        double pz = b.fly.s[2] - Math.max(FieldConfig.FLOWER_BASE_PLATE_TOP_M, Math.min(SimTruth.MID_LO_Z, b.fly.s[2]));
        double c = StrictMath.cos(SimTruth.POST_TURN_RAD);
        double half = SimTruth.POST_HALF_M;
        for (int side = -1; side <= 1; side += 2) {
            double s = side * StrictMath.sin(SimTruth.POST_TURN_RAD);
            double u = back - SimTruth.POST_BACK_M;
            double v = along - side * SimTruth.POST_ALONG_M;
            double pu = c * u + s * v;
            double pv = c * v - s * u;
            pu -= Math.max(-half, Math.min(half, pu));
            pv -= Math.max(-half, Math.min(half, pv));
            double l = Math.sqrt(pu * pu + pv * pv + pz * pz);
            double gap = l - SimTruth.POST_ROUND_M - b.radius();
            if (gap >= 0.0 || l < 1e-9) {
                continue;
            }
            double nb = (c * pu - s * pv) / l;
            double na = (s * pu + c * pv) / l;
            double lx = f == 0 ? -nb : f == 2 ? nb : na;
            double ly = f == 1 ? nb : f == 3 ? -nb : na;
            double tc = StrictMath.cos(SimTruth.flowerTurn[f]);
            double ts = StrictMath.sin(SimTruth.flowerTurn[f]);
            double nx = tc * lx - ts * ly;
            double ny = ts * lx + tc * ly;
            contact(b, nx, ny, pz / l, shakeNow[f][0], shakeNow[f][1], 0.0, 0.0, truth.corPlastic, truth.muPlastic, pass);
            push(b, nx, ny, pz / l, -gap);
        }
    }

    private void onTile(Ball b, int pass) {
        double jn = contact(b, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, b.inVz < -REST_MPS ? truth.corTile : 0.0,
                truth.muTile, pass);
        rollLoss(b, jn, truth.crrTile - SimTruth.HARD_CRR);
    }

    private void tile(Ball b, int pass) {
        if (b.fly.s[2] < b.radius()) {
            b.spilling = false;
            b.swept = false;
            onTile(b, pass);
            push(b, 0.0, 0.0, 1.0, b.radius() - b.fly.s[2]);
        }
    }

    private double bedTipX() {
        double a = StrictMath.toRadians(bailDeg);
        return SimTruth.BAIL_X_M + SimTruth.BED_TIP_M * StrictMath.cos(a) - SimTruth.BED_DOWN_M * StrictMath.sin(a);
    }

    private double[] bedOut;
    private RobotTruth ours;

    /** Our robot touches it. */
    private void touched(Ball b) {
        if (probe >= 0.0) {
            return;
        }
        b.driven = true;
        b.swept = true;
        caughtSpill |= b.spilling;
        b.spilling = false;
    }

    /** How far {@code b} is pressed into the shovel bed, and the level way out of it. */
    boolean bedPress(Ball b, RobotTruth t, double[] out) {
        if (!b.live() || !(bailDeg < BED_MAX_DEG)) {
            return false;
        }
        out[2] = 0.0;
        bedOut = out;
        bed(b, t, 0);
        bedOut = null;
        return out[2] > 0.0;
    }

    /** The side wall of the shovel bed on the ball's side; it turns with the bail. */
    private void bedWall(Ball b, RobotTruth t, int pass) {
        double r = b.radius();
        double ly = aside(b, t);
        if (Math.abs(ly) < SimTruth.BED_HALF_Y_M - r || Math.abs(ly) > SimTruth.BED_WALL_OUT_Y_M + r) {
            return;
        }
        double c = StrictMath.cos(StrictMath.toRadians(bailDeg));
        double s = StrictMath.sin(StrictMath.toRadians(bailDeg));
        double x = ahead(b, t) - SimTruth.BAIL_X_M;
        double z = b.fly.s[2] - SimTruth.BAIL_Z_M;
        double u = x * c + z * s;                            // along the bed, and up from it, about the bail's pivot
        double v = z * c - x * s;
        double pu = Math.max(SimTruth.BED_WALL_REAR_M, Math.min(SimTruth.BED_WALL_TIP_M, u));
        double up = Math.min(1.0, (pu - SimTruth.BED_WALL_REAR_M) / (SimTruth.BED_WALL_KNEE_M - SimTruth.BED_WALL_REAR_M));
        double top = SimTruth.BED_WALL_REAR_TOP_M + up * (SimTruth.BED_WALL_TOP_M - SimTruth.BED_WALL_REAR_TOP_M);
        double pv = Math.max(SimTruth.BED_DOWN_M, Math.min(top, v));
        double side = Math.signum(ly);
        double py = Math.max(SimTruth.BED_HALF_Y_M, Math.min(SimTruth.BED_WALL_OUT_Y_M, Math.abs(ly)));
        double eu = u - pu;
        double ev = v - pv;
        double ey = (Math.abs(ly) - py) * side;
        double d = Math.sqrt(eu * eu + ev * ev + ey * ey);
        if (d >= r || d < 1e-9) {
            return;
        }
        touched(b);
        double ex = (eu * c - ev * s) / d;
        double ez = (eu * s + ev * c) / d;
        ey /= d;
        double hc = StrictMath.cos(t.headingRad());
        double hs = StrictMath.sin(t.headingRad());
        double bx = -(pu * s + pv * c) * bailRate;
        double nx = hc * ex - hs * ey;
        double ny = hs * ex + hc * ey;
        contact(b, nx, ny, ez, t.vxMps() - t.omegaRadPerS() * (b.fly.s[1] - t.yM()) + hc * bx,
                t.vyMps() + t.omegaRadPerS() * (b.fly.s[0] - t.xM()) + hs * bx, (pu * c - pv * s) * bailRate, 0.0,
                0.5 * truth.corPlastic, truth.muPlastic, pass);
        shove(b, nx, ny, ez, r - d);
    }

    /** The shovel bed (a thin plate that turns with the bail) and the intake roller behind it. */
    private void bed(Ball b, RobotTruth t, int pass) {
        double lx = ahead(b, t);
        double z = b.fly.s[2];
        double r = b.radius();
        if (lx > 0.45 || lx < 0.15 || z > 0.3) {
            return;
        }
        if (bedOut == null) {
            bedWall(b, t, pass);
        }
        if (Math.abs(aside(b, t)) > SimTruth.BED_HALF_Y_M) {
            return;
        }
        double a = StrictMath.toRadians(bailDeg);
        double c = StrictMath.cos(a);
        double s = StrictMath.sin(a);
        double x0 = SimTruth.BED_REAR_M * c - SimTruth.BED_DOWN_M * s;
        double z0 = SimTruth.BED_DOWN_M * c + SimTruth.BED_REAR_M * s;
        double along = (lx - SimTruth.BAIL_X_M - x0) * c + (z - SimTruth.BAIL_Z_M - z0) * s;
        along = Math.max(0.0, Math.min(SimTruth.BED_TIP_M - SimTruth.BED_REAR_M, along));
        double px = x0 + along * c;
        double pz = z0 + along * s;
        double ex = lx - SimTruth.BAIL_X_M - px;
        double ez = z - SimTruth.BAIL_Z_M - pz;
        double d = Math.sqrt(ex * ex + ez * ez);
        double hc = StrictMath.cos(t.headingRad());
        double hs = StrictMath.sin(t.headingRad());
        double vx = t.vxMps() - t.omegaRadPerS() * (b.fly.s[1] - t.yM());
        double vy = t.vyMps() + t.omegaRadPerS() * (b.fly.s[0] - t.xM());
        if (d < r && d > 1e-9) {
            touched(b);
            ex /= d;
            ez /= d;
            if (bedOut != null) {
                bedOut[0] = hc * Math.signum(ex);
                bedOut[1] = hs * Math.signum(ex);
                bedOut[2] = (r - d) * Math.abs(ex);
                return;
            }
            double bx = -pz * bailRate;
            contact(b, hc * ex, hs * ex, ez, vx + hc * bx, vy + hs * bx, px * bailRate, 0.0, 0.5 * truth.corPlastic,
                    truth.muPlastic, pass);
            shove(b, hc * ex, hs * ex, ez, r - d);
        }
        double gap = bedOut != null ? 0.0 : IntakeCapture.rollerGap(lx, z, r);
        if (gap < 0.0) {
            ex = (lx - SimTruth.ROLLER_X_M) / (gap + r + IntakeCapture.ROLLER_R_M);
            ez = (z - SimTruth.ROLLER_Z_M) / (gap + r + IntakeCapture.ROLLER_R_M);
            contact(b, hc * ex, hs * ex, ez, vx, vy, 0.0, 0.0, 0.1, truth.muPlastic, pass);
            shove(b, hc * ex, hs * ex, ez, -gap);
        }
    }

    private void still(Ball b, double nx, double ny, double nz, double by) {
        double wx = SimTruth.frameCos * nx - SimTruth.frameSin * ny;
        double wy = SimTruth.frameSin * nx + SimTruth.frameCos * ny;
        contact(b, wx, wy, nz, 0.0, 0.0, 0.0, 0.0, truth.corPlastic, truth.muPlastic, 0);
        push(b, wx, wy, nz, by);
    }

    /** The HIVE frame's legs, feet, and cross panels. */
    private void frame(Ball b) {
        double[] q = b.fly.s;
        double x = SimTruth.toFrameX(q[0], q[1]);
        double y = SimTruth.toFrameY(q[0], q[1]);
        double r = b.radius() + grow;
        if (Math.abs(x) > 0.75 || Math.abs(y) > 0.65 || q[2] > 1.2) {
            return;
        }
        for (double[] w : SimTruth.BARS) {
            double ex = w[3] - w[0];
            double ey = w[4] - w[1];
            double ez = w[5] - w[2];
            double k = ((x - w[0]) * ex + (y - w[1]) * ey + (q[2] - w[2]) * ez) / (ex * ex + ey * ey + ez * ez);
            k = Math.max(0.0, Math.min(1.0, k));
            double dx = x - w[0] - k * ex;
            double dy = y - w[1] - k * ey;
            double dz = q[2] - w[2] - k * ez;
            double d = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (d < r + w[6] && d > 1e-9) {
                still(b, dx / d, dy / d, dz / d, r + w[6] - d);
            }
        }
        for (Plate w : PANELS) {
            double d = w.dist(x, y, q[2], nb, Double.POSITIVE_INFINITY);
            if (d < r) {
                still(b, nb[0], nb[1], nb[2], r - d);
            }
        }
    }

    private double jx;
    private double jy;
    private double jz;

    private void push(Ball b, double nx, double ny, double nz, double by) {
        if (probe >= 0.0) {
            probe = Math.max(probe, by);
            return;
        }
        double d = Math.max(0.0, by - 0.0002) * 0.5;
        b.fly.s[0] += nx * d;
        b.fly.s[1] += ny * d;
        b.fly.s[2] += nz * d;
    }

    /** {@link #push} by a robot, or by a ball that a robot pushed. */
    private void shove(Ball b, double nx, double ny, double nz, double by) {
        double x = b.fly.s[0];
        double y = b.fly.s[1];
        push(b, nx, ny, nz, by);
        b.byX += b.fly.s[0] - x;
        b.byY += b.fly.s[1] - y;
    }

    /** One impulse on a ball from a surface moving at (sx, sy, sz); the impulse (N s) is left in jx, jy, jz. */
    private double contact(Ball b, double nx, double ny, double nz, double sx, double sy, double sz, double extraInvMass,
                           double cor, double mu, int pass) {
        jx = 0.0;
        jy = 0.0;
        jz = 0.0;
        if (probe >= 0.0) {
            return 0.0;
        }
        double[] q = b.fly.s;
        double r = b.radius();
        double m = b.fly.massKg();
        double k = b.fly.inertiaFactor();
        // contact point velocity: v + w x (-r n)
        double vx = q[3] - r * (q[7] * nz - q[8] * ny) - sx;
        double vy = q[4] - r * (q[8] * nx - q[6] * nz) - sy;
        double vz = q[5] - r * (q[6] * ny - q[7] * nx) - sz;
        double vn = vx * nx + vy * ny + vz * nz;
        if (vn >= 0.0) {
            return 0.0;
        }
        double e = pass == 0 && vn < -REST_MPS ? cor : 0.0;
        double jn = -(1.0 + e) * vn / (1.0 / m + extraInvMass);
        double tx = vx - vn * nx;
        double ty = vy - vn * ny;
        double tz = vz - vn * nz;
        double t = Math.sqrt(tx * tx + ty * ty + tz * tz);
        double jt = t < 1e-9 ? 0.0 : Math.min(mu * jn, t * k / ((1.0 + k) * (1.0 / m + extraInvMass))) / t;
        jx = jn * nx - jt * tx;
        jy = jn * ny - jt * ty;
        jz = jn * nz - jt * tz;
        kick(b, nx, ny, nz, jx, jy, jz);
        rollLoss(b, jn, SimTruth.HARD_CRR);
        return jn;
    }

    /** Rolling resistance of a contact that carries {@code jn} (N s): on level tiles, the plain floor's deceleration. */
    private static void rollLoss(Ball b, double jn, double crr) {
        double[] q = b.fly.s;
        double w = Math.sqrt(q[6] * q[6] + q[7] * q[7] + q[8] * q[8]);
        if (w > 0.0) {
            double k = b.fly.inertiaFactor();
            double f = Math.max(0.0, 1.0 - crr * (1.0 + k) * jn / (k * b.fly.massKg() * b.radius() * w));
            q[6] *= f;
            q[7] *= f;
            q[8] *= f;
        }
    }

    private static void kick(Ball b, double nx, double ny, double nz, double ix, double iy, double iz) {
        double[] q = b.fly.s;
        double m = b.fly.massKg();
        double w = 1.0 / (b.fly.inertiaFactor() * m * b.radius());
        q[3] += ix / m;
        q[4] += iy / m;
        q[5] += iz / m;
        q[6] -= w * (ny * iz - nz * iy);
        q[7] -= w * (nz * ix - nx * iz);
        q[8] -= w * (nx * iy - ny * ix);
    }

    private void pair(Ball b, Ball o, int pass) {
        double[] p = b.fly.s;
        double[] q = o.fly.s;
        double dx = p[0] - q[0];
        double dy = p[1] - q[1];
        double dz = p[2] - q[2];
        double r = b.radius() + o.radius();
        double d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= r * r || d2 < 1e-12) {
            return;
        }
        b.asleep = false;
        o.asleep = false;
        double d = Math.sqrt(d2);
        double nx = dx / d;
        double ny = dy / d;
        double nz = dz / d;
        double ro = o.radius();
        double sx = q[3] + ro * (q[7] * nz - q[8] * ny);
        double sy = q[4] + ro * (q[8] * nx - q[6] * nz);
        double sz = q[5] + ro * (q[6] * ny - q[7] * nx);
        double jn = contact(b, nx, ny, nz, sx, sy, sz, 1.0 / o.fly.massKg(), truth.corPlastic, truth.muPlastic, pass);
        boolean byO = o.driven;
        boolean byB = b.driven;
        b.driven |= byO;
        o.driven |= byB;
        kick(o, -nx, -ny, -nz, -jx, -jy, -jz);
        rollLoss(o, jn, SimTruth.HARD_CRR);
        if (byO) {
            shove(b, nx, ny, nz, 0.5 * (r - d));
        } else {
            push(b, nx, ny, nz, 0.5 * (r - d));
        }
        if (byB) {
            shove(o, -nx, -ny, -nz, 0.5 * (r - d));
        } else {
            push(o, -nx, -ny, -nz, 0.5 * (r - d));
        }
    }

    private final double[] skirtOut = new double[3];

    private void field(Ball b, RobotTruth robot, double dt) {
        double[] q = b.fly.s;
        double r = b.radius();
        double[] w = SimTruth.wall;
        if (robot != null && b.fly.tS > 0.2) {
            double half = IntakeCapture.HALF_LENGTH_M;
            double lx = ahead(b, robot);
            double ly = aside(b, robot);
            double front = half;
            boolean skirt = false;
            if (IntakeCapture.openTo(b, robot) && lx > 0.0 && q[2] < 0.1) {
                // the open mouth: a ball goes in to the roller, between the side skirts
                front = IntakeCapture.touchX(r) - r;
                skirt = lx > front && IntakeCapture.outOfSkirt(lx, ly, r, skirtOut);
            }
            if (skirt) {
                touched(b);
                double c = StrictMath.cos(robot.headingRad());
                double s = StrictMath.sin(robot.headingRad());
                double nx = c * skirtOut[0] - s * skirtOut[1];
                double ny = s * skirtOut[0] + c * skirtOut[1];
                contact(b, nx, ny, 0.0, robot.vxMps() - robot.omegaRadPerS() * (q[1] - robot.yM()),
                        robot.vyMps() + robot.omegaRadPerS() * (q[0] - robot.xM()), 0.0, 0.0, BallWorld.ROBOT_COR, 0.3, 0);
                shove(b, nx, ny, 0.0, skirtOut[2]);
            } else {
                box(b, robot, -half, front, half, SimTruth.BASE_TOP_M);
                box(b, robot, SimTruth.FRONT_X0_M, front, half, SimTruth.FRONT_TOP_M);
            }
            box(b, robot, SimTruth.DECK_X0_M, SimTruth.DECK_X1_M, SimTruth.DECK_HALF_Y_M, SimTruth.DECK_TOP_M + robot.liftM());
        }
        for (int i = 0; i < others.length; i++) {
            if (otherHalf[i] > 0.0) {
                box(b, others[i], -otherHalf[i], otherHalf[i], otherHalf[i], SimTruth.OTHER_TOP_M);
            }
        }
        for (int i = 0; i < 2; i++) {
            boolean low = q[i] < 0.5 * FieldConfig.FIELD_SIZE_M;
            rect(low ? q[i] - w[2 * i] : w[2 * i + 1] - q[i], q[2], -0.03, 0.0, -1.0, FieldConfig.FIELD_WALL_TOP_M);
            if (rd < r) {
                double n = low ? ru : -ru;
                contact(b, i == 0 ? n : 0.0, i == 1 ? n : 0.0, rz, 0.0, 0.0, 0.0, 0.0, truth.corPlastic, truth.muWall, 0);
                push(b, i == 0 ? n : 0.0, i == 1 ? n : 0.0, rz, r - rd);
                push(b, i == 0 ? n : 0.0, i == 1 ? n : 0.0, rz, r - rd);
            }
        }
        frame(b);
        if (q[2] < r && !(probe >= 0.0)) {
            q[2] = r;
            onTile(b, 0);
        }
    }

    /** A box of the robot (x0 to x1, +/-hy, tiles to top); its top is a low crown, so balls roll off. */
    private void box(Ball b, RobotTruth t, double x0, double x1, double hy, double top) {
        double[] q = b.fly.s;
        if (q[2] > top + b.radius()) {
            return;
        }
        double lx = ahead(b, t);
        double ly = aside(b, t);
        double nx = lx - Math.max(x0, Math.min(x1, lx));
        double ny = ly - Math.max(-hy, Math.min(hy, ly));
        double nz = Math.max(0.0, q[2] - top);
        double d = Math.sqrt(nx * nx + ny * ny + nz * nz);
        if (d >= b.radius()) {
            return;
        }
        double by = b.radius() - d;
        double ex = Math.min(lx - x0, x1 - lx);
        double ey = hy - Math.abs(ly);
        if (ex >= 0.0 && ey >= 0.0 && Math.min(ex, ey) < top - q[2]) {
            nx = ex < ey ? lx - x0 < x1 - lx ? -1.0 : 1.0 : 0.0;      // inside: out at the nearest side
            ny = ex < ey ? 0.0 : ly < 0.0 ? -1.0 : 1.0;
            nz = 0.0;
            by = b.radius() + Math.min(ex, ey);
        } else if (nx == 0.0 && ny == 0.0) {
            nx = 0.15 * (lx - 0.5 * (x0 + x1)) / (x1 - x0);
            ny = 0.15 * ly / hy;
            nz = 1.0;
            by = b.radius() + top - q[2];
        }
        b.driven |= !(probe >= 0.0);
        if (t == ours) {
            touched(b);
        }
        double l = Math.sqrt(nx * nx + ny * ny + nz * nz);
        nx /= l;
        ny /= l;
        nz /= l;
        double c = StrictMath.cos(t.headingRad());
        double s = StrictMath.sin(t.headingRad());
        contact(b, c * nx - s * ny, s * nx + c * ny, nz, t.vxMps() - t.omegaRadPerS() * (q[1] - t.yM()),
                t.vyMps() + t.omegaRadPerS() * (q[0] - t.xM()), 0.0, 0.0, BallWorld.ROBOT_COR, 0.3, 0);
        shove(b, c * nx - s * ny, s * nx + c * ny, nz, Math.min(0.02, by));
    }
}
