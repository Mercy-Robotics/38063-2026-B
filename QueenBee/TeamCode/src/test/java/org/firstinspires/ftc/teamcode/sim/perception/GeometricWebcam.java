package org.firstinspires.ftc.teamcode.sim.perception;

import java.util.Arrays;
import java.util.SplittableRandom;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.perception.PixelRules;
import org.firstinspires.ftc.teamcode.perception.StaticMap;
import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.world.SimAgent;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The sim webcam: projects the true floor balls, the other robots, and the FLOWER stacks through the same
 * {@link CameraModel} the world model uses, and fills {@link WebcamInputs} the way {@code BallColorProcessor} would. Its
 * errors are pixel noise, pitch jitter, misses of small balls, occlusion by robots, false positives, a frame rate, and a
 * latency, all from one seeded stream: the order of the draws matters.
 */
public final class GeometricWebcam implements SimWebcamModel {
    /** The knobs (defaults: estimates for a C270 at 320 x 240). */
    public static final class Options {
        public double fps = 30.0;
        public long latencyNs = 70_000_000L;
        public double pixelSigmaPx = 0.6;
        public double pitchJitterRad = 0.25 * Math.PI / 180.0;
        public double missBase = 0.02;
        /** Below this ball diameter (px) misses rise to {@link #missSmall} at zero size. */
        public double smallPx = 8.0;
        public double missSmall = 0.6;
        /** Plausible false floor blobs per frame, and people behind the walls per frame. */
        public double falseFloorPerFrame = 0.01;
        public double falsePeoplePerFrame = 0.05;
        /** Share of a staged POLLEN the FLOWER pipes leave visible. */
        public double flowerVisible = 0.6;

        public Options latencyMs(double ms) {
            latencyNs = (long) (ms * 1e6);
            return this;
        }

        /** The FLOWERs' pipes: green as seen so far, or yellow, which the manual also allows. */
        public boolean yellowPipes = Boolean.getBoolean("yellowPipes");

        public Options perfect() {
            pixelSigmaPx = 0.0;
            pitchJitterRad = 0.0;
            missBase = 0.0;
            missSmall = 0.0;
            falseFloorPerFrame = 0.0;
            falsePeoplePerFrame = 0.0;
            return this;
        }
    }

    /** FLOWER pipes, MODEL (m): two pairs, each side of the axis by this, this wide, between these heights. */
    private static final double PIPE_OFF_M = 0.0438;
    private static final double PIPE_WIDE_M = 0.0265;
    private static final double PIPE_LO_M = 0.108;
    private static final double PIPE_HI_M = 0.540;
    /** Sign size on a robot face (m) and its center height. */
    private static final double SIGN_W_M = 0.20;
    private static final double SIGN_H_M = 0.0762;
    private static final double SIGN_Z_M = 0.20;
    /** Balls closer than this share of a diameter merge into one blob. */
    private static final double TOUCH_SHARE = 1.15;
    private static final int PENDING = 8;
    private static final int MAX_VISIBLE = 96;

    private final CameraModel camera;
    private final Options opt;
    private final SplittableRandom rng;
    private final WebcamInputs[] pending = new WebcamInputs[PENDING];
    private final long[] deliverNs = new long[PENDING];
    private int pendHead;
    private int pendCount;
    private long nextCaptureNs = Long.MIN_VALUE;
    private long frameKey;
    // the loop's outputs
    private boolean enabled = true;
    private int mode = WebcamOutputs.MODE_FIELD;
    private int fpsCap;
    private int boxKey = -1;
    private double boxX;
    private double boxY;
    private double boxW;
    private double boxH;
    // scratch
    private final double[] uv = new double[2];
    private final double[] xy = new double[2];
    private final double[] lens = new double[2];
    private final double[] partner = new double[3];
    /** One robot: x, y, heading, half side, 1 for red. */
    private final double[] rb = new double[5];
    private final double[] vu = new double[MAX_VISIBLE];
    private final double[] vv = new double[MAX_VISIBLE];
    private final double[] vd = new double[MAX_VISIBLE];
    private final double[] vx = new double[MAX_VISIBLE];
    private final double[] vy = new double[MAX_VISIBLE];
    private final int[] vcls = new int[MAX_VISIBLE];
    private final int[] parent = new int[MAX_VISIBLE];
    private final double[] lutPollen;
    private final double[] lutNectar;
    private final double[] cls = new double[3];
    private final double[] perColumn = new double[CameraModel.WIDTH_PX];

    public GeometricWebcam(CameraModel camera, long seed, Options options) {
        this.camera = camera;
        lutPollen = new double[camera.heightPx()];
        lutNectar = new double[camera.heightPx()];
        this.opt = options != null ? options : new Options();
        this.rng = new SplittableRandom(seed);
        PixelRules.sizeTable(camera, FieldConfig.PIECE_POLLEN_DIAMETER_M, lutPollen);
        PixelRules.sizeTable(camera, FieldConfig.PIECE_NECTAR_DIAMETER_M, lutNectar);
        for (int i = 0; i < PENDING; i++) {
            pending[i] = new WebcamInputs();
        }
    }

    /** The default sim webcam on {@code world}: {@code camera}, seeded from the world's arena seed. */
    public static GeometricWebcam on(SimWorld world, CameraModel camera, Options options) {
        GeometricWebcam g = new GeometricWebcam(camera, world.arenaSeed, options);
        world.webcamModel = g;
        return g;
    }

    @Override
    public void apply(WebcamOutputs out) {
        enabled = out.enabled;
        mode = out.mode;
        fpsCap = out.fpsCap;
        boxKey = out.flowerKey;
        boxX = out.flowerBoxX;
        boxY = out.flowerBoxY;
        boxW = out.flowerBoxW;
        boxH = out.flowerBoxH;
    }

    @Override
    public boolean capture(SimWorld world, WebcamInputs in) {
        if (this == world.webcamModel && "webcam".equals(System.getProperty("off"))) { // dead for the whole match
            return false;
        }
        long now = world.nowNs();
        if (enabled && mode != WebcamOutputs.MODE_OFF) {
            double fps = fpsCap > 0 ? Math.min(opt.fps, fpsCap) : opt.fps;
            long period = (long) (1e9 / Math.max(1.0, fps));
            if (nextCaptureNs == Long.MIN_VALUE) {
                nextCaptureNs = now;
            }
            if (now >= nextCaptureNs) {
                nextCaptureNs = Math.max(nextCaptureNs + period, now - period);
                if (pendCount < PENDING) {
                    int slot = (pendHead + pendCount) % PENDING;
                    render(world, now, pending[slot]);
                    deliverNs[slot] = now + opt.latencyNs;
                    pendCount++;
                }
            }
        } else {
            nextCaptureNs = Long.MIN_VALUE;
        }
        boolean delivered = false;
        while (pendCount > 0 && deliverNs[pendHead] <= now) {
            PixelRules.copyFrame(pending[pendHead], in);
            pendHead = (pendHead + 1) % PENDING;
            pendCount--;
            delivered = true;
        }
        return delivered;
    }

    /** Renders one frame of the world's truth at sim time {@code tNs}. */
    public void render(SimWorld world, long tNs, WebcamInputs f) {
        PixelRules.clearFrame(f);
        f.connected = true;
        f.captureNs = tNs;
        f.frameKey = ++frameKey;
        f.procNs = 10_000_000L;
        double rx = world.chassis.xM;
        double ry = world.chassis.yM;
        double cosH = StrictMath.cos(world.chassis.headingRad);
        double sinH = StrictMath.sin(world.chassis.headingRad);
        camera.lensCs(rx, ry, cosH, sinH, lens);
        double dv = opt.pitchJitterRad > 0.0 ? camera.fyPx() * opt.pitchJitterRad * gauss() : 0.0;
        balls(world, rx, ry, cosH, sinH, dv, f);
        falsePositives(f);
        if (mode != WebcamOutputs.MODE_MOUTH && mode != WebcamOutputs.MODE_BALLS) {
            signs(world, rx, ry, cosH, sinH, f);
            freeSpace(world, rx, ry, cosH, sinH, dv, f);
        }
        flower(world, rx, ry, cosH, sinH, f);
    }

    private double gauss() {
        // Box-Muller
        double u1 = Math.max(1e-12, rng.nextDouble());
        double u2 = rng.nextDouble();
        return StrictMath.sqrt(-2.0 * StrictMath.log(u1)) * StrictMath.cos(2.0 * Math.PI * u2);
    }

    private void balls(SimWorld world, double rx, double ry, double cosH, double sinH, double dv, WebcamInputs f) {
        BallWorld bw = world.balls();
        int nv = 0;
        if (bw != null) {
            for (int i = 0; i < bw.size() && nv < MAX_VISIBLE; i++) {
                Ball b = bw.ball(i);
                if (b.where != Ball.Where.FLOOR) {
                    continue;
                }
                double r = b.radius();
                if (!camera.floorToPixelCs(b.x, b.y, r, rx, ry, cosH, sinH, uv)) {
                    continue;
                }
                double depth = camera.depthCs(b.x, b.y, r, rx, ry, cosH, sinH);
                double d = camera.fxPx() * 2.0 * r / depth;
                if (!camera.sees(uv[0], uv[1], d * 0.25) || hiddenByRobot(world, b.x, b.y)
                        || hiddenByLeg(b.x, b.y) || hiddenByBall(bw, i, rx, ry, cosH, sinH, depth)) {
                    continue;
                }
                double miss = opt.missBase + (d < opt.smallPx ? opt.missSmall * (1.0 - d / opt.smallPx) : 0.0);
                if (miss > 0.0 && rng.nextDouble() < miss) {
                    continue;
                }
                vu[nv] = uv[0] + opt.pixelSigmaPx * gauss();
                vv[nv] = uv[1] + opt.pixelSigmaPx * gauss() + dv;
                vd[nv] = d;
                vx[nv] = b.x;
                vy[nv] = b.y;
                vcls[nv] = b.piece == Ball.POLLEN ? WebcamInputs.CLASS_POLLEN
                        : b.color == Alliance.RED ? WebcamInputs.CLASS_NECTAR_RED : WebcamInputs.CLASS_NECTAR_BLUE;
                parent[nv] = nv;
                nv++;
            }
        }
        // Touching balls of one color merge into one blob.
        for (int a = 0; a < nv; a++) {
            for (int b = a + 1; b < nv; b++) {
                if (vcls[a] != vcls[b]) {
                    continue;
                }
                double ex = vx[a] - vx[b];
                double ey = vy[a] - vy[b];
                double dia = (vcls[a] == WebcamInputs.CLASS_POLLEN ? FieldConfig.PIECE_POLLEN_DIAMETER_M
                        : FieldConfig.PIECE_NECTAR_DIAMETER_M) * TOUCH_SHARE;
                if (ex * ex + ey * ey <= dia * dia) {
                    union(a, b);
                }
            }
        }
        for (int a = 0; a < nv && f.count < WebcamInputs.MAX_DETECTIONS; a++) {
            if (find(a) != a) {
                continue;
            }
            double u0 = Double.POSITIVE_INFINITY;
            double u1 = Double.NEGATIVE_INFINITY;
            double v0 = Double.POSITIVE_INFINITY;
            double v1 = Double.NEGATIVE_INFINITY;
            int n = 0;
            for (int b = 0; b < nv; b++) {
                if (find(b) != a) {
                    continue;
                }
                double h = vd[b] / 2.0;
                u0 = Math.min(u0, vu[b] - h);
                u1 = Math.max(u1, vu[b] + h);
                v0 = Math.min(v0, vv[b] - h);
                v1 = Math.max(v1, vv[b] + h);
                n++;
            }
            double w = u1 - u0;
            double h = v1 - v0;
            // the real processor's own rules decide whether this blob is balls, and how many
            n = PixelRules.classifyBall((int) Math.round(u0), (int) Math.round(v0), (int) Math.round(w),
                    (int) Math.round(h), area(a, nv, u0, v0, u1, v1),
                    vcls[a] == WebcamInputs.CLASS_POLLEN ? lutPollen : lutNectar, camera.horizonRowPx(),
                    PixelRules.BALL_MIN_FILL, PixelRules.BALL_SIZE_TOL, cls);
            if (n == 0) {
                continue;
            }
            int k = f.count++;
            f.detX[k] = 0.5 * (u0 + u1);
            f.detY[k] = 0.5 * (v0 + v1);
            f.detW[k] = w;
            f.detH[k] = h;
            f.detClass[k] = vcls[a];
            f.detScore[k] = 0.9;
            f.countEst[k] = n;
            f.groupShape[k] = (int) cls[PixelRules.OUT_SHAPE];
        }
    }

    /** The pixels that the balls of blob {@code a} cover. */
    private int area(int a, int nv, double u0, double v0, double u1, double v1) {
        int px = 0;
        for (double v = v0 + 0.5; v < v1; v++) {
            for (double u = u0 + 0.5; u < u1; u++) {
                for (int b = 0; b < nv; b++) {
                    double eu = u - vu[b];
                    double ev = v - vv[b];
                    if (4.0 * (eu * eu + ev * ev) <= vd[b] * vd[b] && find(b) == a) {
                        px++;
                        break;
                    }
                }
            }
        }
        return px;
    }

    private int find(int a) {
        while (parent[a] != a) {
            parent[a] = parent[parent[a]];
            a = parent[a];
        }
        return a;
    }

    private void union(int a, int b) {
        int ra = find(a);
        int rb = find(b);
        if (ra != rb) {
            parent[Math.max(ra, rb)] = Math.min(ra, rb);
        }
    }

    private void falsePositives(WebcamInputs f) {
        if (opt.falseFloorPerFrame > 0.0 && f.count < WebcamInputs.MAX_DETECTIONS
                && rng.nextDouble() < opt.falseFloorPerFrame) {
            double u = 20 + rng.nextDouble() * (camera.widthPx() - 40);
            double v = Math.max(camera.horizonRowPx() + 10, 10) + rng.nextDouble() * camera.heightPx() / 1.2;
            v = Math.min(v, camera.heightPx() - 10);
            double d = camera.expectedDiameterPx(v, FieldConfig.PIECE_POLLEN_DIAMETER_M) * (0.8 + 0.4 * rng.nextDouble());
            if (d > 2.0) {
                addBlob(f, u, v, d, d, WebcamInputs.CLASS_POLLEN);
            }
        }
        if (opt.falsePeoplePerFrame > 0.0 && f.count < WebcamInputs.MAX_DETECTIONS
                && rng.nextDouble() < opt.falsePeoplePerFrame) {
            // A yellow vest or red/blue clothes behind the wall: high in the image, ball-sized by chance.
            double u = 10 + rng.nextDouble() * (camera.widthPx() - 20);
            double v = 4 + rng.nextDouble() * 20;
            double d = camera.expectedDiameterPx(v, FieldConfig.PIECE_POLLEN_DIAMETER_M);
            int cls = 1 + rng.nextInt(3);
            if (d > 2.0) {
                addBlob(f, u, v, d, d, cls);
            }
        }
    }

    private void addBlob(WebcamInputs f, double u, double v, double w, double h, int cls) {
        int k = f.count++;
        f.detX[k] = u;
        f.detY[k] = v;
        f.detW[k] = w;
        f.detH[k] = h;
        f.detClass[k] = cls;
        f.detScore[k] = 0.7;
        f.countEst[k] = 1;
        f.groupShape[k] = WorldView.GROUP_SINGLE;
    }

    private int robotCount(SimWorld world) {
        return world.arena.agentCount() + (world.partnerPose(partner) ? 1 : 0);
    }

    /** Fills {@link #rb} with robot {@code i}: the arena's agents first, then the scenario partner. */
    private void robot(SimWorld world, int i) {
        int agents = world.arena.agentCount();
        if (i < agents) {
            SimAgent a = world.arena.agent(i);
            rb[0] = a.xM;
            rb[1] = a.yM;
            rb[2] = a.headingRad;
            rb[3] = a.halfSideM;
            rb[4] = a.red ? 1.0 : 0.0;
            return;
        }
        world.partnerPose(partner);
        rb[0] = partner[0];
        rb[1] = partner[1];
        rb[2] = partner[2];
        rb[3] = SimAgent.MAX_HALF_SIDE_M;
        rb[4] = world.options.alliance == Alliance.RED ? 1.0 : 0.0;
    }

    /** A HIVE leg stands between the lens and (bx, by). */
    private boolean hiddenByLeg(double bx, double by) {
        double dx = bx - lens[0];
        double dy = by - lens[1];
        int n = (int) Math.ceil(Math.sqrt(dx * dx + dy * dy) / 0.01);
        for (int k = 1; k < n; k++) {
            if (StaticMap.nearHiveLeg(lens[0] + dx * k / n, lens[1] + dy * k / n, 0.0)) {
                return true;
            }
        }
        return false;
    }

    /** A nearer ball covers the center of ball {@code i}, whose center is at {@link #uv}. */
    private boolean hiddenByBall(BallWorld bw, int i, double rx, double ry, double cosH, double sinH, double depth) {
        double u = uv[0];
        double v = uv[1];
        boolean hidden = false;
        for (int j = 0; j < bw.size() && !hidden; j++) {
            Ball o = bw.ball(j);
            double r = o.radius();
            if (j == i || o.where != Ball.Where.FLOOR || !camera.floorToPixelCs(o.x, o.y, r, rx, ry, cosH, sinH, uv)) {
                continue;
            }
            double od = camera.depthCs(o.x, o.y, r, rx, ry, cosH, sinH);
            hidden = od > 0.0 && od < depth && Math.hypot(uv[0] - u, uv[1] - v) < camera.fxPx() * r / od;
        }
        uv[0] = u;
        uv[1] = v;
        return hidden;
    }

    private boolean hiddenByRobot(SimWorld world, double bx, double by) {
        double sx = bx - lens[0];
        double sy = by - lens[1];
        double len2 = sx * sx + sy * sy;
        int n = robotCount(world);
        for (int i = 0; i < n; i++) {
            robot(world, i);
            double px = rb[0] - lens[0];
            double py = rb[1] - lens[1];
            double s = (px * sx + py * sy) / len2;
            if (s <= 0.0 || s >= 1.0) {
                continue;
            }
            double qx = px - s * sx;
            double qy = py - s * sy;
            if (qx * qx + qy * qy < rb[3] * rb[3]) {
                return true;
            }
        }
        return false;
    }

    private void signs(SimWorld world, double rx, double ry, double cosH, double sinH, WebcamInputs f) {
        int n = robotCount(world);
        for (int i = 0; i < n && f.signCount < WebcamInputs.MAX_SIGNS; i++) {
            robot(world, i);
            double c = StrictMath.cos(rb[2]);
            double s = StrictMath.sin(rb[2]);
            // Two faces 90 deg apart (R402): the front and the left.
            for (int face = 0; face < 2 && f.signCount < WebcamInputs.MAX_SIGNS; face++) {
                double nx = face == 0 ? c : -s;
                double ny = face == 0 ? s : c;
                double fx = rb[0] + nx * rb[3];
                double fy = rb[1] + ny * rb[3];
                double tx = lens[0] - fx;
                double ty = lens[1] - fy;
                double dist = Math.sqrt(tx * tx + ty * ty);
                double facing = (tx * nx + ty * ny) / Math.max(dist, 1e-6);
                if (facing < 0.25 || dist > 3.0) {
                    continue;
                }
                if (!camera.floorToPixelCs(fx, fy, SIGN_Z_M, rx, ry, cosH, sinH, uv)
                        || !camera.sees(uv[0], uv[1], 4.0)) {
                    continue;
                }
                double depth = camera.depthCs(fx, fy, SIGN_Z_M, rx, ry, cosH, sinH);
                int k = f.signCount++;
                f.signX[k] = uv[0];
                f.signY[k] = uv[1];
                f.signW[k] = camera.fxPx() * SIGN_W_M * facing / depth;
                f.signH[k] = camera.fyPx() * SIGN_H_M / depth;
                f.signColor[k] = rb[4] > 0.5 ? WebcamInputs.CLASS_NECTAR_RED : WebcamInputs.CLASS_NECTAR_BLUE;
            }
        }
    }

    private void freeSpace(SimWorld world, double rx, double ry, double cosH, double sinH, double dv,
                           WebcamInputs f) {
        double horizon = camera.horizonRowPx();
        int top = Math.max(0, (int) Math.ceil(horizon + 2.0));
        int n = robotCount(world);
        for (int b = 0; b < WebcamInputs.FREE_BINS; b++) {
            double u = (b + 0.5) * CameraModel.WIDTH_PX / WebcamInputs.FREE_BINS;
            f.freeRowPx[b] = -1.0;
            for (int v = CameraModel.HEIGHT_PX - 1; v >= top; v -= 2) {
                if (!camera.pixelToFloorCs(u, v - dv, 0.0, rx, ry, cosH, sinH, xy)) {
                    break;
                }
                if (blocked(world, n, xy[0], xy[1])) {
                    f.freeRowPx[b] = v;
                    break;
                }
            }
        }
        f.freeValid = true;
    }

    private boolean blocked(SimWorld world, int n, double x, double y) {
        if (x < SimTruth.wall[0] || x > SimTruth.wall[1] || y < SimTruth.wall[2] || y > SimTruth.wall[3]) {
            return true;
        }
        // the HIVE where it truly stands
        double hx = StaticMap.MID_M + SimTruth.toFrameX(x, y);
        double hy = StaticMap.MID_M + SimTruth.toFrameY(x, y);
        if (StaticMap.nearHiveLeg(hx, hy, 0.0) || StaticMap.nearHiveBase(hx, hy, 0.02)) {
            return true;
        }
        for (int k = 0; k < StaticMap.FLOWER_COUNT; k++) {
            if (Math.abs(x - SimTruth.flowerX[k]) <= StaticMap.flowerHalfX(k)
                    && Math.abs(y - SimTruth.flowerY[k]) <= StaticMap.flowerHalfY(k)) {
                return true;
            }
        }
        for (int i = 0; i < n; i++) {
            robot(world, i);
            double c = StrictMath.cos(rb[2]);
            double s = StrictMath.sin(rb[2]);
            double ex = x - rb[0];
            double ey = y - rb[1];
            double ax = c * ex + s * ey;
            double ay = -s * ex + c * ey;
            if (Math.abs(ax) <= rb[3] && Math.abs(ay) <= rb[3]) {
                return true;
            }
        }
        return false;
    }

    private void flower(SimWorld world, double rx, double ry, double cosH, double sinH, WebcamInputs f) {
        int key = boxKey;
        f.flowerKey = key;
        if (key < 0 || key >= StaticMap.FLOWER_COUNT || boxW <= 0.0) {
            return;
        }
        double ax = SimTruth.flowerX[key];
        double ay = SimTruth.flowerY[key];
        if (hiddenByRobot(world, ax, ay)) {
            return; // a robot hides the FLOWER: nothing yellow in the box
        }
        int pollen = world.balls() != null ? world.balls().drain().pollen[key] : StaticMap.FLOWER_SLOTS;
        double x0 = boxX - boxW / 2.0;
        double x1 = boxX + boxW / 2.0;
        double y0 = boxY - boxH / 2.0;
        double y1 = boxY + boxH / 2.0;
        double px = 0.0; // the yellow in the box's middle, which the robot counts
        double m0 = boxX - 0.5 * PixelRules.FLOWER_MIDDLE * boxW;
        double m1 = boxX + 0.5 * PixelRules.FLOWER_MIDDLE * boxW;
        int blobs = 0;
        double d = FieldConfig.PIECE_POLLEN_DIAMETER_M;
        Arrays.fill(perColumn, 0.0);
        double low = shovelHidesM(world.shovelAlphaDeg(), cosH * (ax - lens[0]) + sinH * (ay - lens[1]));
        for (int k = 0; k < Math.min(pollen, StaticMap.FLOWER_SLOTS); k++) {
            double z = StaticMap.flowerSlotBottomZ(k) + d / 2.0;
            if (z < low || !camera.floorToPixelCs(ax, ay, z, rx, ry, cosH, sinH, uv)
                    || !camera.sees(uv[0], uv[1], 1.0)
                    || uv[0] < x0 || uv[0] > x1 || uv[1] < y0 || uv[1] > y1) {
                continue;
            }
            double dp = camera.fxPx() * d / camera.depthCs(ax, ay, z, rx, ry, cosH, sinH);
            double ball = opt.flowerVisible * Math.PI / 4.0 * dp * dp;
            px += ball;
            bar(uv[0], opt.flowerVisible * dp, ball, x0, x1, x0, x1);
            blobs++;
        }
        // the pipes, in slices of height
        boolean sideWall = StaticMap.flowerOnSideWall(key);
        double dz = 0.005;
        for (double z = PIPE_LO_M + dz / 2.0; z < PIPE_HI_M; z += dz) {
            for (int side = -1; side <= 1 && z >= low; side += 2) {
                double bx = ax + (sideWall ? 0.0 : side * PIPE_OFF_M);
                double by = ay + (sideWall ? side * PIPE_OFF_M : 0.0);
                if (!camera.floorToPixelCs(bx, by, z, rx, ry, cosH, sinH, uv) || uv[1] < y0 || uv[1] > y1) {
                    continue;
                }
                double perM = camera.fxPx() / camera.depthCs(bx, by, z, rx, ry, cosH, sinH);
                double seen = bar(uv[0], PIPE_WIDE_M * perM, PIPE_WIDE_M * perM * dz * perM, x0, x1, m0, m1);
                px += opt.yellowPipes ? seen : 0.0;
            }
        }
        double noise = 1.0 + 0.08 * gauss();
        f.flowerYellowPx = (int) Math.max(0.0, Math.round(px * noise));
        f.flowerBlobs = blobs;
        PixelRules.columnEdges(perColumn, f);
        f.flowerLeftU += opt.pixelSigmaPx * gauss();
        f.flowerRightU += opt.pixelSigmaPx * gauss();
    }

    /** Spreads {@code px} pixels over the columns of a bar {@code wide} across; returns those inside the box and image. */
    private double bar(double u, double wide, double px, double x0, double x1, double m0, double m1) {
        int parts = 16;
        double in = 0.0;
        for (int k = 0; k < parts; k++) {
            int c = (int) Math.floor(u + wide * ((k + 0.5) / parts - 0.5));
            if (c >= Math.max(0.0, x0) && c <= Math.min(CameraModel.WIDTH_PX - 1, x1)) {
                perColumn[c] += px / parts;
                in += c >= m0 && c <= m1 ? px / parts : 0.0;
            }
        }
        return in;
    }

    /** The height (m) below which the shovel bed at {@code alphaDeg} hides what stands {@code ahead} of the lens. */
    public static double shovelHidesM(double alphaDeg, double ahead) {
        double c = StrictMath.cos(StrictMath.toRadians(alphaDeg));
        double s = StrictMath.sin(StrictMath.toRadians(alphaDeg));
        double hides = Double.NEGATIVE_INFINITY;
        for (double a : new double[] {SimTruth.BED_REAR_M, SimTruth.BED_TIP_M}) {
            double dx = SimTruth.BAIL_X_M + a * c - SimTruth.BED_DOWN_M * s - QbConfig.Webcam.CENTER_X_M;
            double z = SimTruth.BAIL_Z_M + SimTruth.BED_DOWN_M * c + a * s;
            if (dx > 0.01) {
                hides = Math.max(hides, QbConfig.Webcam.CENTER_Z_M + (z - QbConfig.Webcam.CENTER_Z_M) * ahead / dx);
            }
        }
        return hides;
    }
}
