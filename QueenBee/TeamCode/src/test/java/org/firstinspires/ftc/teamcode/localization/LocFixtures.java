package org.firstinspires.ftc.teamcode.localization;

import com.kinetic.KineticPoseEstimator;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.LiftInputs;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.TurretInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.math.Kalman3;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;
import org.firstinspires.ftc.teamcode.subsystems.WallSensors;

/**
 * Shared fixtures of the FUSION tests (M3-PLAN.md 5): a tuning view with overrides, a loop rig around
 * {@link QbLocalizer} (truth pose in, odometry and the guards' signals out, the way {@code Robot} feeds step 5), a
 * synthetic Limelight that renders tags with its <b>own</b> projector (never {@link TagSolver} or {@link CameraChain}),
 * and the one place any Kinetic estimator setup lives (G23).
 */
public final class LocFixtures {
    private LocFixtures() {
    }

    static final double DEG = Math.PI / 180.0;
    static final long MS = 1_000_000L;
    /** The rendered camera: focal length (px), image size, and the half fields of view (portrait image) [est]. */
    static final double FOCAL_PX = 600.0;
    static final double HALF_FOV_X_RAD = 21.0 * DEG;
    static final double HALF_FOV_Y_RAD = 27.0 * DEG;
    /** Tag size in the image: about 54 px at 1 m (LOCALIZATION.md 8.2). */
    static final double PX_AT_1M = 54.0;

    // ------------------------------------------------------------------------------------------------ tuning

    /** {@code QbTuning} as the step-3 view sees it, with per-test overrides ({@code Loc.*} by short name). */
    static final class View implements TuningView {
        final TuningShadow base = new TuningShadow(QbTuning.class);
        final double[] v;
        final List<Consumer<QbLocalizer>> changes = new ArrayList<>();

        View() {
            v = new double[base.slotCount()];
            for (int s = 0; s < v.length; s++) {
                v[s] = base.getDouble(s);
            }
        }

        @Override
        public int slotOf(String name, int element) {
            return base.slotOf(name, element);
        }

        @Override
        public double getDouble(int slot) {
            return v[slot];
        }

        private int slot(String name, int element) {
            int s = base.slotOf("Loc." + name, element);
            if (s < 0) {
                throw new IllegalArgumentException("no Loc tunable " + name);
            }
            return s;
        }

        View set(String name, double d) {
            v[slot(name, 0)] = d;
            return this;
        }

        View set(String name, int element, double d) {
            v[slot(name, element)] = d;
            return this;
        }

        /** A constant changed for one test: applied to the localizer the {@link Rig} builds. */
        View with(Consumer<QbLocalizer> change) {
            changes.add(change);
            return this;
        }

        /** Every fusion source off (odometry-only mode). */
        View sourcesOff() {
            return with(l -> {
                l.tagParams.enabled = false;
                l.wallParams.enabled = false;
                l.anchorParams.enabled = false;
            });
        }
    }

    // ------------------------------------------------------------------------------------------------ Kinetic (G23)

    /** The estimator exactly as {@link QbLocalizer} builds it, with the defaults pushed. */
    static KineticPoseEstimator estimator() {
        KineticPoseEstimator est = Vision.newEstimator(FieldFrames.HALF_M / FieldFrames.M_PER_IN, TagMap.ID_MIN,
                TagMap.COUNT);
        Vision.configure(est, KineticPoseEstimator.SHADOW, QbLocalizer.EST_MAX_AGE_MS, QbLocalizer.EST_MAX_JUMP_INCHES,
                QbLocalizer.EST_RECOVER_FRAMES, QbLocalizer.EST_MAX_SPIN_DPS, QbLocalizer.EST_MAX_SPEED_IPS,
                QbTuning.Loc.MAX_TAG_RANGE_M / FieldFrames.M_PER_IN, QbLocalizer.EST_ODO_STD_INCHES,
                QbLocalizer.EST_ODO_STD_RAD);
        return est;
    }

    // ------------------------------------------------------------------------------------------------ the rig

    /** One robot and its step-5 inputs: set the truth, call {@link #step}, read {@link #pose}. */
    static final class Rig {
        final View view;
        final QbLocalizer loc;
        final LocFrame f = new LocFrame();
        final PoseState pose = new PoseState();
        final LocSignals sig = new LocSignals();
        final LoopContext ctx = new LoopContext();
        final HiveModel hives = new HiveModel();
        final OdometryInputs odo = new OdometryInputs();
        final ImuInputs imu = new ImuInputs();
        final TurretInputs turret = new TurretInputs();
        final LiftInputs lift = new LiftInputs();
        final WallSensorInputs walls = new WallSensorInputs();
        final LimelightInputs ll = new LimelightInputs();
        final MatchInputs match = new MatchInputs();
        final DriveOutputs drive = new DriveOutputs();
        final PoseSeed seed = new PoseSeed();
        final Camera camera = new Camera();

        /** Truth (frame F) and the odometry origin (the truth pose the Pinpoint reads as 0, 0, 0). */
        double x;
        double y;
        double h;
        double turretRad;
        double liftM;
        double ox0;
        double oy0;
        double oh0;
        /** Odometry error added to every reading (odometry frame; a slip or a reset jump). */
        double odoErrX;
        double odoErrY;
        double odoErrH;
        /** False: the guard refused this loop's reading (held). */
        boolean odomOk = true;
        long frameKey;
        /** Limelight latency (ms): capture plus targeting, and the read lag after the hub stamp. */
        double captureLatencyMs = 10.0;
        double targetingLatencyMs = 10.0;
        double readLagMs = 5.0;
        boolean hiveAudUpRed = true;
        boolean hiveAudUpBlue = false;
        /** Render the four wall sensors from the truth each loop (the localizer's own wall geometry and bias). */
        boolean wallsOn;
        /** The guards chose the IMU heading mode: a fresh IMU heading (the truth) each loop. */
        boolean imuMode;

        Rig() {
            this(new View());
        }

        Rig(View view) {
            this.view = view;
            loc = new QbLocalizer(view);
            for (Consumer<QbLocalizer> c : view.changes) {
                c.accept(loc);
            }
            f.odometry = odo;
            f.imu = imu;
            f.turret = turret;
            f.lift = lift;
            f.walls = walls;
            f.limelight = ll;
            f.match = match;
            f.hives = hives;
            f.drive = drive;
            f.signals = sig;
            f.ctx = ctx;
            f.tuning = view;
            f.turretZeroValid = true;
            f.liftZeroKnown = true;
            match.phase = MatchInputs.Phase.RUNNING;
            match.opModeKind = MatchInputs.Kind.TELEOP;
            ctx.nowNs = 1_000_000_000L;
            odo.connected = true;
            odo.status = OdometryInputs.Status.READY;
            odo.deviceHz = 1500.0;
            imu.connected = true;
            turret.connected = true;
            lift.connected = true;
            ll.connected = true;
            ll.pipeline = 0;
        }

        /** Puts the robot at a truth pose and makes it the odometry origin. */
        Rig at(double xM, double yM, double hRad) {
            x = xM;
            y = yM;
            h = hRad;
            ox0 = xM;
            oy0 = yM;
            oh0 = hRad;
            return this;
        }

        /** Seeds the localizer at the truth (start-wall sigmas). */
        Rig seedAtTruth() {
            seed.set(PoseSeed.Kind.START, x, y, h, 0.003, 0.025, 1.5 * DEG, 0.0, ctx.nowNs);
            loc.seed(seed);
            return this;
        }

        /** Both HIVEs CONFIRMED in the rig's states. */
        Rig hivesConfirmed() {
            hives.setLimits(1, 0.0, 2.1);
            hives.reportFit(TagMap.HIVE_RED, hiveAudUpRed ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP, 0L);
            hives.reportFit(TagMap.HIVE_BLUE, hiveAudUpBlue ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP, 0L);
            return this;
        }

        /** The odometry reading (odometry frame) of the truth pose, plus the injected error. */
        void fillOdometry() {
            double c = Math.cos(-oh0);
            double s = Math.sin(-oh0);
            double dx = x - ox0;
            double dy = y - oy0;
            double rx = c * dx - s * dy + odoErrX;
            double ry = s * dx + c * dy + odoErrY;
            odo.xMm = rx * 1000.0;
            odo.yMm = ry * 1000.0;
            odo.headingRad = wrap(h - oh0 + odoErrH);
        }

        /** One loop of {@code dtS}: inputs from the truth, the guards' signals, then step 5. */
        void step(double dtS) {
            prepare(dtS);
            run();
        }

        /** Step 5 alone (the inputs already prepared): what the budget tests time. */
        void run() {
            loc.update(f, pose);
        }

        /** Fills this loop's inputs and the guards' signals from the truth (no allocation). */
        void prepare(double dtS) {
            double px = odo.xMm;
            double py = odo.yMm;
            ctx.nowNs += (long) (dtS * 1e9);
            ctx.dtS = dtS;
            ctx.dtCappedS = dtS;
            ctx.tS = ctx.nowNs * 1e-9;
            ctx.loopIndex++;
            fillOdometry();
            odo.sampleNs = ctx.nowNs - MS;
            odo.vxMmPerS = dtS > 0 ? (odo.xMm - px) / dtS : 0.0;
            odo.vyMmPerS = dtS > 0 ? (odo.yMm - py) / dtS : 0.0;
            turret.rawCounts = Math.round(turretRad * QbConfig.Turret.COUNTS_PER_RAD);
            turret.sampleNs = odo.sampleNs;
            lift.rawCounts = Math.round(liftM * QbConfig.Lift.COUNTS_PER_M);
            lift.sampleNs = odo.sampleNs;
            imu.fresh = true;
            imu.yawRad = wrap(h - oh0);
            imu.sampleNs = odo.sampleNs;
            if (wallsOn) {
                for (int k = 0; k < WallSensorInputs.FACES; k++) {
                    double r = loc.wallUpdate().predictedReadingM(k, x, y, h);
                    walls.connected[k] = true;
                    walls.fresh[k] = true;
                    walls.timedOut[k] = false;
                    walls.raw[k] = (Double.isNaN(r) ? 5.0 : r) * 1000.0 / QbTuning.Loc.WALL_GAIN[k];
                    walls.sampleNs[k] = odo.sampleNs;
                }
                walls.frontReadNs = ctx.nowNs;
            }
            sig.beginLoop();
            boolean ok = odomOk && odo.connected && odo.status == OdometryInputs.Status.READY;
            sig.odomAccepted = ok;
            if (ok) {
                sig.odomXM = odo.xMm * 0.001;
                sig.odomYM = odo.yMm * 0.001;
                sig.odomHeadingRad = odo.headingRad;
            }
            if (imuMode) {
                sig.headingMode = PoseState.HeadingSource.IMU;
                sig.imuHeadingFresh = true;
                sig.imuYawRad = wrap(h - oh0);
                sig.imuOffsetRad = oh0;
            }
        }

        /** Renders this loop's Limelight frame from the truth (a new frame key), captured {@code ageMs} ago. */
        void frame() {
            frameKey++;
            long readNs = ctx.nowNs + (long) (1e-3 * MS);
            ll.readNs = readNs;
            ll.hubStampNs = readNs - (long) (readLagMs * MS);
            ll.captureLatencyMs = captureLatencyMs;
            ll.targetingLatencyMs = targetingLatencyMs;
            ll.stalenessMs = readLagMs;
            ll.frameKey = frameKey;
            ll.connected = true;
            camera.render(ll, x, y, h, turretRad, liftM, hiveAudUpRed, hiveAudUpBlue);
        }

        /** {@code n} loops of 20 ms without frames (fills the histories; the seed lands on the first). */
        Rig warm(int n) {
            for (int i = 0; i < n; i++) {
                step(0.02);
            }
            return this;
        }

        /** Loops with a fresh frame each time. */
        void stepWithFrames(int loops, double dtS) {
            for (int i = 0; i < loops; i++) {
                frame();
                step(dtS);
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ the camera

    /**
     * The test-only projector: the lens on the turret and the lift, the camera's forward, left, and up axes built as
     * vectors, and a pinhole image (no-crosshair angles: right-positive tx, up-positive ty). It shares no code with
     * {@link CameraChain}.
     */
    static final class Camera {
        double axisX = QbConfig.Turret.AXIS_X_M;
        double axisY = QbConfig.Turret.AXIS_Y_M;
        double lensX = QbConfig.Limelight.LENS_X_M;
        double lensY = QbConfig.Limelight.LENS_Y_M;
        double lensZ = QbConfig.Limelight.LENS_Z_M;
        double yaw0 = QbConfig.Limelight.YAW_AT_TURRET0_RAD;
        double pitch = QbConfig.Limelight.PITCH_RAD;
        /** A pitch error the renderer applies and the solver does not know (rad). */
        double pitchError;
        /** Gaussian angle noise (rad, 1 sigma) and its generator. */
        double noiseRad;
        java.util.Random rng = new java.util.Random(1);
        /** Only render these tags (bit mask of {@link TagMap#bit}); 0 = every visible tag. */
        int onlyMask;
        /** Lens and axes of the last render. */
        final double[] lens = new double[3];
        final double[] fwd = new double[3];
        final double[] left = new double[3];
        final double[] up = new double[3];
        private final double[] p = new double[3];
        private final double[] a = new double[2];
        private final double[] ftc = new double[3];

        void pose(double x, double y, double h, double turretRad, double liftM) {
            double ax = axisX + Math.cos(turretRad) * lensX - Math.sin(turretRad) * lensY;
            double ay = axisY + Math.sin(turretRad) * lensX + Math.cos(turretRad) * lensY;
            lens[0] = x + Math.cos(h) * ax - Math.sin(h) * ay;
            lens[1] = y + Math.sin(h) * ax + Math.cos(h) * ay;
            lens[2] = lensZ + liftM;
            double yaw = h + yaw0 + turretRad;
            double pit = pitch + pitchError;
            fwd[0] = Math.cos(pit) * Math.cos(yaw);
            fwd[1] = Math.cos(pit) * Math.sin(yaw);
            fwd[2] = Math.sin(pit);
            left[0] = -Math.sin(yaw);
            left[1] = Math.cos(yaw);
            left[2] = 0.0;
            // up = fwd x left
            up[0] = fwd[1] * left[2] - fwd[2] * left[1];
            up[1] = fwd[2] * left[0] - fwd[0] * left[2];
            up[2] = fwd[0] * left[1] - fwd[1] * left[0];
        }

        /** tx, ty (rad) of a field point, or NaN when it is behind the lens. */
        boolean angles(double px, double py, double pz, double[] out2) {
            double dx = px - lens[0];
            double dy = py - lens[1];
            double dz = pz - lens[2];
            double vf = dx * fwd[0] + dy * fwd[1] + dz * fwd[2];
            double vl = dx * left[0] + dy * left[1] + dz * left[2];
            double vu = dx * up[0] + dy * up[1] + dz * up[2];
            if (vf <= 0) {
                out2[0] = Double.NaN;
                out2[1] = Double.NaN;
                return false;
            }
            out2[0] = Math.atan2(-vl, vf);
            out2[1] = Math.atan2(vu, vf);
            return true;
        }

        /** Renders every visible HIVE tag into {@code ll} (sorted by ID; corners, area, angles). */
        void render(LimelightInputs ll, double x, double y, double h, double turretRad, double liftM, boolean redAudUp,
                    boolean blueAudUp) {
            pose(x, y, h, turretRad, liftM);
            int n = 0;
            for (int id = TagMap.ID_MIN; id <= TagMap.ID_MAX && n < LimelightInputs.MAX_TAGS; id++) {
                if (onlyMask != 0 && (onlyMask & TagMap.bit(id)) == 0) {
                    continue;
                }
                boolean audUp = TagMap.hiveOf(id) == TagMap.HIVE_RED ? redAudUp : blueAudUp;
                TagMap.center(id, audUp, p);
                if (p[2] <= lens[2] || !angles(p[0], p[1], p[2], a)) {
                    continue; // the tags face down: only a camera below them sees them
                }
                if (Math.abs(a[0]) > HALF_FOV_X_RAD || Math.abs(a[1]) > HALF_FOV_Y_RAD) {
                    continue;
                }
                double dx = p[0] - lens[0];
                double dy = p[1] - lens[1];
                double dz = p[2] - lens[2];
                double range = Math.sqrt(dx * dx + dy * dy + dz * dz);
                double tx = a[0] + noiseRad * rng.nextGaussian();
                double ty = a[1] + noiseRad * rng.nextGaussian();
                ll.tagId[n] = id;
                ll.txNcDeg[n] = Math.toDegrees(tx);
                ll.tyNcDeg[n] = Math.toDegrees(ty);
                ll.txDeg[n] = ll.txNcDeg[n];
                ll.tyDeg[n] = ll.tyNcDeg[n];
                double side = PX_AT_1M / range;
                double u = FOCAL_PX * Math.tan(tx);
                double v = FOCAL_PX * Math.tan(ty);
                int k = 4 * n;
                double hs = 0.5 * side;
                ll.cornerX[k] = u - hs;
                ll.cornerY[k] = v - hs;
                ll.cornerX[k + 1] = u + hs;
                ll.cornerY[k + 1] = v - hs;
                ll.cornerX[k + 2] = u + hs;
                ll.cornerY[k + 2] = v + hs;
                ll.cornerX[k + 3] = u - hs;
                ll.cornerY[k + 3] = v + hs;
                ll.taPct[n] = 100.0 * side * side / (640.0 * 480.0);
                n++;
            }
            ll.tagCount = n;
            ll.valid = n > 0;
            ll.botposeTagCount = n;
            FieldFrames.fToFtc(x, y, h, ftc);
            ll.botpose[0] = ftc[0];
            ll.botpose[1] = ftc[1];
            ll.botpose[5] = Math.toDegrees(ftc[2]);
        }
    }

    // ------------------------------------------------------------------------------------------------ budget

    /**
     * The FUSION budget scenario (for {@code budget/Loc*Test}): APPLY mode, every source on, the robot weaving near the
     * viewing pose with a Limelight frame every loop (the worst case: one solve and one {@code addVision} per loop), the
     * IMU heading mode on, and the four wall sensors read every loop. Public because the budget tests live in another
     * package; it wraps {@link Rig}.
     */
    public static final class Bench {
        private final Rig rig;
        private int i;

        public Bench() {
            rig = new Rig(new View().with(l -> l.setEstimatorMode(KineticPoseEstimator.APPLY)));
            rig.wallsOn = true;
            rig.imuMode = true;
            rig.at(VIEW[0], VIEW[1], VIEW[2]).seedAtTruth().hivesConfirmed();
        }

        /** Prepares the next loop's inputs (the truth moves; a new frame). Not part of step 5. */
        public void prepare() {
            i++;
            double s = StrictMath.sin(i * 0.02);
            rig.x = VIEW[0] + 0.05 * s;
            rig.y = VIEW[1] + 0.05 * StrictMath.cos(i * 0.015);
            rig.h = VIEW[2] + 0.05 * s;
            rig.odoErrX = 0.0005 * (i % 40); // a slow slip so the corrections keep running
            rig.frame();
            rig.prepare(0.02);
        }

        /** Step 5 alone. */
        public void run() {
            rig.run();
        }

        /** {@code n} whole loops. */
        public void warm(int n) {
            for (int k = 0; k < n; k++) {
                prepare();
                run();
            }
        }

        public QbLocalizer localizer() {
            return rig.loc;
        }

        public PoseState pose() {
            return rig.pose;
        }
    }

    // ------------------------------------------------------------------------------------------------ walls

    /**
     * A wall-update bench for the FUSION wall tests: a range layer seeded at a believed pose, the four sensors read from a
     * truth pose (raw in mm, gain 1 mm per unit), and one {@link WallUpdate} step per call.
     */
    static final class WallBench {
        static final double DEG = Math.PI / 180.0;
        static final long DT_NS = 20_000_000L;

        final Kalman3 k3 = new Kalman3();
        final PoseUncertainty u = new PoseUncertainty(k3);
        final RangeLayer rl = new RangeLayer(u, k3);
        final WallUpdate.Params p = new WallUpdate.Params();
        final WallUpdate w = new WallUpdate(p);
        final WallUpdate geo = new WallUpdate(new WallUpdate.Params());
        final WallSensors s = new WallSensors();
        final WallSensorInputs in = new WallSensorInputs();
        final WallUpdate.Motion m = new WallUpdate.Motion();
        final OdomHistory oh = new OdomHistory();
        final UpdateRecord[] recs = new UpdateRecord[WallSensorInputs.FACES];
        long now = 1_000_000_000L;
        double tx;
        double ty;
        double th;
        /** Added to every face's true reading (m): a blocked beam, a read-through, a bias. */
        double extraM;
        boolean ehLost;
        int applied;

        WallBench() {
            for (int f = 0; f < WallSensorInputs.FACES; f++) {
                recs[f] = new UpdateRecord();
                s.setCalibration(f, 0.001, 0.0, p.minM[f], Double.POSITIVE_INFINITY);
                in.connected[f] = true;
            }
            s.setLatencyS(0.0);
            m.vyMps = 0.05; // sliding along the red wall: not still, no normal speed
        }

        /** Truth and belief at the same pose. */
        WallBench at(double x, double y, double h) {
            truth(x, y, h);
            believe(x, y, h);
            return this;
        }

        WallBench truth(double x, double y, double h) {
            tx = x;
            ty = y;
            th = h;
            return this;
        }

        WallBench believe(double x, double y, double h) {
            rl.beginLoop(0, 0, 0);
            rl.seed(x, y, h);
            u.resetDiagonal(0.03, 0.03, 1.0 * DEG);
            return this;
        }

        /** One loop; returns the reason of face {@code f}. */
        RejectReason step(int f) {
            now += DT_NS;
            for (int k = 0; k < WallSensorInputs.FACES; k++) {
                double r = geo.predictedReadingM(k, tx, ty, th);
                in.raw[k] = Double.isNaN(r) ? 5000.0 : (r + extraM) * 1000.0;
                in.fresh[k] = true;
                in.sampleNs[k] = now;
            }
            rl.beginLoop(rl.odoX(), rl.odoY(), rl.odoH());
            applied = w.process(in, s, ehLost, now, m, oh, rl, u, recs);
            return w.reason(f);
        }

        /** {@code n} loops; returns the last reason of face {@code f}. */
        RejectReason steps(int f, int n) {
            RejectReason r = RejectReason.NONE;
            for (int i = 0; i < n; i++) {
                r = step(f);
            }
            return r;
        }
    }

    // ------------------------------------------------------------------------------------------------ helpers

    static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    /**
     * Fills a {@link TagSolver.TagObs} from a rendered frame (exact map points in the given states), dropping tags under
     * 15 px as {@code TagUpdate} does (TOO_FAR per tag).
     */
    static void observe(LimelightInputs ll, boolean redAudUp, boolean blueAudUp, TagSolver.TagObs obs) {
        obs.clear();
        double[] p = new double[3];
        for (int i = 0; i < ll.tagCount && obs.count < TagSolver.MAX_TAGS; i++) {
            int id = ll.tagId[i];
            if (Vision.tagSizePx(ll, i) < 15.0) {
                continue;
            }
            TagMap.center(id, TagMap.hiveOf(id) == TagMap.HIVE_RED ? redAudUp : blueAudUp, p);
            obs.add(id, Math.toRadians(ll.txNcDeg[i]), Math.toRadians(ll.tyNcDeg[i]), p[0], p[1], p[2],
                    Vision.tagSizePx(ll, i));
        }
    }

    /** A pose that sees 11 tags of both HIVEs at 1 to 2 m (frame F; the camera looks along -x at turret 0). */
    static final double[] VIEW = {2.8, 1.8, 0.0};
}
