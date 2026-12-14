package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.QbTuning.Vision;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.TagObservation;
import org.firstinspires.ftc.teamcode.math.Pose2;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * The Limelight on the turret (decisions 12, 13, and 15), one new frame at a time:
 * <ol>
 *   <li>Latency: the frame's capture time is now minus its age (staleness plus capture and targeting latency, from the result);
 *       the robot pose, turret angle, and lift height at that time come from {@link PoseHistory}.</li>
 *   <li>Frame gates: too old, no history at capture, the camera turning faster than
 *       {@link Vision#MAX_CAMERA_YAW_RATE_DEG_PER_SEC}, or a lift move within {@link Vision#LIFT_MOVE_REJECT_SEC}.</li>
 *   <li>Own-alliance ID filter ({@link TagMap#ownTag}); portrait (tx, ty) turned upright; pitch-corrected bearing and
 *       elevation ({@link LimelightGeometry}).</li>
 *   <li>HIVE state from relative evidence: each tag's elevation is compared with BOTH HIVE states and votes for the nearer one
 *       (by {@link Vision#HIVE_STATE_MARGIN_DEG}); a tag far from both ({@link Vision#ELEVATION_GATE_DEG}) is dropped. Only tags
 *       that vote for the assumed state are used. A frame whose tags all vote for the other state sets {@link #hiveMismatch()};
 *       {@link Vision#HIVE_FLIP_FRAMES} such frames in a row report a tip once ({@link #takeHiveFlip()}).</li>
 *   <li>Aim trim: on the own UP CELL's tags, measured minus predicted bearing (they must agree within
 *       {@link Vision#BEARING_SPREAD_MAX_DEG}) is the yaw error of pose heading plus turret angle. A mean error above
 *       {@link Vision#ZERO_SUSPECT_DEG} gives NO fix and latches {@link #zeroSuspect()} (a bad hand zero must never open the fire
 *       permit with a saturated trim). Otherwise it is low-pass filtered with time constant {@link Vision#AIM_TRIM_TAU_SEC} into
 *       {@link #aimTrimDeg()} and the frame becomes the latest fix ({@link #fixAgeSec}) for the fire permit.</li>
 *   <li>Pose: two or more voting tags whose bearings spread enough give the camera position where their bearing lines cross
 *       ({@link TagBearingFix}: range from angular spacing, not from elevation and pitch), then the robot position at capture
 *       (heading from odometry); a crossing with a small residual is offered as {@link #takePoseFix()} with the odometry pose at
 *       the same time.</li>
 * </ol>
 * Pure Java.
 */
@PortedFrom("skeleton:logic/vision/LimelightTracker.java")
public final class LimelightTracker {
    /** One Limelight result: an id that changes with each new frame, its age at loop start (s), and its tags. */
    public static final class Frame {
        public final long key;
        public final double ageSec;
        public final List<TagObservation> tags;

        public Frame(long key, double ageSec, List<TagObservation> tags) {
            this.key = key;
            this.ageSec = ageSec;
            this.tags = tags == null ? Collections.<TagObservation>emptyList() : tags;
        }
    }

    /** A pose fix from the tags: the fitted robot pose and the odometry pose at the same capture time. */
    public static final class PoseFix {
        public final Pose2 fitted;
        public final Pose2 odometryAtCapture;
        public final double captureSec;
        public final double rmsIn;
        public final int tags;

        PoseFix(Pose2 fitted, Pose2 odometryAtCapture, double captureSec, double rmsIn, int tags) {
            this.fitted = fitted;
            this.odometryAtCapture = odometryAtCapture;
            this.captureSec = captureSec;
            this.rmsIn = rmsIn;
            this.tags = tags;
        }
    }

    /** One tag's HIVE-state vote. */
    enum Vote { ASSUMED, OTHER, AMBIGUOUS, BAD }

    private long lastKey = Long.MIN_VALUE;
    private double aimTrimDeg;
    private double lastTrimCaptureSec = Double.NaN;
    private double lastFixSec = Double.NEGATIVE_INFINITY;
    private Pose2 fixPose;
    private int tagsUsed;
    private String reject = "no frame";
    private boolean hiveMismatch;
    private int flipFrames;
    private boolean hiveFlip;
    private boolean zeroSuspect;
    private double zeroSuspectDeg = Double.NaN;
    private boolean zeroCheckPassed;
    private PoseFix poseFix;
    private double lastErrorDeg = Double.NaN;

    /** A tag's vote: its measured elevation against the elevation each HIVE state predicts. */
    static Vote vote(double elevDeg, double predAssumedDeg, double predOtherDeg) {
        double ea = Math.abs(elevDeg - predAssumedDeg);
        double eo = Math.abs(elevDeg - predOtherDeg);
        if (Math.min(ea, eo) > Vision.ELEVATION_GATE_DEG) {
            return Vote.BAD;
        }
        if (ea + Vision.HIVE_STATE_MARGIN_DEG <= eo) {
            return Vote.ASSUMED;
        }
        if (eo + Vision.HIVE_STATE_MARGIN_DEG <= ea) {
            return Vote.OTHER;
        }
        return Vote.AMBIGUOUS;
    }

    /**
     * Processes the frame if it is new.
     *
     * @param lastLiftMoveSec time the lift last moved or was told to move (s, same clock as {@code nowSec})
     */
    public void update(Frame f, double nowSec, Alliance alliance, boolean audienceSideUp, PoseHistory history,
                       double lastLiftMoveSec) {
        if (f == null || f.key == lastKey) {
            return;
        }
        lastKey = f.key;
        tagsUsed = 0;
        double capture = nowSec - f.ageSec;
        if (f.ageSec > Vision.MAX_FRAME_AGE_SEC) {
            reject = "frame too old";
            return;
        }
        PoseHistory.Sample s = history.at(capture);
        if (s == null) {
            reject = "no pose at capture time";
            return;
        }
        double rate = history.cameraYawRateDegPerSec(capture);
        if (!Double.isNaN(rate) && Math.abs(rate) > Vision.MAX_CAMERA_YAW_RATE_DEG_PER_SEC) {
            reject = "camera turning";
            return;
        }
        if (capture - lastLiftMoveSec < Vision.LIFT_MOVE_REJECT_SEC) {
            reject = "lift moving";
            return;
        }
        LimelightGeometry.CameraPose cam = LimelightGeometry.cameraPose(s.pose, s.turretDeg, s.liftMm);
        List<Double> upErrors = new ArrayList<>();
        List<double[]> fieldPts = new ArrayList<>();
        List<Double> fieldBearings = new ArrayList<>();
        int own = 0;
        int votesAssumed = 0;
        int votesOther = 0;
        for (TagObservation t : f.tags) {
            if (!TagMap.ownTag(t.id, alliance)) {
                continue;
            }
            own++;
            double[] up = LimelightGeometry.upright(t.txDeg, t.tyDeg);
            double bearing = LimelightGeometry.bearingDeg(up[0], up[1], Vision.CAMERA_PITCH_DEG);
            double elev = LimelightGeometry.elevationDeg(up[0], up[1], Vision.CAMERA_PITCH_DEG);
            double[] p = TagMap.position(t.id, alliance, audienceSideUp);
            double[] q = TagMap.position(t.id, alliance, !audienceSideUp);
            Vote v = vote(elev, LimelightGeometry.predictedElevationDeg(cam, p[0], p[1], p[2]),
                    LimelightGeometry.predictedElevationDeg(cam, q[0], q[1], q[2]));
            if (v == Vote.OTHER) {
                votesOther++;
            }
            if (v != Vote.ASSUMED) {
                continue;
            }
            votesAssumed++;
            if (TagMap.ownUpCellTag(t.id, alliance, audienceSideUp)) {
                double err = bearing - LimelightGeometry.predictedBearingDeg(cam, p[0], p[1]);
                upErrors.add(Math.toDegrees(StrictMath.atan2(StrictMath.sin(Math.toRadians(err)), StrictMath.cos(Math.toRadians(err)))));
            }
            fieldPts.add(new double[]{p[0], p[1]});
            fieldBearings.add(cam.yaw + Math.toRadians(bearing));
        }
        hiveMismatch = votesOther > 0 && votesAssumed == 0;
        if (hiveMismatch) {
            flipFrames++;
            if (flipFrames >= Math.max(1, Vision.HIVE_FLIP_FRAMES)) {
                hiveFlip = true;
                flipFrames = 0;
            }
        } else if (votesAssumed > 0) {
            flipFrames = 0;
        }
        if (own == 0) {
            reject = "no own tags";
            return;
        }
        if (hiveMismatch) {
            reject = "tag heights match the other HIVE state";
            return;
        }
        if (votesAssumed == 0) {
            reject = "tag heights unclear";
            return;
        }
        if (!upErrors.isEmpty()
                && Collections.max(upErrors) - Collections.min(upErrors) > Vision.BEARING_SPREAD_MAX_DEG) {
            // The UP CELL tags disagree on the yaw error (a position error, or a bad detection): no trim from this frame, but
            // the pose crossing below may still find the position error.
            reject = "tags disagree";
        } else if (!upErrors.isEmpty()) {
            double mean = 0;
            for (double e : upErrors) {
                mean += e;
            }
            mean /= upErrors.size();
            lastErrorDeg = mean;
            double suspect = Math.max(Vision.ZERO_SUSPECT_DEG, Vision.MAX_AIM_TRIM_DEG);
            if (Math.abs(mean) > suspect) {
                // A saturated trim would leave the excess uncorrected with the fire permit open: no fix, latch the warning.
                zeroSuspect = true;
                zeroSuspectDeg = mean;
                reject = String.format(Locale.US, "bearing error %.1f deg: turret zero suspect", mean);
            } else {
                zeroSuspect = false;
                zeroSuspectDeg = Double.NaN;
                if (Math.abs(mean) <= Vision.ZERO_CHECK_OK_DEG) {
                    zeroCheckPassed = true;
                }
                double m = Vision.MAX_AIM_TRIM_DEG;
                double dt = Double.isNaN(lastTrimCaptureSec) ? Double.POSITIVE_INFINITY
                        : Math.max(0.0, capture - lastTrimCaptureSec);
                double alpha = Vision.AIM_TRIM_TAU_SEC <= 0 ? 1.0 : 1.0 - StrictMath.exp(-dt / Vision.AIM_TRIM_TAU_SEC);
                aimTrimDeg += alpha * (Math.max(-m, Math.min(m, mean)) - aimTrimDeg);
                aimTrimDeg = Math.max(-m, Math.min(m, aimTrimDeg));
                lastTrimCaptureSec = capture;
                lastFixSec = capture;
                fixPose = s.pose;
                tagsUsed = upErrors.size();
                reject = "";
            }
        } else {
            reject = "no own UP CELL tags";
        }
        if (fieldPts.size() >= Math.max(2, Vision.MIN_TAGS_FOR_POSE)) {
            TagBearingFix.Result r = TagBearingFix.solve(fieldPts, fieldBearings,
                    Math.toRadians(Vision.MIN_BEARING_SPREAD_FOR_POSE_DEG));
            if (r != null && r.rmsIn <= Vision.MAX_FIT_RESIDUAL_IN) {
                // Back out the lens offset with the odometry heading (the crossing gives no heading).
                double h = s.pose.heading;
                double[] lens = LimelightGeometry.lensInRobotMm(s.turretDeg);
                double lf = lens[0] / 25.4;
                double ll = lens[1] / 25.4;
                double x = r.x - (lf * StrictMath.cos(h) - ll * StrictMath.sin(h));
                double y = r.y - (lf * StrictMath.sin(h) + ll * StrictMath.cos(h));
                Pose2 fitted = new Pose2(x, y, h);
                if (fitted.distanceTo(s.pose) <= Vision.MAX_POSE_JUMP_IN) {
                    poseFix = new PoseFix(fitted, s.pose, capture, r.rmsIn, r.tags);
                }
            }
        }
    }

    /** The aim trim (deg, ccw): add it to the robot-frame aim bearing. */
    public double aimTrimDeg() {
        return aimTrimDeg;
    }

    /**
     * True if the trim may be applied now: a fix within {@code windowSec} and the robot still within
     * {@link Vision#AIM_TRIM_MAX_MOVE_IN} of where it was taken (part of the trim is position error, which changes with range).
     */
    public boolean trimApplies(double nowSec, double windowSec, Pose2 robotNow) {
        return fixWithin(nowSec, windowSec) && fixPose != null && robotNow != null
                && fixPose.distanceTo(robotNow) <= Vision.AIM_TRIM_MAX_MOVE_IN;
    }

    /**
     * The pose was corrected by {@code correctionIn} (in, a wall, tag, or contact fix): a correction larger than
     * {@link Vision#AIM_TRIM_DROP_CORRECTION_IN} drops the trim (its position part was measured on the old pose, and the same error
     * must not be corrected twice); the next frame rebuilds it.
     */
    public void onPoseCorrected(double correctionIn) {
        if (Math.abs(correctionIn) > Vision.AIM_TRIM_DROP_CORRECTION_IN) {
            aimTrimDeg = 0.0;
            lastTrimCaptureSec = Double.NaN;
        }
    }

    /** The last measured mean UP CELL bearing error (deg), NaN if none: the INIT zero check shows it. */
    public double lastErrorDeg() {
        return lastErrorDeg;
    }

    /** Seconds since the latest fix was captured (infinite if none). */
    public double fixAgeSec(double nowSec) {
        return nowSec - lastFixSec;
    }

    /** True if a fix was captured within {@code windowSec}. */
    public boolean fixWithin(double nowSec, double windowSec) {
        return fixAgeSec(nowSec) <= windowSec;
    }

    /** Own UP CELL tags in the latest accepted frame. */
    public int tagsUsed() {
        return tagsUsed;
    }

    /** Why the latest new frame gave no fix ("" if it did). */
    public String reject() {
        return reject;
    }

    /** True if every voting own tag in the latest frame matched the other HIVE state (the HIVE may have tipped). */
    public boolean hiveMismatch() {
        return hiveMismatch;
    }

    /** True once (then cleared) when {@link Vision#HIVE_FLIP_FRAMES} frames in a row showed the other HIVE state. */
    public boolean takeHiveFlip() {
        boolean f = hiveFlip;
        hiveFlip = false;
        return f;
    }

    /**
     * True while the latest UP CELL frame showed a bearing error above {@link Vision#ZERO_SUSPECT_DEG}: the turret zero is
     * suspect (latched until a frame back inside the limit or {@link #reset}, which a re-home calls).
     */
    public boolean zeroSuspect() {
        return zeroSuspect;
    }

    /** The bearing error that set {@link #zeroSuspect()} (deg), NaN if none. */
    public double zeroSuspectDeg() {
        return zeroSuspectDeg;
    }

    /** True once a frame showed the turret zero within {@link Vision#ZERO_CHECK_OK_DEG} (since the last {@link #reset}). */
    public boolean zeroCheckPassed() {
        return zeroCheckPassed;
    }

    /** The newest pose fix, once (null if none since the last call). */
    public PoseFix takePoseFix() {
        PoseFix p = poseFix;
        poseFix = null;
        return p;
    }

    /** Forgets the trim, the fix, and the zero check (a new match, or a re-home). */
    public void reset() {
        aimTrimDeg = 0;
        lastTrimCaptureSec = Double.NaN;
        lastFixSec = Double.NEGATIVE_INFINITY;
        fixPose = null;
        lastKey = Long.MIN_VALUE;
        tagsUsed = 0;
        poseFix = null;
        hiveMismatch = false;
        flipFrames = 0;
        hiveFlip = false;
        zeroSuspect = false;
        zeroSuspectDeg = Double.NaN;
        zeroCheckPassed = false;
        reject = "no frame";
        lastErrorDeg = Double.NaN;
    }

    /**
     * Port Check: one line per tag of a frame, with the raw and upright (tx, ty), the pitch-corrected bearing, the measured
     * elevation, the elevation each HIVE state predicts from the given pose, turret angle, and lift height, and the vote.
     */
    public static List<String> diagnose(List<TagObservation> tags, Pose2 robot, double turretDeg, double liftMm,
                                        Alliance alliance, boolean audienceSideUp) {
        List<String> out = new ArrayList<>();
        LimelightGeometry.CameraPose cam = LimelightGeometry.cameraPose(robot, turretDeg, liftMm);
        for (TagObservation t : tags) {
            double[] up = LimelightGeometry.upright(t.txDeg, t.tyDeg);
            double bearing = LimelightGeometry.bearingDeg(up[0], up[1], Vision.CAMERA_PITCH_DEG);
            double elev = LimelightGeometry.elevationDeg(up[0], up[1], Vision.CAMERA_PITCH_DEG);
            String head = String.format(Locale.US, "tag %d: raw tx %.1f ty %.1f, upright %.1f %.1f, bearing %.1f, elev %.1f", t.id,
                    t.txDeg, t.tyDeg, up[0], up[1], bearing, elev);
            if (!TagMap.ownTag(t.id, alliance)) {
                out.add(head + " (not own)");
                continue;
            }
            double[] p = TagMap.position(t.id, alliance, audienceSideUp);
            double[] q = TagMap.position(t.id, alliance, !audienceSideUp);
            double ea = LimelightGeometry.predictedElevationDeg(cam, p[0], p[1], p[2]);
            double eo = LimelightGeometry.predictedElevationDeg(cam, q[0], q[1], q[2]);
            double pb = LimelightGeometry.predictedBearingDeg(cam, p[0], p[1]);
            out.add(head + String.format(Locale.US, " | predicted bearing %.1f, elev %.1f (assumed) / %.1f (other): %s", pb,
                    ea, eo, vote(elev, ea, eo)));
        }
        return out;
    }
}
