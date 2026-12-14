package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.QbTuning.Vision;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * A short history (about {@link Vision#HISTORY_SEC}) of the robot pose, the turret angle, and the lift height, one sample per
 * loop, so a Limelight frame is matched to where the robot and the turret were when the frame was captured (decision 15: the
 * latency timestamps). On the turret, 180 deg/s x 45 ms is 8.1 deg of error without this lookup. Pure Java.
 */
@PortedFrom("skeleton:logic/vision/PoseHistory.java")
public final class PoseHistory {
    /** One loop's state. */
    public static final class Sample {
        public final double t;
        public final Pose2 pose;
        public final double turretDeg;
        public final double liftMm;

        public Sample(double t, Pose2 pose, double turretDeg, double liftMm) {
            this.t = t;
            this.pose = pose;
            this.turretDeg = turretDeg;
            this.liftMm = liftMm;
        }

        /** Camera yaw in the field (deg): heading plus turret (the camera's fixed offset drops out of rates). */
        double yawDeg() {
            return Math.toDegrees(pose.heading) + turretDeg;
        }
    }

    private final Sample[] buf = new Sample[256];
    private int start;
    private int size;

    /** Adds this loop's sample (times must not go backward; an older time clears the history). */
    public void add(double t, Pose2 pose, double turretDeg, double liftMm) {
        if (size > 0 && t < newest().t) {
            clear();
        }
        Sample s = new Sample(t, pose, turretDeg, liftMm);
        if (size == buf.length) {
            start = (start + 1) % buf.length;
            size--;
        }
        buf[(start + size) % buf.length] = s;
        size++;
        while (size > 1 && t - get(0).t > Vision.HISTORY_SEC) {
            start = (start + 1) % buf.length;
            size--;
        }
    }

    public void clear() {
        start = 0;
        size = 0;
    }

    /**
     * Moves every sample by the same correction (in, rad) after the odometry is re-anchored, so a later frame's capture-time
     * lookup sees the corrected pose and not a jump.
     */
    public void offset(double dx, double dy, double dHeading) {
        for (int i = 0; i < size; i++) {
            Sample s = get(i);
            buf[(start + i) % buf.length] = new Sample(s.t, new Pose2(s.pose.x + dx, s.pose.y + dy, s.pose.heading + dHeading),
                    s.turretDeg, s.liftMm);
        }
    }

    public int size() {
        return size;
    }

    private Sample get(int i) {
        return buf[(start + i) % buf.length];
    }

    private Sample newest() {
        return get(size - 1);
    }

    /**
     * The state at time {@code t}, interpolated between the two samples around it (heading on the shorter turn); the newest
     * sample if {@code t} is up to 0.1 s after it; null if {@code t} is before the history or the history is empty.
     */
    public Sample at(double t) {
        if (size == 0) {
            return null;
        }
        Sample last = newest();
        if (t >= last.t) {
            return t - last.t <= 0.1 ? last : null;
        }
        if (t < get(0).t) {
            return null;
        }
        for (int i = size - 1; i > 0; i--) {
            Sample a = get(i - 1);
            Sample b = get(i);
            if (t >= a.t && t <= b.t) {
                double k = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0.0;
                double h = a.pose.heading + k * Angles.error(a.pose.heading, b.pose.heading);
                Pose2 p = new Pose2(a.pose.x + k * (b.pose.x - a.pose.x), a.pose.y + k * (b.pose.y - a.pose.y), h);
                return new Sample(t, p, a.turretDeg + k * (b.turretDeg - a.turretDeg), lerp(a.liftMm, b.liftMm, k));
            }
        }
        return null;
    }

    private static double lerp(double a, double b, double k) {
        if (Double.isNaN(a) || Double.isNaN(b)) {
            return Double.isNaN(a) ? b : a;
        }
        return a + k * (b - a);
    }

    /** The camera's field yaw rate (deg/s) around time {@code t} (chassis turn plus turret turn), NaN if unknown. */
    public double cameraYawRateDegPerSec(double t) {
        double w = 0.05;
        Sample b = at(t);
        Sample a = at(t - w);
        if (a == null || b == null || b.t - a.t < 1e-3) {
            return Double.NaN;
        }
        double d = b.yawDeg() - a.yawDeg();
        d = ((d + 540.0) % 360.0 + 360.0) % 360.0 - 180.0;
        return d / (b.t - a.t);
    }
}
