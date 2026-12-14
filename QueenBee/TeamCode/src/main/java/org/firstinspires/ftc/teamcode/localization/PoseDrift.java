package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Pose2;

import java.util.Locale;

/**
 * Drift measurement (decision 14: compare the wall sensors, the Limelight tag pose, and the contact re-anchors with the Pinpoint
 * odometry). Each correction is recorded as reference minus odometry, per source: the last error, the count, and the RMS
 * position error. The drive team and the bench (eval bench test 1) read it from telemetry. Pure Java.
 */
@PortedFrom("skeleton:logic/field/PoseDrift.java")
public final class PoseDrift {
    /** Where a reference pose came from. */
    public enum Source { WALL, TAGS, CONTACT }

    private final int[] count = new int[Source.values().length];
    private final double[] sumSq = new double[Source.values().length];
    private final double[] lastIn = new double[Source.values().length];
    private final double[] lastDeg = new double[Source.values().length];

    /** Records reference minus odometry. Only the axes the reference fixes should differ. */
    public void record(Source s, Pose2 odometry, Pose2 reference) {
        int i = s.ordinal();
        double d = odometry.distanceTo(reference);
        count[i]++;
        sumSq[i] += d * d;
        lastIn[i] = d;
        lastDeg[i] = Math.toDegrees(Angles.error(odometry.heading, reference.heading));
    }

    public int count(Source s) {
        return count[s.ordinal()];
    }

    /** RMS position error (in), NaN with no samples. */
    public double rmsIn(Source s) {
        int i = s.ordinal();
        return count[i] == 0 ? Double.NaN : Math.sqrt(sumSq[i] / count[i]);
    }

    public double lastIn(Source s) {
        return count[s.ordinal()] == 0 ? Double.NaN : lastIn[s.ordinal()];
    }

    public double lastDeg(Source s) {
        return count[s.ordinal()] == 0 ? Double.NaN : lastDeg[s.ordinal()];
    }

    /** One telemetry line, for example "WALL 3 (rms 0.8 in, last 0.5 in 0.0 deg)". */
    public String line(Source s) {
        if (count(s) == 0) {
            return s + " none";
        }
        return String.format(Locale.US, "%s %d (rms %.1f in, last %.1f in %.1f deg)", s, count(s), rmsIn(s), lastIn(s),
                lastDeg(s));
    }
}
