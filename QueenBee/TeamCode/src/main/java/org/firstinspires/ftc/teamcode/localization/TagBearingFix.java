package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

import java.util.List;

/**
 * Camera position from two or more tag bearings with a known camera yaw (decision 14: compare the Limelight pose with odometry).
 * Each tag at a known field point p lies along a field direction (camera yaw plus its pitch-corrected bearing) from the camera,
 * so the camera lies on the line through p with that direction; the least-squares crossing of those lines is the camera
 * position. The range comes from the ANGULAR SPACING of the tags, not from their elevation, so it does not depend on the camera
 * pitch, the tag heights, or the HIVE row (only on which tags are seen). A yaw error turns the solution about the tags, so its
 * position error is about range x yaw error sideways; the aim trim takes yaw error separately. Inches and radians. Pure Java.
 */
@PortedFrom("skeleton:logic/vision/TagBearingFix.java")
public final class TagBearingFix {
    /** A crossing: camera field x, y (in), the RMS distance of the camera from the bearing lines (in), and the tag count. */
    public static final class Result {
        public final double x;
        public final double y;
        public final double rmsIn;
        public final int tags;

        Result(double x, double y, double rmsIn, int tags) {
            this.x = x;
            this.y = y;
            this.rmsIn = rmsIn;
            this.tags = tags;
        }
    }

    private TagBearingFix() {
    }

    /**
     * The crossing of the bearing lines, or null if fewer than two tags, the bearings spread less than {@code minSpreadRad}, the
     * lines are near parallel, or any tag would sit behind the camera.
     *
     * @param fieldPts      tag field points {x, y} (in)
     * @param fieldBearings field direction from the camera to each tag (rad, ccw from +x)
     */
    public static Result solve(List<double[]> fieldPts, List<Double> fieldBearings, double minSpreadRad) {
        int n = fieldPts.size();
        if (n < 2 || fieldBearings.size() != n) {
            return null;
        }
        double ref = fieldBearings.get(0);
        double lo = 0.0;
        double hi = 0.0;
        double a11 = 0;
        double a12 = 0;
        double a22 = 0;
        double b1 = 0;
        double b2 = 0;
        for (int i = 0; i < n; i++) {
            double phi = fieldBearings.get(i);
            double rel = StrictMath.atan2(StrictMath.sin(phi - ref), StrictMath.cos(phi - ref));
            lo = Math.min(lo, rel);
            hi = Math.max(hi, rel);
            double ux = StrictMath.cos(phi);
            double uy = StrictMath.sin(phi);
            // P = I - u u^T projects onto the line's normal.
            double p11 = 1 - ux * ux;
            double p12 = -ux * uy;
            double p22 = 1 - uy * uy;
            double[] p = fieldPts.get(i);
            a11 += p11;
            a12 += p12;
            a22 += p22;
            b1 += p11 * p[0] + p12 * p[1];
            b2 += p12 * p[0] + p22 * p[1];
        }
        if (hi - lo < minSpreadRad) {
            return null;
        }
        double det = a11 * a22 - a12 * a12;
        if (Math.abs(det) < 1e-9) {
            return null;
        }
        double cx = (a22 * b1 - a12 * b2) / det;
        double cy = (a11 * b2 - a12 * b1) / det;
        double sum = 0;
        for (int i = 0; i < n; i++) {
            double phi = fieldBearings.get(i);
            double ux = StrictMath.cos(phi);
            double uy = StrictMath.sin(phi);
            double dx = fieldPts.get(i)[0] - cx;
            double dy = fieldPts.get(i)[1] - cy;
            if (dx * ux + dy * uy <= 0) {
                return null;  // the tag would be behind the camera
            }
            double perp = dx * uy - dy * ux;
            sum += perp * perp;
        }
        return new Result(cx, cy, Math.sqrt(sum / n), n);
    }
}
