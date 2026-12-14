package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.QbTuning.Wall;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.math.Median;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * Wall relocalization from the four wall distance sensors (decision 14). When a sensor's face is square to a wall (heading within
 * {@link Wall#SQUARE_BAND_DEG} of the wall normal), the robot is slow ({@link Wall#MAX_SPEED_MPS}, {@link Wall#MAX_TURN_DEG_PER_SEC}),
 * the median reading is inside {@link Wall#MIN_MM} to {@link Wall#MAX_MM}, the beam does not land on a FLOWER or a listed clear
 * panel stretch ({@link Wall#TRANSPARENT_ZONES_IN}), and the reading is within {@link Wall#GATE_MM} of what the pose predicts
 * (a beam that reads through the clear polycarbonate or hits a robot or a ball is far off), the reading fixes ONE axis of the
 * pose: x against the red or blue wall, y against the audience or rear wall. Heading is never taken from one sensor.
 * <p>
 * Anything steady inside the gate (a ball against the perimeter, a robot, a bumper) would pull a still robot's pose onto it if
 * each fix took a fraction of the error again and again, so: the gate is narrow; two consecutive medians must agree within
 * {@link Wall#AGREE_MM} (a steady reading); each fix moves the axis by {@link Wall#FIX_GAIN} of the error but never more than
 * {@link Wall#MAX_STEP_MM}; and one face may move the pose at most {@link Wall#MAX_PER_STILL_MM} in total until the robot moves
 * again (its medians and budget restart then). The perimeter is the field square 0 to {@link FieldPoints#SIZE_IN}. Readings never
 * change alliance: walls are field walls. Pure Java.
 */
@PortedFrom("skeleton:logic/field/WallRanging.java")
public final class WallRanging {
    /** A sensor face: its beam direction in the robot frame (deg, ccw from forward). */
    public enum Face {
        FRONT(0.0), LEFT(90.0), REAR(180.0), RIGHT(-90.0);

        public final double dirDeg;

        Face(double dirDeg) {
            this.dirDeg = dirDeg;
        }

        /** Sensor face position in the robot frame (mm): {forward, left}. */
        public double[] positionMm() {
            switch (this) {
                case FRONT:
                    return new double[]{Wall.FRONT_X_MM, Wall.FRONT_Y_MM};
                case LEFT:
                    return new double[]{Wall.LEFT_X_MM, Wall.LEFT_Y_MM};
                case REAR:
                    return new double[]{Wall.REAR_X_MM, Wall.REAR_Y_MM};
                default:
                    return new double[]{Wall.RIGHT_X_MM, Wall.RIGHT_Y_MM};
            }
        }
    }

    /** A field wall. Codes 0 to 3 are used by {@link Wall#TRANSPARENT_ZONES_IN}. */
    public enum FieldWall {
        RED(0, true, 0.0), BLUE(1, true, FieldPoints.SIZE_IN), AUDIENCE(2, false, 0.0), REAR(3, false, FieldPoints.SIZE_IN);

        public final int code;
        /** True if the wall fixes x (it is a line x = const); false if it fixes y. */
        public final boolean fixesX;
        /** Its coordinate (in). */
        public final double at;

        FieldWall(int code, boolean fixesX, double at) {
            this.code = code;
            this.fixesX = fixesX;
            this.at = at;
        }
    }

    /** One accepted reading. */
    public static final class Fix {
        public final Face face;
        public final FieldWall wall;
        /** The robot center's coordinate on the fixed axis (in). */
        public final double axisIn;
        /** Measured minus predicted reading (mm): the odometry error along the beam. */
        public final double innovationMm;

        Fix(Face face, FieldWall wall, double axisIn, double innovationMm) {
            this.face = face;
            this.wall = wall;
            this.axisIn = axisIn;
            this.innovationMm = innovationMm;
        }
    }

    private final Median[] medians = new Median[Face.values().length];
    private final FieldWall[] medianWall = new FieldWall[Face.values().length];
    private final double[] lastFixSec = new double[Face.values().length];
    /** The previous median per face (NaN if none since the last restart). */
    private final double[] prevMedian = new double[Face.values().length];
    /** Correction (mm) each face has applied since the robot last moved. */
    private final double[] usedMm = new double[Face.values().length];
    private final Fix[] lastFix = new Fix[Face.values().length];
    private String lastReason = "";

    public WallRanging() {
        for (int i = 0; i < medians.length; i++) {
            medians[i] = new Median(Math.max(1, Wall.MEDIAN_N));
            lastFixSec[i] = Double.NEGATIVE_INFINITY;
            prevMedian[i] = Double.NaN;
        }
    }

    /** The wall a face looks at square-on for this heading, or null if it is not within the band. */
    public static FieldWall wallFacing(Face f, double headingRad) {
        double beam = Math.toDegrees(headingRad) + f.dirDeg;
        double k = Math.rint(beam / 90.0);
        double err = beam - 90.0 * k;
        if (Math.abs(err) > Wall.SQUARE_BAND_DEG) {
            return null;
        }
        int q = (int) (((long) k % 4 + 4) % 4);
        switch (q) {
            case 0:
                return FieldWall.BLUE;
            case 1:
                return FieldWall.REAR;
            case 2:
                return FieldWall.RED;
            default:
                return FieldWall.AUDIENCE;
        }
    }

    /** The beam's angle off the wall normal (rad) for a face and heading. */
    static double offNormal(Face f, double headingRad) {
        double beam = headingRad + Math.toRadians(f.dirDeg);
        double k = Math.rint(beam / (Math.PI / 2.0));
        return beam - k * Math.PI / 2.0;
    }

    /** Sensor face field position (in): {x, y}. */
    static double[] sensorField(Face f, Pose2 pose) {
        double[] p = f.positionMm();
        return new double[]{pose.fieldX(p[0] / 25.4, p[1] / 25.4), pose.fieldY(p[0] / 25.4, p[1] / 25.4)};
    }

    /** The reading (mm) the pose predicts for a face on a wall: the beam length from the sensor face to the wall. */
    public static double expectedMm(Face f, Pose2 pose, FieldWall w) {
        double[] s = sensorField(f, pose);
        double perp = Math.abs((w.fixesX ? s[0] : s[1]) - w.at);
        return perp / StrictMath.cos(offNormal(f, pose.heading)) * 25.4;
    }

    /** Where the beam center lands along the wall (in): y on the red or blue wall, x on the audience or rear wall. */
    static double hitAlongWall(Face f, Pose2 pose, FieldWall w, double readingMm) {
        double[] s = sensorField(f, pose);
        double beam = pose.heading + Math.toRadians(f.dirDeg);
        double r = readingMm / 25.4;
        return w.fixesX ? s[1] + r * StrictMath.sin(beam) : s[0] + r * StrictMath.cos(beam);
    }

    /** True if the beam footprint lands on a FLOWER or a listed clear-panel stretch. */
    public static boolean inRejectZone(FieldWall w, double along, double readingMm) {
        double half = readingMm / 25.4 * StrictMath.tan(Math.toRadians(5.0)) + Wall.ZONE_MARGIN_IN;
        for (double[] c : FieldPoints.FLOWER_CENTERS_IN) {
            boolean onThisWall = nearestWall(c[0], c[1]) == w;
            double flowerAlong = w.fixesX ? c[1] : c[0];
            if (onThisWall && Math.abs(along - flowerAlong) <= FieldPoints.FLOWER_BRACKET_ALONG_WALL_IN / 2.0 + half) {
                return true;
            }
        }
        for (double[] z : Wall.TRANSPARENT_ZONES_IN) {
            if (z.length >= 3 && (int) z[0] == w.code) {
                double lo = Math.min(z[1], z[2]) - half;
                double hi = Math.max(z[1], z[2]) + half;
                if (along >= lo && along <= hi) {
                    return true;
                }
            }
        }
        return false;
    }

    static FieldWall nearestWall(double x, double y) {
        double s = FieldPoints.SIZE_IN;
        double[] d = {x, s - x, y, s - y};
        FieldWall[] w = {FieldWall.RED, FieldWall.BLUE, FieldWall.AUDIENCE, FieldWall.REAR};
        int best = 0;
        for (int i = 1; i < 4; i++) {
            if (d[i] < d[best]) {
                best = i;
            }
        }
        return w[best];
    }

    /**
     * True if the face could fix the pose now (square to a wall, slow, predicted reading in range, not aimed at a reject zone).
     * The front REV 2m is read over I2C only when this is true.
     */
    public static boolean armed(Face f, Pose2 pose, double speedMps, double omegaRadPerSec) {
        FieldWall w = wallFacing(f, pose.heading);
        if (w == null || speedMps > Wall.MAX_SPEED_MPS || Math.abs(Math.toDegrees(omegaRadPerSec)) > Wall.MAX_TURN_DEG_PER_SEC) {
            return false;
        }
        double e = expectedMm(f, pose, w);
        return e >= Wall.MIN_MM - Wall.GATE_MM && e <= Wall.MAX_MM + Wall.GATE_MM
                && !inRejectZone(w, hitAlongWall(f, pose, w, e), e);
    }

    /**
     * One reading checked against the gates, or null (see {@link #lastReason()}).
     *
     * @param readingMm the face's (median) reading, NaN if none
     */
    public Fix check(Face f, double readingMm, Pose2 pose, double speedMps, double omegaRadPerSec) {
        if (Double.isNaN(readingMm)) {
            return reason(null, "no reading");
        }
        FieldWall w = wallFacing(f, pose.heading);
        if (w == null) {
            return reason(null, "not square to a wall");
        }
        if (speedMps > Wall.MAX_SPEED_MPS || Math.abs(Math.toDegrees(omegaRadPerSec)) > Wall.MAX_TURN_DEG_PER_SEC) {
            return reason(null, "moving");
        }
        if (readingMm < Wall.MIN_MM || readingMm > Wall.MAX_MM) {
            return reason(null, "out of range");
        }
        if (inRejectZone(w, hitAlongWall(f, pose, w, readingMm), readingMm)) {
            return reason(null, "FLOWER or clear panel");
        }
        double expected = expectedMm(f, pose, w);
        double innovation = readingMm - expected;
        if (Math.abs(innovation) > Wall.GATE_MM) {
            return reason(null, "too far from the pose");
        }
        // Sensor coordinate on the fixed axis from the reading, then back to the robot center.
        double perpIn = readingMm / 25.4 * StrictMath.cos(offNormal(f, pose.heading));
        double sensorAxis = w.at == 0.0 ? perpIn : w.at - perpIn;
        double[] s = sensorField(f, pose);
        double robotAxis = sensorAxis - ((w.fixesX ? s[0] : s[1]) - (w.fixesX ? pose.x : pose.y));
        return reason(new Fix(f, w, robotAxis, innovation), "");
    }

    private Fix reason(Fix f, String why) {
        lastReason = why;
        return f;
    }

    /**
     * One loop: readings (mm, NaN if none) indexed by {@link Face#ordinal()}. Each face's reading goes through a median of
     * {@link Wall#MEDIAN_N}; two consecutive medians must agree within {@link Wall#AGREE_MM}; each face fixes at most once per
     * {@link Wall#FIX_PERIOD_SEC}, by at most {@link Wall#MAX_STEP_MM}, and by at most {@link Wall#MAX_PER_STILL_MM} in total until
     * the robot moves. Returns the corrected pose, or null if no face fixed anything this loop. Two faces on the same axis (front
     * and rear, or left and right) are averaged.
     */
    public Pose2 update(double[] readingsMm, Pose2 pose, double speedMps, double omegaRadPerSec, double nowSec) {
        boolean moving = speedMps > Wall.MAX_SPEED_MPS || Math.abs(Math.toDegrees(omegaRadPerSec)) > Wall.MAX_TURN_DEG_PER_SEC;
        double sumX = 0;
        int nX = 0;
        double sumY = 0;
        int nY = 0;
        for (Face f : Face.values()) {
            int i = f.ordinal();
            FieldWall w = wallFacing(f, pose.heading);
            if (w != medianWall[i] || moving) {
                // A new wall, or readings from before a move: start the median, the agreement check, and the budget again.
                medians[i].clear();
                medianWall[i] = w;
                prevMedian[i] = Double.NaN;
                usedMm[i] = 0.0;
            }
            double r = readingsMm == null || readingsMm.length <= i ? Double.NaN : readingsMm[i];
            medians[i].add(r);
            if (w == null || Double.isNaN(r) || (Wall.MEDIAN_N > 1 && !medians[i].full())) {
                continue;
            }
            double m = medians[i].value();
            boolean steady = !Double.isNaN(prevMedian[i]) && Math.abs(m - prevMedian[i]) <= Wall.AGREE_MM;
            prevMedian[i] = m;
            if (!steady || nowSec - lastFixSec[i] < Wall.FIX_PERIOD_SEC) {
                continue;
            }
            Fix fix = check(f, m, pose, speedMps, omegaRadPerSec);
            if (fix == null) {
                continue;
            }
            double budgetIn = Math.max(0.0, Wall.MAX_PER_STILL_MM - usedMm[i]) / 25.4;
            double capIn = Math.min(Math.max(0.0, Wall.MAX_STEP_MM) / 25.4, budgetIn);
            if (capIn <= 0.0) {
                lastReason = "correction budget used until the robot moves";
                continue;
            }
            double g = Math.max(0.0, Math.min(1.0, Wall.FIX_GAIN));
            double err = fix.axisIn - (fix.wall.fixesX ? pose.x : pose.y);
            double step = Math.max(-capIn, Math.min(capIn, g * err));
            lastFixSec[i] = nowSec;
            lastFix[i] = fix;
            usedMm[i] += Math.abs(step) * 25.4;
            if (fix.wall.fixesX) {
                sumX += step;
                nX++;
            } else {
                sumY += step;
                nY++;
            }
        }
        if (nX == 0 && nY == 0) {
            return null;
        }
        double x = nX > 0 ? pose.x + sumX / nX : pose.x;
        double y = nY > 0 ? pose.y + sumY / nY : pose.y;
        return new Pose2(x, y, pose.heading);
    }

    /** The last accepted fix of a face, or null. */
    public Fix lastFix(Face f) {
        return lastFix[f.ordinal()];
    }

    /** Why the last {@link #check} gave no fix ("" if it did). */
    public String lastReason() {
        return lastReason;
    }
}
