package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.QbTuning.Anchor;
import org.firstinspires.ftc.teamcode.config.QbTuning.Flower;
import org.firstinspires.ftc.teamcode.config.QbTuning.Robot;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * Contact re-anchors (decision 15; eval section 4 "Before any sensor, in code"). A flat shield face stalled against a wall at a
 * known station fixes the axes the contact sets:
 * <ul>
 *   <li>GARDEN corner (proposal/autos-draft.json R1): left side on the audience wall, front on the red wall, heading 180. Fixes x
 *       and y; fixes heading only when the odometry heading is already within {@link Anchor#HEADING_FIX_MAX_DEG} of 180 and the
 *       chassis did not turn during the stall (two flush walls).</li>
 *   <li>LOADING ZONE: front on the red wall inside the zone, facing it. One wall: fixes x only, never heading (a bumper corner
 *       can stall on the wall several degrees off square).</li>
 *   <li>FLOWER seat ({@link #flowerSeatAlongHeading}): no stall evidence, so only the along-heading axis is corrected from S3.</li>
 * </ul>
 * The robot center's distance from a contacted wall uses the ACTUAL heading: a robot turned by t from square touches with a
 * corner, so the center sits (extent x cos t + side half-length x |sin t|) from the wall, not the square-on extent.
 * "Stalled" means the pose is within {@link Anchor#WINDOW_IN} of the anchor on each fixed axis with the heading within
 * {@link Anchor#HEADING_DEG}, the chassis slower than {@link Anchor#STALL_SPEED_MPS}, and the drive command pushing into every
 * contact face by at least {@link Anchor#PUSH_MIN}, all held for {@link Anchor#STALL_SEC}. An anchor fires once per contact.
 * Written for RED; BLUE is the half turn. Pure Java.
 */
@PortedFrom("skeleton:logic/field/ContactAnchors.java")
public final class ContactAnchors {
    /** The wall-contact stations. */
    public enum Station {
        GARDEN_CORNER, LOADING_ZONE
    }

    /** A re-anchor: the station and the corrected pose. */
    public static final class Result {
        public final Station station;
        public final Pose2 pose;

        Result(Station station, Pose2 pose) {
            this.station = station;
            this.pose = pose;
        }
    }

    private final double[] since = {Double.NaN, Double.NaN};
    private final boolean[] fired = new boolean[2];
    /** The chassis stayed under {@link Anchor#HEADING_STILL_DEG_PER_SEC} for the whole stall so far. */
    private final boolean[] turnStill = new boolean[2];

    /**
     * The bottom-rail face a shield touches sits this far inside the wall face that frame F's origin is on (in;
     * {@code FieldConfig.FIELD_RAIL_INSET_M}, CONFIG-GEN.md 4.7). Every contact pose adds it on each contacted axis.
     */
    public static final double RAIL_INSET_IN = FieldConfig.FIELD_RAIL_INSET_M / 0.0254;

    /**
     * The GARDEN corner pose (RED): left side on the audience wall, front on the red wall, facing the red wall. M0: x is the
     * front extent and y the half width, the same square-on distances {@link #anchored} uses (the CAD start box is not
     * exactly square: front extent 226.2 mm, half width 226.0 mm), each plus the rail inset.
     */
    public static Pose2 redGardenCorner() {
        return redGardenCorner(RAIL_INSET_IN);
    }

    /** {@link #redGardenCorner()} with the rail inset given (in), so a test can check a nonzero inset. */
    static Pose2 redGardenCorner(double railInsetIn) {
        return Pose2.ofDegrees(railInsetIn + Robot.FRONT_EXTENT_MM / 25.4, railInsetIn + Robot.WIDTH_MM / 2.0 / 25.4,
                180.0);
    }

    /** The LOADING ZONE contact pose (RED): front on the red wall, facing it; y is free (only checked against the zone). */
    public static Pose2 redLoadingZone(double y) {
        return redLoadingZone(y, RAIL_INSET_IN);
    }

    /** {@link #redLoadingZone(double)} with the rail inset given (in). */
    static Pose2 redLoadingZone(double y, double railInsetIn) {
        return Pose2.ofDegrees(railInsetIn + Robot.FRONT_EXTENT_MM / 25.4, y, 180.0);
    }

    /**
     * Distance (in) from a contacted wall to the robot center for a face with this half-extent normal to the wall and this
     * half-extent along it, turned {@code offSquareRad} from square (the contact is a corner).
     */
    static double centerFromWallIn(double normalHalfMm, double alongHalfMm, double offSquareRad) {
        double t = Math.abs(offSquareRad);
        return (normalHalfMm * StrictMath.cos(t) + alongHalfMm * StrictMath.sin(t)) / 25.4;
    }

    /**
     * One loop.
     *
     * @param pose     the odometry pose (field frame)
     * @param omegaRadPerSec the chassis turn rate
     * @param fwdCmd   the applied robot-frame drive command, forward (power)
     * @param leftCmd  the applied robot-frame drive command, left (power)
     * @return a re-anchor (axes it does not fix are the input pose's), or null
     */
    public Result update(Pose2 pose, double speedMps, double omegaRadPerSec, double fwdCmd, double leftCmd, Alliance alliance,
                         double nowSec) {
        if (!Anchor.ENABLED) {
            return null;
        }
        Pose2 red = alliance.toRed(pose, FieldPoints.SIZE_IN);
        Result out = null;
        for (Station s : Station.values()) {
            boolean ok = speedMps < Anchor.STALL_SPEED_MPS && near(s, red) && pushing(s, fwdCmd, leftCmd);
            int i = s.ordinal();
            if (!ok) {
                since[i] = Double.NaN;
                if (!near(s, red)) {
                    fired[i] = false;  // left the station: the next contact may fire again
                }
                continue;
            }
            boolean still = Math.abs(Math.toDegrees(omegaRadPerSec)) < Anchor.HEADING_STILL_DEG_PER_SEC;
            if (Double.isNaN(since[i])) {
                since[i] = nowSec;
                turnStill[i] = true;
            }
            turnStill[i] &= still;
            if (!fired[i] && nowSec - since[i] >= Anchor.STALL_SEC) {
                fired[i] = true;
                out = new Result(s, alliance.fromRed(anchored(s, red, turnStill[i]), FieldPoints.SIZE_IN));
            }
        }
        return out;
    }

    /** The anchored RED-frame pose for a stall at station {@code s}: the fixed axes set, the others kept from {@code red}. */
    static Pose2 anchored(Station s, Pose2 red, boolean turnStill) {
        return anchored(s, red, turnStill, RAIL_INSET_IN);
    }

    /** {@link #anchored(Station, Pose2, boolean)} with the rail inset given (in), so a test can check a nonzero inset. */
    static Pose2 anchored(Station s, Pose2 red, boolean turnStill, double railInsetIn) {
        double off = Angles.error(Math.PI, red.heading);
        double halfW = Robot.WIDTH_MM / 2.0;
        double halfL = Robot.LENGTH_MM / 2.0;
        if (s == Station.GARDEN_CORNER) {
            boolean fixHeading = turnStill && Math.toDegrees(Math.abs(off)) <= Anchor.HEADING_FIX_MAX_DEG;
            double t = fixHeading ? 0.0 : off;
            double x = railInsetIn + centerFromWallIn(Robot.FRONT_EXTENT_MM, halfW, t);  // front on the red wall
            double y = railInsetIn + centerFromWallIn(halfW, halfL, t);                   // left side on the audience wall
            return new Pose2(x, y, fixHeading ? Math.PI : red.heading);
        }
        return new Pose2(railInsetIn + centerFromWallIn(Robot.FRONT_EXTENT_MM, halfW, off), red.y, red.heading);
    }

    /** True if the RED-frame pose is at the station (fixed axes and heading within the window; LZ: y inside the zone). */
    static boolean near(Station s, Pose2 red) {
        double c = FieldPoints.CONTACT_IN;
        boolean heading = Math.toDegrees(Angles.distance(red.heading, Math.PI)) <= Anchor.HEADING_DEG;
        if (!heading || Math.abs(red.x - c) > Anchor.WINDOW_IN) {
            return false;
        }
        if (s == Station.GARDEN_CORNER) {
            return Math.abs(red.y - c) <= Anchor.WINDOW_IN;
        }
        return red.y >= FieldPoints.RED_LOADING_ZONE_Y_MIN_IN + Anchor.LZ_MARGIN_IN
                && red.y <= FieldPoints.RED_LOADING_ZONE_Y_MAX_IN - Anchor.LZ_MARGIN_IN;
    }

    /** True if the command pushes into every contact face (front for both; left too at the GARDEN corner). */
    static boolean pushing(Station s, double fwdCmd, double leftCmd) {
        if (fwdCmd < Anchor.PUSH_MIN) {
            return false;
        }
        return s != Station.GARDEN_CORNER || leftCmd >= Anchor.PUSH_MIN;
    }

    /**
     * The FLOWER seat re-anchor without contact evidence: the odometry pose moved only along the seat heading, onto the S3-corrected
     * seat pose ({@link #flowerSeat}); the cross axis and the heading are kept.
     */
    public static Pose2 flowerSeatAlongHeading(Pose2 odometry, Pose2 seat, double s3Mm) {
        Pose2 fixed = flowerSeat(seat, s3Mm);
        double c = StrictMath.cos(fixed.heading);
        double sn = StrictMath.sin(fixed.heading);
        double along = (fixed.x - odometry.x) * c + (fixed.y - odometry.y) * sn;
        return new Pose2(odometry.x + along * c, odometry.y + along * sn, odometry.heading);
    }

    /**
     * The FLOWER seat re-anchor: the seat pose (left side on the wall, square), moved back along its heading by how much farther S3
     * reads than {@link Flower#SEAT_TARGET_MM} (the FLOWER is farther ahead, so the robot is farther back). With no S3 reading,
     * the seat pose itself.
     */
    public static Pose2 flowerSeat(Pose2 seat, double s3Mm) {
        if (Double.isNaN(s3Mm)) {
            return seat;
        }
        double back = (s3Mm - Flower.SEAT_TARGET_MM) / 25.4;
        return new Pose2(seat.x - back * StrictMath.cos(seat.heading), seat.y - back * StrictMath.sin(seat.heading), seat.heading);
    }
}
