package org.firstinspires.ftc.teamcode.queenbee.logic.field;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Anchor;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Flower;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Robot;
import org.firstinspires.ftc.teamcode.queenbee.logic.geometry.Pose2;
import org.junit.Test;

/** Decision 15: contact re-anchors at the GARDEN corner, the LOADING ZONE, and the FLOWER seat; and the drift record. */
public class ContactAnchorsTest {
    private static final double C = FieldPoints.CONTACT_IN;
    private static final double DT = 0.02;

    /** Runs {@code seconds} of loops; returns the first re-anchor, or null. */
    private static ContactAnchors.Result run(ContactAnchors a, Pose2 pose, double fwd, double left, Alliance al, double t0,
                                             double seconds) {
        ContactAnchors.Result first = null;
        for (double t = t0; t < t0 + seconds; t += DT) {
            ContactAnchors.Result r = a.update(pose, 0.01, 0.0, fwd, left, al, t);
            if (r != null && first == null) {
                first = r;
            }
        }
        return first;
    }

    @Test
    public void gardenCornerSetsXYAndHeading() {
        ContactAnchors a = new ContactAnchors();
        Pose2 drifted = Pose2.ofDegrees(C + 1.5, C - 1.0, 178.5);  // heading within HEADING_FIX_MAX_DEG: it is corrected
        assertNull(run(a, drifted, 0.18, 0.18, Alliance.RED, 0.0, Anchor.STALL_SEC - 0.05));
        ContactAnchors.Result r = run(a, drifted, 0.18, 0.18, Alliance.RED, Anchor.STALL_SEC - 0.05, 0.2);
        assertNotNull(r);
        assertEquals(ContactAnchors.Station.GARDEN_CORNER, r.station);
        assertEquals(C, r.pose.x, 1e-9);
        assertEquals(C, r.pose.y, 1e-9);
        assertEquals(180.0, Math.abs(r.pose.headingDegrees()), 1e-9);
        // Once per contact.
        assertNull(run(a, drifted, 0.18, 0.18, Alliance.RED, 1.0, 1.0));
        // Leaving the corner and coming back fires again.
        a.update(Pose2.ofDegrees(40.0, 40.0, 180.0), 0.5, 0.0, 0, 0, Alliance.RED, 3.0);
        assertNotNull(run(a, drifted, 0.18, 0.18, Alliance.RED, 4.0, 1.0));
    }

    @Test
    public void gardenNeedsAPushIntoBothWalls() {
        Pose2 at = Pose2.ofDegrees(C, C, 180.0);
        assertNull(run(new ContactAnchors(), at, 0.18, 0.0, Alliance.RED, 0.0, 1.0));
        assertNull(run(new ContactAnchors(), at, 0.0, 0.18, Alliance.RED, 0.0, 1.0));
        // Moving: no stall.
        ContactAnchors a = new ContactAnchors();
        for (double t = 0; t < 1.0; t += DT) {
            assertNull(a.update(at, 0.3, 0.0, 0.18, 0.18, Alliance.RED, t));
        }
        // Facing the wrong way: no anchor.
        assertNull(run(new ContactAnchors(), Pose2.ofDegrees(C, C, 90.0), 0.18, 0.18, Alliance.RED, 0.0, 1.0));
    }

    @Test
    public void loadingZoneSetsXOnlyWithTheActualHeading() {
        // One wall: a bumper corner stalled 8 deg off square. Heading is NOT snapped to 180 (the IMU heading is better than
        // that), and x is the center's real distance from the wall with the corner touching, not the square-on extent.
        ContactAnchors a = new ContactAnchors();
        Pose2 odo = Pose2.ofDegrees(C + 2.0, 105.0, 188.0);
        ContactAnchors.Result r = run(a, odo, 0.2, 0.0, Alliance.RED, 0.0, 1.0);
        assertNotNull(r);
        assertEquals(ContactAnchors.Station.LOADING_ZONE, r.station);
        double t = Math.toRadians(8.0);
        double expectX = (Robot.FRONT_EXTENT_MM * Math.cos(t) + Robot.WIDTH_MM / 2.0 * Math.sin(t)) / 25.4;
        assertEquals(expectX, r.pose.x, 1e-9);
        assertTrue(r.pose.x > C + 1.0);  // about 29 mm farther than CONTACT_IN at 8 deg
        assertEquals(105.0, r.pose.y, 1e-9);
        assertEquals(odo.heading, r.pose.heading, 1e-12);
        // Square on, it is the contact distance.
        ContactAnchors.Result sq = run(new ContactAnchors(), Pose2.ofDegrees(C + 2.0, 105.0, 180.0), 0.2, 0.0, Alliance.RED, 0.0,
                1.0);
        assertEquals(C, sq.pose.x, 1e-9);
        // Outside the zone along the wall: nothing.
        assertNull(run(new ContactAnchors(), Pose2.ofDegrees(C, 90.0, 180.0), 0.2, 0.0, Alliance.RED, 0.0, 1.0));
    }

    @Test
    public void theGardenCornerKeepsTheHeadingUnlessItIsAlreadyClose() {
        // 5 deg off (inside the station window, outside HEADING_FIX_MAX_DEG): x and y are fixed with the actual heading, the
        // heading is kept.
        Pose2 odo = Pose2.ofDegrees(C + 1.0, C + 1.0, 175.0);
        ContactAnchors.Result r = run(new ContactAnchors(), odo, 0.18, 0.18, Alliance.RED, 0.0, 1.0);
        assertNotNull(r);
        assertEquals(odo.heading, r.pose.heading, 1e-12);
        double t = Math.toRadians(5.0);
        assertEquals((Robot.FRONT_EXTENT_MM * Math.cos(t) + Robot.WIDTH_MM / 2.0 * Math.sin(t)) / 25.4, r.pose.x, 1e-9);
        // Turning during the stall: no heading fix either.
        ContactAnchors a = new ContactAnchors();
        Pose2 close = Pose2.ofDegrees(C + 1.0, C + 1.0, 179.0);
        ContactAnchors.Result first = null;
        for (double s = 0; s < 1.0; s += DT) {
            ContactAnchors.Result x = a.update(close, 0.01, Math.toRadians(5.0), 0.18, 0.18, Alliance.RED, s);
            if (x != null && first == null) {
                first = x;
            }
        }
        assertNotNull(first);
        assertEquals(close.heading, first.pose.heading, 1e-12);
    }

    @Test
    public void blueIsTheHalfTurn() {
        Pose2 redCorner = Pose2.ofDegrees(C + 1.0, C + 1.0, 179.0);
        Pose2 blueCorner = Alliance.BLUE.fromRed(redCorner, FieldPoints.SIZE_IN);
        ContactAnchors.Result r = run(new ContactAnchors(), blueCorner, 0.18, 0.18, Alliance.BLUE, 0.0, 1.0);
        assertNotNull(r);
        Pose2 expected = Alliance.BLUE.fromRed(ContactAnchors.redGardenCorner(), FieldPoints.SIZE_IN);
        assertEquals(expected.x, r.pose.x, 1e-9);
        assertEquals(expected.y, r.pose.y, 1e-9);
        assertEquals(0.0, Math.toDegrees(r.pose.heading), 1e-9);
    }

    @Test
    public void flowerSeatUsesS3AlongTheHeading() {
        Pose2 seat = Pose2.ofDegrees(30.0, 120.0, 90.0);
        Pose2 same = ContactAnchors.flowerSeat(seat, Flower.SEAT_TARGET_MM);
        assertEquals(30.0, same.x, 1e-9);
        assertEquals(120.0, same.y, 1e-9);
        // S3 reads 1 in long: the FLOWER is farther ahead, so the robot is 1 in back along its heading.
        Pose2 back = ContactAnchors.flowerSeat(seat, Flower.SEAT_TARGET_MM + 25.4);
        assertEquals(30.0, back.x, 1e-9);
        assertEquals(119.0, back.y, 1e-9);
        assertEquals(seat.heading, back.heading, 1e-12);
        assertEquals(seat.y, ContactAnchors.flowerSeat(seat, Double.NaN).y, 1e-12);
    }

    @Test
    public void theFlowerSeatReanchorMovesOnlyAlongTheHeading() {
        // No stall evidence at the seat: the cross axis and the heading stay as odometry has them.
        Pose2 seat = Pose2.ofDegrees(30.0, 120.0, 90.0);
        Pose2 odo = Pose2.ofDegrees(31.5, 118.0, 93.0);
        Pose2 fixed = ContactAnchors.flowerSeatAlongHeading(odo, seat, Flower.SEAT_TARGET_MM + 25.4);
        assertEquals(31.5, fixed.x, 1e-9);   // cross axis (x for heading 90) kept
        assertEquals(119.0, fixed.y, 1e-9);  // along the heading: the S3-corrected seat
        assertEquals(odo.heading, fixed.heading, 1e-12);
    }

    @Test
    public void driftIsRecordedPerSource() {
        PoseDrift d = new PoseDrift();
        assertTrue(Double.isNaN(d.rmsIn(PoseDrift.Source.WALL)));
        assertEquals("WALL none", d.line(PoseDrift.Source.WALL));
        d.record(PoseDrift.Source.WALL, Pose2.ofDegrees(10, 10, 0), Pose2.ofDegrees(13, 14, 0));
        d.record(PoseDrift.Source.WALL, Pose2.ofDegrees(10, 10, 0), Pose2.ofDegrees(10, 10, 2));
        assertEquals(2, d.count(PoseDrift.Source.WALL));
        assertEquals(Math.sqrt(12.5), d.rmsIn(PoseDrift.Source.WALL), 1e-9);
        assertEquals(2.0, d.lastDeg(PoseDrift.Source.WALL), 1e-9);
        assertEquals(0, d.count(PoseDrift.Source.TAGS));
        assertTrue(d.line(PoseDrift.Source.WALL).startsWith("WALL 2 (rms 3.5 in"));
    }
}
