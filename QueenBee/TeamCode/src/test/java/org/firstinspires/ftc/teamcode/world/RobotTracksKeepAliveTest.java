package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

/**
 * Robot tracks kept alive briefly when the webcam loses them, and kept honest (AUTONOMY-BENCHMARK.md 2 item 5): a
 * confirmed track whose confidence fell under the publish level still publishes for the hold; a beam sample on a
 * camera track refreshes it without a new track; a beam-only track lives only its short life; a prediction run into
 * the wall is dropped, not parked on the wall.
 */
public class RobotTracksKeepAliveTest {
    private RobotTracks tracks;
    private WorldTable out;
    private double t;

    @Before
    public void setUp() {
        tracks = new RobotTracks();
        tracks.setHold(1.0, 0.5);
        out = new WorldTable();
        t = 0.0;
    }

    private void frame(double x, double y, boolean seen, boolean inView) {
        t += 0.05;
        tracks.predict(0.05, t);
        tracks.beginFrame();
        if (seen) {
            tracks.observe(x, y, 0.05, -1, 0.0, t);
        } else if (inView) {
            for (int i = 0; i < tracks.size(); i++) {
                tracks.missedInView(i);
            }
        }
        tracks.publish(out, t);
    }

    @Test
    public void aLostTrackStillPublishesForTheHold() {
        for (int i = 0; i < 4; i++) {
            frame(1.5, 1.5, true, true);
        }
        assertEquals(1, out.robotCount());
        // three in-view misses: the confidence is under the publish level, the hold keeps it
        for (int i = 0; i < 3; i++) {
            frame(0, 0, false, true);
        }
        assertTrue(tracks.conf(0) < RobotTracks.CONF_PUBLISH);
        assertEquals("held", 1, out.robotCount());
        // past the hold it is no longer published
        for (int i = 0; i < 20; i++) {
            frame(0, 0, false, true);
        }
        assertEquals(0, out.robotCount());
    }

    @Test
    public void aBeamOnACameraTrackRefreshesIt() {
        for (int i = 0; i < 3; i++) {
            frame(1.5, 1.5, true, true);
        }
        int k = tracks.observeBeam(1.55, 1.5, 0.1, t);
        assertEquals("the same track", 0, k);
        assertEquals(1, tracks.size());
        assertFalse("still a camera track", tracks.beamOnly(0));
        assertEquals(t, tracks.lastSeenS(0), 1e-12);
    }

    @Test
    public void aBeamOnlyTrackIsShortLived() {
        t = 1.0;
        int k = tracks.observeBeam(1.0, 2.0, 0.1, t);
        assertEquals(0, k);
        assertTrue(tracks.beamOnly(0));
        assertEquals(TrackKind.UNKNOWN, tracks.kind(0));
        tracks.publish(out, t);
        assertEquals("published at once", 1, out.robotCount());
        for (int i = 0; i < 11; i++) {
            frame(0, 0, false, false);
        }
        assertEquals("gone after its life", 0, tracks.size());
    }

    @Test
    public void aPredictionIntoTheWallIsDropped() {
        // a robot driving at the red wall, then lost out of view: the prediction runs into the wall
        for (int i = 0; i < 6; i++) {
            frame(0.60 - 0.08 * i, 1.5, true, true);
        }
        assertEquals(1, tracks.size());
        for (int i = 0; i < 30 && tracks.size() > 0; i++) {
            frame(0, 0, false, false);
            if (tracks.size() > 0) {
                assertTrue("never past the clamp", tracks.x(0) >= RobotTracks.FIELD_CLAMP_M);
            }
        }
        assertEquals("dropped, not parked on the wall", 0, tracks.size());
    }
}
