package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.junit.Before;
import org.junit.Test;

/**
 * The wall-distance sensors as short-range robot evidence (AUTONOMY-BENCHMARK.md 2 item 5): a reading that matches
 * the static field (the walls, the HIVE legs and foot bars, the FLOWERs) never makes a robot; a reading short of it
 * inside the range cap, on {@link WallEvidence#CONFIRM} fresh samples, makes a short-lived beam-only UNKNOWN track on
 * the beam; a dropout is no sample; a lost pose gives no evidence. The evidence is off by default (a null view, the
 * shipped tuning); the tests turn it on at the sim's range through their own tuning root ({@link On}). Each face must
 * pass the static-wall check first; a face whose readings never agree with the static field gives no evidence. In AUTO
 * the half prior decides a beam track's kind (G402).
 */
public class WallEvidenceTest {
    /** The range cap the tests run at (the sim's value; the shipped default is 0, off). */
    static final double RANGE = 0.6;

    /** A tuning root with the evidence on (the laser gain stays the default calibration). */
    public static final class On {
        public static final class World {
            public static double WALL_ROBOT_RANGE_M = RANGE;
            public static double WALL_ROBOT_MARGIN_M = 0.10;
        }
    }

    private TuningShadow view;
    private boolean autoPrior;
    private boolean red = true;
    private double gainScale = 1.0;
    private RobotState s;
    private WallSensorInputs in;
    private WallEvidence beams;
    private RobotTracks robots;
    private double t;

    @Before
    public void setUp() {
        s = new RobotState();
        s.poseValid = true;
        s.loc.trust = Trust.LOCKED;
        in = new WallSensorInputs();
        for (int f = 0; f < WallSensorInputs.FACES; f++) {
            in.connected[f] = true;
        }
        view = new TuningShadow(On.class);
        beams = new WallEvidence(view);
        robots = new RobotTracks();
        t = 0.0;
        autoPrior = false;
        gainScale = 1.0;
    }

    private void pose(double x, double y, double h) {
        s.xM = x;
        s.yM = y;
        s.headingRad = h;
    }

    /** One loop with every face fresh, each reading {@code rangeM[f]} (m) in its sensor's raw units. */
    private void loop(double... rangeM) {
        t += 0.02;
        for (int f = 0; f < WallSensorInputs.FACES; f++) {
            in.fresh[f] = true;
            in.raw[f] = gainScale * rangeM[f] * 1000.0 / WallEvidence.defaultGain(f);
        }
        robots.predict(0.02, t);
        beams.update(in, s, view, robots, autoPrior, red, t);
    }

    /** Drives the static-wall check on every face: poses whose expected range lies in the check's window. */
    private void verifyAll() {
        double[] keep = {s.xM, s.yM, s.headingRad};
        for (int k = 0; k < 4 && !allVerified(); k++) {
            for (double x = 0.6; x <= 1.21 && !allVerified(); x += 0.1) {
                pose(x, x, k * Math.PI / 2.0);
                double[] e = expectedAny();
                loop(e);
                loop(e);
            }
        }
        assertTrue("every face passed the static-wall check", allVerified());
        pose(keep[0], keep[1], keep[2]);
    }

    private boolean allVerified() {
        for (int f = 0; f < WallSensorInputs.FACES; f++) {
            if (!beams.verified(f)) {
                return false;
            }
        }
        return true;
    }

    /** The expected range per face at this pose, unchecked (a lens inside a FLOWER box reads 0). */
    private double[] expectedAny() {
        loop(5.0, 5.0, 5.0, 5.0);
        double[] e = new double[WallSensorInputs.FACES];
        for (int f = 0; f < e.length; f++) {
            e[f] = Math.max(0.01, Math.min(5.0, beams.expectedM(f)));
        }
        return e;
    }

    /** The expected range per face at this pose (one far reading fills them). */
    private double[] expected() {
        loop(5.0, 5.0, 5.0, 5.0);
        double[] e = new double[WallSensorInputs.FACES];
        for (int f = 0; f < e.length; f++) {
            e[f] = beams.expectedM(f);
            assertTrue("an expected range on face " + f, e[f] > 0.0 && e[f] < 10.0);
        }
        return e;
    }

    @Test
    public void theWallsAreNotRobots() {
        verifyAll();
        // near the red alliance wall corner: every face sees a wall within the range cap
        pose(0.45, 0.45, 0.0);
        double[] e = expected();
        for (int i = 0; i < 5; i++) {
            loop(e);
        }
        assertEquals("no robot from wall readings", 0, robots.size());
        assertEquals(0L, beams.observations());
    }

    @Test
    public void aHiveLegIsNotARobot() {
        verifyAll();
        double lx = StaticKeepOuts.legX(0);
        double ly = StaticKeepOuts.legY(0);
        pose(lx - 0.55, ly, 0.0);                          // facing +x, the leg straight ahead
        double[] e = expected();
        double toWall = FieldConfig.FIELD_SIZE_M - s.xM;
        assertTrue("the leg is in the expected range", e[WallSensorInputs.FRONT] < toWall - 0.5);
        assertTrue("the leg is inside the range cap", e[WallSensorInputs.FRONT] < RANGE);
        for (int i = 0; i < 5; i++) {
            loop(e);
        }
        assertEquals("the leg makes no robot", 0, robots.size());
    }

    @Test
    public void aFlowerIsNotARobot() {
        verifyAll();
        // straight at FLOWER 0 from the field side, along its axis off the wall
        double fx = StaticKeepOuts.flowerX(0);
        double fy = StaticKeepOuts.flowerY(0);
        double cx = FieldConfig.FIELD_SIZE_M / 2.0;
        double cy = FieldConfig.FIELD_SIZE_M / 2.0;
        double h = StrictMath.atan2(fy - cy, fx - cx);
        double d = 0.75;
        pose(fx - d * StrictMath.cos(h), fy - d * StrictMath.sin(h), h);
        double[] e = expected();
        for (int i = 0; i < 5; i++) {
            loop(e);
        }
        assertEquals("the FLOWER makes no robot", 0, robots.size());
    }

    @Test
    public void aShortReadingInTheOpenMakesAShortLivedRobotTrack() {
        verifyAll();
        pose(1.2, 1.0, 0.0);                               // open floor, facing +x
        double[] e = expected();
        assertTrue(e[WallSensorInputs.FRONT] > 1.0);
        double[] r = e.clone();
        r[WallSensorInputs.FRONT] = 0.30;
        loop(r);
        assertEquals("one sample is not enough", 0, robots.size());
        loop(r);
        assertEquals("confirmed: a robot ahead", 1, robots.size());
        assertTrue(robots.beamOnly(0));
        assertEquals(TrackKind.UNKNOWN, robots.kind(0));
        assertTrue("the track is ahead of us", robots.x(0) > s.xM + 0.30);
        assertEquals("on the beam", s.yM, robots.y(0), 0.15);
        assertTrue(beams.robot(WallSensorInputs.FRONT));
        // the reading clears: the beam-only track dies after its short life
        for (int i = 0; i < 40; i++) {
            loop(e);
        }
        assertEquals("a beam-only track is short-lived", 0, robots.size());
    }

    @Test
    public void aReadingPastTheCapOrWithinTheMarginIsNoRobot() {
        verifyAll();
        pose(1.2, 1.0, 0.0);
        double[] e = expected();
        double[] r = e.clone();
        r[WallSensorInputs.FRONT] = RANGE + 0.1;
        loop(r);
        loop(r);
        loop(r);
        assertEquals("past the range cap", 0, robots.size());
        pose(0.45, 0.45, 0.0);
        e = expected();
        r = e.clone();
        r[WallSensorInputs.REAR] = e[WallSensorInputs.REAR] - WallEvidence.WALL_ROBOT_MARGIN_M / 2.0;
        loop(r);
        loop(r);
        loop(r);
        assertEquals("within the margin of the wall", 0, robots.size());
    }

    @Test
    public void aDropoutIsNoSampleAndALostPoseIsNoEvidence() {
        verifyAll();
        pose(1.2, 1.0, 0.0);
        double[] e = expected();
        double[] r = e.clone();
        r[WallSensorInputs.FRONT] = 0.30;
        double[] drop = e.clone();
        drop[WallSensorInputs.FRONT] = 0.0;
        loop(r);
        loop(drop);
        assertEquals(0, robots.size());
        loop(r);
        assertEquals("a dropout does not break the run", 1, robots.size());

        setUp();
        verifyAll();
        pose(1.2, 1.0, 0.0);
        s.loc.trust = Trust.LOST;
        for (int i = 0; i < 4; i++) {
            loop(e[0], e[1], e[2], e[3]);
            loop(0.30, e[1], e[2], e[3]);
        }
        assertEquals("no evidence without a pose", 0, robots.size());
        assertFalse(beams.robot(WallSensorInputs.FRONT));
    }

    @Test
    public void offByDefault() {
        verifyAll();
        pose(1.2, 1.0, 0.0);
        double[] e = expected();
        beams = new WallEvidence(null);                    // the shipped default
        robots = new RobotTracks();
        double[] r = e.clone();
        r[WallSensorInputs.FRONT] = 0.30;
        for (int i = 0; i < 5; i++) {
            loop(e);
            loop(r);
            loop(r);
        }
        assertEquals("the shipped default (0) is off", 0.0, org.firstinspires.ftc.teamcode.config.QbTuning.World
                .WALL_ROBOT_RANGE_M, 0.0);
        assertEquals("no robot while off", 0, robots.size());
        assertFalse(beams.verified(WallSensorInputs.FRONT));
    }

    @Test
    public void aFaceWhoseGainIsWrongNeverGivesEvidence() {
        // the sim plant's scale against the default calibration: every reading is 0.3 of the true range
        gainScale = 0.303;
        for (int k = 0; k < 4; k++) {
            for (double x = 0.6; x <= 1.21; x += 0.1) {
                pose(x, x, k * Math.PI / 2.0);
                double[] e = expectedAny();
                loop(e);
                loop(e);
                loop(e);
            }
        }
        for (int f = 0; f < WallSensorInputs.FACES; f++) {
            assertFalse("face " + f + " fails the static-wall check", beams.verified(f));
        }
        assertEquals("no phantom robot beside us", 0, robots.size());
        assertEquals(0L, beams.observations());
    }

    @Test
    public void inAutoTheHalfPriorDecidesABeamTrack() {
        verifyAll();
        autoPrior = true;
        // our half (red: x under the middle): the partner
        pose(1.0, 1.0, 0.0);
        double[] e = expected();
        double[] r = e.clone();
        r[WallSensorInputs.FRONT] = 0.30;
        loop(r);
        loop(r);
        assertEquals(1, robots.size());
        assertTrue(robots.x(0) < FieldConfig.FIELD_SIZE_M / 2.0);
        assertEquals("a beam robot on our half in AUTO is the partner", TrackKind.PARTNER, robots.kind(0));
        // their half: an opponent
        robots = new RobotTracks();
        pose(2.4, 1.0, 0.0);
        e = expected();
        assertTrue(e[WallSensorInputs.FRONT] > 0.8);
        r = e.clone();
        r[WallSensorInputs.FRONT] = 0.30;
        loop(r);
        loop(r);
        assertEquals(1, robots.size());
        assertEquals("a beam robot on their half in AUTO is an opponent", TrackKind.OPPONENT, robots.kind(0));
    }
}
