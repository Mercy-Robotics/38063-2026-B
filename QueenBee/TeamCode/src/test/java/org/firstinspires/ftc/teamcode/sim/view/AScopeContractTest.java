package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.logging.AScopeContract;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.MatchTimeline;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.junit.Test;

/**
 * {@code AScopeContractTest} (the Kinetic viewer contract G47): the entry names, the five phase strings and when each
 * holds on a match clock, the AdvantageScope Driver Station booleans from the phase, the endgame boundary shared with
 * the sim's match clock, the sim's HIVE start state (the match start: red AUD UP, blue REAR UP), and the autonomy
 * entries of AUTONOMY.md 14 (partner, opponents, tracks, ball map by world kind, path, component order).
 */
public class AScopeContractTest {
    @Test
    public void namesAreTheAgreedOnes() {
        assertEquals("AScope/Field/Robot", AScopeContract.ROBOT);
        assertEquals("AScope/Field/Truth", AScopeContract.TRUTH);
        assertArrayEquals(new String[]{"AScope/Field/Pieces/pollen", "AScope/Field/Pieces/nectar/Red",
                "AScope/Field/Pieces/nectar/Blue"}, AScopeContract.PIECE_NAMES);
        assertArrayEquals(new String[]{"AScope/Field/Elements/hiveRed", "AScope/Field/Elements/hiveBlue"},
                AScopeContract.HIVE_NAMES);
        assertEquals("AScope/Field/Shots/TrueArc", AScopeContract.TRUE_ARC);
        assertTrue(AScopeContract.PREDICTED_ARC.startsWith("AScope/Field/Shots/"));
        assertEquals("AScope/Match/Phase", AScopeContract.PHASE);
        assertEquals("AScope/Field/Robot/Components", AScopeContract.COMPONENTS);
        assertEquals(PieceLayout.KINDS, AScopeContract.PIECE_NAMES.length);
        assertEquals(PieceLayout.KINDS, AScopeContract.META_PIECES.length);
    }

    @Test
    public void autonomyNamesAreAutonomy14s() {
        assertEquals("AScope/Field/Partner", AScopeContract.PARTNER);
        assertEquals("AScope/Field/Opponents", AScopeContract.OPPONENTS);
        assertEquals("AScope/Field/Tracks/Robots", AScopeContract.TRACK_ROBOTS);
        String[] balls = {"AScope/Field/Tracks/Balls/pollen", "AScope/Field/Tracks/Balls/nectar/Red",
                "AScope/Field/Tracks/Balls/nectar/Blue", "AScope/Field/Tracks/Balls/unknown"};
        assertEquals("one ball entry per world BallKind, in its order", BallKind.values().length,
                AScopeContract.TRACK_BALL_KINDS);
        for (int k = 0; k < AScopeContract.TRACK_BALL_KINDS; k++) {
            assertEquals(balls[k], AScopeContract.trackBallName(k));
        }
        assertTrue(AScopeContract.trackBallName(BallKind.NECTAR_RED.ordinal()).endsWith("nectar/Red"));
        assertTrue(AScopeContract.trackBallName(BallKind.UNKNOWN.ordinal()).endsWith("unknown"));
        assertTrue(AScopeContract.trackBallMeta(BallKind.NECTAR_BLUE.ordinal()).contains("\"alliance\":\"blue\""));
        assertEquals("AScope/Field/Path/Active", AScopeContract.PATH_ACTIVE);
        String[] parts = {"turret", "hood", "lift", "shovel", "intake"};
        assertEquals("the robot model's component order (AUTONOMY.md 14)", parts.length, AScopeContract.COMPONENT_COUNT);
        for (int i = 0; i < parts.length; i++) {
            assertEquals(parts[i], AScopeContract.componentName(i));
        }
        assertEquals("turret", AScopeContract.componentName(AScopeContract.COMPONENT_TURRET));
        assertEquals("hood", AScopeContract.componentName(AScopeContract.COMPONENT_HOOD));
        assertEquals("lift", AScopeContract.componentName(AScopeContract.COMPONENT_LIFT));
        assertEquals("shovel", AScopeContract.componentName(AScopeContract.COMPONENT_SHOVEL));
        assertEquals("intake", AScopeContract.componentName(AScopeContract.COMPONENT_INTAKE));
        for (String m : new String[]{AScopeContract.META_PARTNER, AScopeContract.META_OPPONENTS,
                AScopeContract.META_TRACK_ROBOTS, AScopeContract.META_PATH, AScopeContract.trackBallMeta(0)}) {
            assertTrue(m, m.contains("\"frame\":\"ftc\""));
        }
        assertTrue("components are robot-relative", AScopeContract.META_COMPONENTS.contains("\"frame\":\"robot\""));
        assertTrue(AScopeContract.META_COMPONENTS.contains("turret,hood,lift,shovel,intake"));
    }

    @Test
    public void phaseStrings() {
        assertNull("INIT has no phase", AScopeContract.phase(false, false, false, 120.0, false));
        assertEquals("auto", AScopeContract.phase(true, false, false, 120.0, false));
        assertEquals("transition", AScopeContract.phase(false, true, false, 120.0, false));
        assertEquals("teleop", AScopeContract.phase(false, false, true, 60.0, false));
        assertEquals("teleop", AScopeContract.phase(false, false, true, 20.001, false));
        assertEquals("endgame", AScopeContract.phase(false, false, true, 20.0, false));
        assertEquals("endgame", AScopeContract.phase(false, false, true, 0.5, false));
        assertEquals("ended", AScopeContract.phase(false, false, false, 0.0, true));
        assertEquals("ended wins", "ended", AScopeContract.phase(true, true, true, 0.0, true));
    }

    @Test
    public void driverStationBooleansFollowThePhase() {
        assertEquals("/DriverStation/Enabled", AScopeContract.DS_ENABLED);
        assertEquals("/DriverStation/Autonomous", AScopeContract.DS_AUTONOMOUS);
        String[] phases = {null, "auto", "transition", "teleop", "endgame", "ended"};
        boolean[] enabled = {false, true, false, true, true, false};
        boolean[] auto = {false, true, false, false, false, false};
        for (int i = 0; i < phases.length; i++) {
            assertEquals(phases[i], enabled[i], AScopeContract.enabled(phases[i]));
            assertEquals(phases[i], auto[i], AScopeContract.autonomous(phases[i]));
        }
    }

    @Test
    public void theEndgameBoundaryIsTheSims() {
        assertEquals("ENDGAME is the final 0:20 (manual Table 9-1)", 20.0, AScopeContract.ENDGAME_LEFT_S, 0.0);
        assertEquals(MatchTimeline.ENDGAME_LEFT_S, AScopeContract.ENDGAME_LEFT_S, 0.0);
        assertEquals(MatchTimeline.FLOWER_OPENS_LEFT_S, AScopeContract.FLOWER_OPENS_LEFT_S, 0.0);
    }

    @Test
    public void flowerOpensIsAMarkOnceAtOneMinuteNotAPhase() {
        assertTrue(AScopeContract.flowerOpens(true, 60.02, 60.0));
        assertTrue(AScopeContract.flowerOpens(true, Double.POSITIVE_INFINITY, 59.0));
        assertFalse("once", AScopeContract.flowerOpens(true, 60.0, 59.98));
        assertFalse("TELEOP only", AScopeContract.flowerOpens(false, 60.02, 60.0));
        assertFalse(AScopeContract.flowerOpens(true, 120.0, 60.001));
        assertEquals("still teleop at 1:00", "teleop", AScopeContract.phase(false, false, true, 60.0, false));
        assertFalse("phase readers skip it", AScopeContract.FLOWER_DATA.contains("\"phase\""));
        assertNull(AScopeLogConvert.practicePhase("{\"kind\":\"practice\",\"label\":\""
                + AScopeContract.FLOWER_LABEL + "\",\"data\":" + AScopeContract.FLOWER_DATA + "}"));
    }

    @Test
    public void phaseOnAMatchClock() {
        MatchTimeline c = new MatchTimeline();
        long s = 1_000_000_000L;
        c.transition(0L);
        c.teleop(8 * s);
        String[] want = {"transition", "teleop", "teleop", "endgame", "endgame", "ended"};
        long[] at = {7 * s, 8 * s, 107 * s, 108 * s, 127 * s, 128 * s};
        for (int i = 0; i < at.length; i++) {
            long t = at[i];
            assertEquals("t=" + t / s, want[i], AScopeContract.phase(false, c.inTransition(t), c.inTeleop(t),
                    c.leftS(t), c.ended(t)));
        }
    }

    @Test
    public void theSimStartsAtTheMatchStart() {
        SimWorld.Options o = new SimWorld.Options();
        assertTrue("red: audience CELL up", o.redHiveAudUp);
        assertFalse("blue: rear (scoring) CELL up", o.blueHiveAudUp);
        HiveView v = HiveView.manual();
        assertEquals(-0.5236, v.angle(o.redHiveAudUp ? 1.0 : -1.0), 1e-4);
        assertEquals(0.5236, v.angle(o.blueHiveAudUp ? 1.0 : -1.0), 1e-4);
    }
}
