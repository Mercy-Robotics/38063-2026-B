package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.localization.LocalizationStep;
import org.firstinspires.ftc.teamcode.localization.RejectReason;
import org.junit.Test;

/** INIT puts the Limelight on the AprilTag pipeline, and warns the drivers while it gives no usable tags. */
public class LimelightPipelineTest {
    /** The sim robot still, its backward-looking camera (turret 0) on the red audience CELL from 1.1 m, in INIT. */
    private static MatchRunner inFront(int pipeline) {
        double x = FieldConfig.HIVE_RED_CENTER_X_M - QbConfig.Limelight.LENS_CAD_Y_M;
        double y = 0.5 * FieldConfig.FIELD_SIZE_M - FieldConfig.HIVE_TAG_ROW_UP_OUT_M - 1.1
                + QbConfig.Turret.AXIS_X_M + QbConfig.Limelight.LENS_CAD_X_M;
        SimWorld.Options o = new SimWorld.Options().seed(21).start(x, y, -0.5 * Math.PI).tags(true);
        o.limelightPipeline = pipeline;
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.IDEAL, new SimKineticPort(), new RobotHooks());
        r.robot.localization().hives().assume(TagMap.HIVE_RED, true);
        r.kind(MatchInputs.Kind.TELEOP);
        return r;
    }

    private static String screen(MatchRunner r) {
        StringBuilder sb = new StringBuilder();
        r.robot.initLines(sb);
        return sb.toString();
    }

    @Test
    public void aCameraLeftOnAnotherPipelineIsSwitchedInInitAndItsTagsAreUsed() {
        MatchRunner r = inFront(3);
        r.loops(100);
        assertFalse(screen(r), screen(r).contains("Limelight"));
        r.phase(MatchInputs.Phase.RUNNING);
        int accepted = 0;
        for (int i = 0; i < 100; i++) {
            r.loop();
            assertTrue(r.robot.localization().localizer().tagOut().reason != RejectReason.WRONG_PIPELINE);
            accepted += r.robot.localization().localizer().tagOut().accepted ? 1 : 0;
        }
        assertTrue("tags accepted: " + accepted, accepted > 0);
    }

    @Test
    public void initWarnsWhileTheCameraIsOnAnotherPipelineOrGivesNoAnswer() {
        LocalizationStep loc = inFront(0).robot.localization();
        LimelightInputs in = new LimelightInputs();
        assertWarns(loc, in, "Limelight gives no answer"); // not connected
        in.connected = true;
        assertWarns(loc, in, "Limelight gives no answer"); // connected, but no result yet
        in.hubStampNs = 1L;
        in.pipeline = 3;
        assertWarns(loc, in, "Limelight on pipeline 3, not 0");
        in.pipeline = 0;
        StringBuilder sb = new StringBuilder();
        loc.cameraLine(in, sb);
        assertEquals("", sb.toString());
    }

    private static void assertWarns(LocalizationStep loc, LimelightInputs in, String text) {
        StringBuilder sb = new StringBuilder();
        loc.cameraLine(in, sb);
        assertTrue(sb.toString(), sb.toString().startsWith(text));
    }

    @Test
    public void theInitScreenWarnsOfADeadCamera() {
        MatchRunner r = inFront(0);
        r.world.tagCamera.reboot(0.0, 1000.0);
        r.loops(50);
        assertTrue(screen(r), screen(r).contains("Limelight gives no answer"));
    }

    /** The switch blocks, so it is refused after START: the tags stay lost, as on the robot. */
    @Test
    public void aCameraThatRestartsOnAnotherPipelineAfterStartIsNotSwitched() {
        MatchRunner r = inFront(0);
        r.loops(50);
        r.phase(MatchInputs.Phase.RUNNING);
        r.loops(50);
        r.parts.limelight.restartOn(3);
        r.loops(100);
        assertEquals(3, r.robot.inputs().limelight.pipeline);
    }

    /** The switch blocks: a silent camera, or one that already reads tags, is not asked. */
    @Test
    public void onlyAnAnsweringCameraOnAnotherPipelineIsAsked() {
        LocalizationStep loc = inFront(0).robot.localization();
        LimelightInputs in = new LimelightInputs();
        in.pipeline = 3;
        assertEquals("never answered", -1, loc.pipelineRequest(in));
        in.connected = true;
        in.hubStampNs = 1L;
        assertEquals("answers", 0, loc.pipelineRequest(in));
        in.connected = false;
        assertEquals("answered, then silent", -1, loc.pipelineRequest(in));
        in.connected = true;
        in.pipeline = 0;
        assertEquals("already right", -1, loc.pipelineRequest(in));
    }
}
