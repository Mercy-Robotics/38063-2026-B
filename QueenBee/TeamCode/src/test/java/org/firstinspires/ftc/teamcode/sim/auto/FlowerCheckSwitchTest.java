package org.firstinspires.ftc.teamcode.sim.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotFactory;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.WorldModel;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.junit.After;
import org.junit.Test;

/** LT in INIT turns the camera FLOWER check off in AUTO and TELEOP, and the choice carries into the next OpMode. */
public class FlowerCheckSwitchTest {
    @After
    public void restore() {
        QbTuning.Pit.DISABLE_FLOWER_CHECK = false;
        TuningShadow.bump();
    }

    private static MatchRunner auto() {
        return new AutoRig(3, new TuningShadow(), WorldStep.NONE).r;
    }

    private static MatchRunner teleop() {
        MatchRunner r = new MatchRunner(new SimWorld.Options().seed(3), SimTiming.Mode.IDEAL, KineticPort.NONE,
                RobotFactory.teleopHooks(null, KineticPort.NONE, Bindings.OpMode.QB_TELEOP, null));
        r.kind(MatchInputs.Kind.TELEOP);
        return r;
    }

    /** INIT, {@code presses} of LT, then START: the INIT line and the webcam's request 0.9 m in front of a FLOWER agree. */
    private static void check(MatchRunner r, int presses, boolean on) {
        // at a camera pitch that sees the FLOWER, and made before the key is pressed
        WorldModel world = new WorldModel(r.robot.tuningShadow(), CameraModel.fromConfigAtPitch(Math.toRadians(25.0)),
                PartnerPreset.P0_UNKNOWN);
        r.loops(5);
        for (int k = 0; k < presses; k++) {
            r.parts.gamepads.script.leftTrigger[0] = 1.0;
            r.loops(3);
            r.parts.gamepads.script.leftTrigger[0] = 0.0;
            r.loops(3);
        }
        StringBuilder sb = new StringBuilder();
        r.robot.initLines(sb);
        assertTrue(sb.toString(), sb.toString().contains("FLOWER camera check: " + (on ? "ON" : "OFF")));
        r.phase(MatchInputs.Phase.RUNNING);
        r.loops(5);

        Inputs in = new Inputs();
        in.match.opModeKind = r.kind();
        in.match.phase = MatchInputs.Phase.RUNNING;
        in.match.started = true;
        RobotState s = new RobotState();
        s.tuning = r.robot.tuningShadow();
        s.poseValid = true;
        s.xM = FieldConfig.FLOWER_REAR_AXIS_X_M;
        s.yM = FieldConfig.FLOWER_REAR_AXIS_Y_M - 0.9;
        s.headingRad = Math.PI / 2.0;
        world.update(in, s, new LoopContext());
        WebcamOutputs out = new WebcamOutputs();
        world.webcamRequest(in, s, out);
        assertEquals(r.kind() + " after " + presses + " presses",
                on ? WebcamOutputs.MODE_FLOWER_CHECK : WebcamOutputs.MODE_FIELD, out.mode);
    }

    @Test
    public void onByDefaultInBothModes() {
        check(auto(), 0, true);
        check(teleop(), 0, true);
    }

    @Test
    public void offInAutoInitCarriesIntoTeleopAndARestart() {
        check(auto(), 1, false);
        check(teleop(), 0, false);
        check(auto(), 0, false);
    }

    @Test
    public void teleopInitTurnsItOffAndBackOn() {
        check(teleop(), 1, false);
        check(teleop(), 1, true);
    }
}
