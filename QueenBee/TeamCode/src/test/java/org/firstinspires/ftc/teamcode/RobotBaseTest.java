package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertSame;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.logging.InputRecorder;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceSource;
import org.junit.Test;

import java.io.ByteArrayInputStream;

/**
 * The production hooks keep the match log and the shot surfaces (without them AUTO_SCORE and AIM_ASSIST refuse every
 * shot).
 */
public class RobotBaseTest {
    private static final InputRecorder REC = new InputRecorder() {
        @Override
        public void recordInputs(LoopContext ctx, Inputs in) {
        }

        @Override
        public void recordOutputs(LoopContext ctx, Outputs out) {
        }
    };

    @Test
    public void theBaseCarriesTheLogAndTheSurfaces() {
        ShotSurfaceRebuild.Carry carry = new ShotSurfaceRebuild.Carry();
        RobotHooks base = RobotFactory.robotBase(REC, asset -> new ByteArrayInputStream(new byte[0]), null, carry);
        assertSame(REC, base.recorder);
        assertNotSame(ShotSurfaceSource.NONE, base.shotSurfaces);
        assertSame(carry, base.shotCarry);

        RobotHooks tele = RobotFactory.teleopHooks(null, KineticPort.NONE, Bindings.OpMode.QB_TELEOP, base);
        assertSame("the TeleOp wiring keeps the match log", REC, tele.recorder);
        assertSame("the TeleOp wiring keeps the surfaces", base.shotSurfaces, tele.shotSurfaces);
        assertSame(carry, tele.shotCarry);
        assertNotNull(tele.teleop);
        assertNotNull(tele.superstructure);
    }

    @Test
    public void noAssetsMeansNoSurfaces() {
        RobotHooks base = RobotFactory.robotBase(REC, null, null, null);
        assertSame(ShotSurfaceSource.NONE, base.shotSurfaces);
    }
}
