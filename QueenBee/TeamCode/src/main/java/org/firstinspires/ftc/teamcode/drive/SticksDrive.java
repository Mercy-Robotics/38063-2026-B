package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * Robot-centric sticks on gamepad 1: the default {@link DriveStep} and the fallback after a drive exception, so it
 * reads the gamepad directly. In AUTO it holds zero power: a drifting stick must not move the robot.
 */
public final class SticksDrive implements DriveStep {
    private final double[] w = new double[4];

    @Override
    public void step(Inputs in, RobotState state, LoopContext ctx, DriveOutputs out) {
        GamepadInputs g = in.gamepad;
        if (!g.connected[0] || in.match.opModeKind == MatchInputs.Kind.AUTO) {
            out.setAll(0.0, 0.0, 0.0, 0.0, DriveOutputs.Source.STICKS);
            return;
        }
        double forward = -g.leftY[0];
        double left = -g.leftX[0];
        double turnCcw = -g.rightX[0];
        MecanumMath.wheels(forward, left, turnCcw, w);
        out.setAll(w[0], w[1], w[2], w[3], DriveOutputs.Source.STICKS);
    }
}
