package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * Robot-centric sticks on gamepad 1 (ARCHITECTURE.md 7.2): the M1 default {@link DriveStep} and the LEGACY fallback
 * after a drive-step exception. Left stick drives (up = forward, left = left), right stick x turns (left =
 * counter-clockwise). The wheel mix is {@link MecanumMath#wheels(double, double, double, double[])} into a reused array, so the loop
 * allocates nothing. It
 * reads gamepad 1 directly, so it works when every other layer has failed. A disconnected pad gives zero power, and so
 * does an AUTO program: in AUTO no stick moves the robot (a worn, drifting stick or a touch), so the AUTO fallback after
 * a drive failure is a zero-power hold with BRAKE. TeleOp, pit, and tuning programs drive on the sticks.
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
