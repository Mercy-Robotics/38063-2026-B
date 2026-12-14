package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;

/**
 * Step 10 of the loop (ARCHITECTURE.md 5.1): sets the four drive powers. M1's default is {@link SticksDrive}; SIM plugs
 * in {@code PedroBridge} (the single follower owner); the TeleOp mixer comes in M5. A drive step reads only the logged
 * inputs, the shared state, and the loop time, and writes only {@link DriveOutputs} (whose setter is the NaN guard). If
 * it throws, {@code Robot} switches to {@link SticksDrive} for the rest of the OpMode.
 */
public interface DriveStep {
    void step(Inputs in, RobotState state, LoopContext ctx, DriveOutputs out);
}
