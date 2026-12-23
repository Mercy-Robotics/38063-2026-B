package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;

/**
 * Step 10 of the loop: sets the four drive powers from the logged inputs, the shared state, and the loop time. If it
 * throws, {@code Robot} switches to {@link SticksDrive} for the rest of the OpMode.
 */
public interface DriveStep {
    void step(Inputs in, RobotState state, LoopContext ctx, DriveOutputs out);

    /** A path was followed on the last {@link #step}. */
    default boolean following() {
        return false;
    }

    /** The path's heading error on the last step (0 when idle), for SpinWatchdog. */
    default double headingErrorRad() {
        return 0.0;
    }

    /** The turn rate the path asked for on the last step (0 when idle), for SpinWatchdog. */
    default double pathTurnRadPerS() {
        return 0.0;
    }
}
