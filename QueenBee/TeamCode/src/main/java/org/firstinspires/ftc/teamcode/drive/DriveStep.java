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

    /**
     * A path was being followed on the last {@link #step} (the localizer's Pedro view does not snap then, and the AUTO
     * heading gate knows a first path started). Default: never.
     */
    default boolean following() {
        return false;
    }

    /** The heading error of the path being followed on the last step (rad; 0 when idle): SpinWatchdog rule 1. */
    default double headingErrorRad() {
        return 0.0;
    }

    /** The turn rate the path asked for on the last step (rad/s; 0 when idle): SpinWatchdog rule 2. */
    default double pathTurnRadPerS() {
        return 0.0;
    }
}
