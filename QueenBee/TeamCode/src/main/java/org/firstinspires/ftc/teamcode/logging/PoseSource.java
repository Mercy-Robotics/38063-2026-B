package org.firstinspires.ftc.teamcode.logging;

/**
 * Where {@link InputLog} reads a readable pose at the end of each loop (step 14): the fused field pose for
 * {@code /Field/Robot} (the wiring adapts {@code RobotState}, which this pure package cannot import) or the sim's true pose
 * for {@code /Field/Truth}. Meters and radians, Pedro frame. Read on the OpMode thread; never allocates.
 */
public interface PoseSource {
    /** False when there is no pose this loop (nothing is written). */
    boolean poseValid();

    double poseXM();

    double poseYM();

    double poseHeadingRad();
}
