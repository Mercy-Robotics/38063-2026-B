package org.firstinspires.ftc.teamcode.logging;

/** A pose {@link InputLog} reads at the end of each loop (m, rad, Pedro frame). Never allocates. */
public interface PoseSource {
    /** False when there is no pose this loop (nothing is written). */
    boolean poseValid();

    double poseXM();

    double poseYM();

    double poseHeadingRad();
}
