package org.firstinspires.ftc.teamcode.localization;

/**
 * The localization step (LOCALIZATION.md 16; ARCHITECTURE.md 5.1 step 5): the best field pose from the Pinpoint, the
 * hub IMU (IMU mode only), wall ranges, contact anchors, and the Limelight's tags, fused with the pinned estimator.
 * Frame F, SI. {@link QbLocalizer} is the one implementation. The AUTO-to-TeleOp hand-off ({@code saveHandoff},
 * LOCALIZATION.md 11.7) is not in M3: it lands with the AUTO program (M6), when {@code HandoffPose} exists.
 */
public interface FieldPoseEstimator {
    /** Seeds the best pose (INIT confirm, START re-assert, hand-off, re-seed): applied at the next accepted reading. */
    void seed(PoseSeed seed);

    /** One loop, step 5: reads {@code in} (this loop's inputs and the guards' signals) and fills {@code out} in place. */
    void update(LocFrame in, PoseState out);
}
