package org.firstinspires.ftc.teamcode.localization;

/**
 * The localization step: the best field pose from the Pinpoint, the
 * hub IMU (IMU mode only), wall ranges, contact anchors, and the Limelight's tags, fused with the pinned estimator.
 * Frame F, SI. {@link QbLocalizer} is the one implementation. The AUTO-to-TeleOp hand-off is not in: it lands with the AUTO program, when {@code HandoffPose} exists.
 */
public interface FieldPoseEstimator {
    /** Seeds the best pose (INIT confirm, START re-assert, hand-off, re-seed): applied at the next accepted reading. */
    void seed(PoseSeed seed);

    /** One loop, step 5: reads {@code in} (this loop's inputs and the guards' signals) and fills {@code out} in place. */
    void update(LocFrame in, PoseState out);
}
