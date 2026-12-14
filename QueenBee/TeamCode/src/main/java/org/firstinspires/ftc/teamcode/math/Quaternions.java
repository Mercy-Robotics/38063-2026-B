package org.firstinspires.ftc.teamcode.math;

/**
 * Quaternion helpers (pure, allocation-free). The hub IMU is read as one quaternion per sample, and yaw, pitch, and roll
 * are computed here, so a read is one I2C transaction instead of three and all four values come from the same sample
 * (ARCHITECTURE.md 5.4, 5.5).
 */
public final class Quaternions {
    private Quaternions() {
    }

    /**
     * Yaw, pitch, and roll (rad) of the unit quaternion (w, x, y, z) into {@code out[0..2]}, in the SDK's
     * {@code YawPitchRollAngles} convention: intrinsic Z (yaw), then X (pitch), then Y (roll), robot frame X right,
     * Y forward, Z up [VERIFY FL-01 against {@code getRobotYawPitchRollAngles} on the hub]. A non-unit quaternion is
     * normalized first; an all-zero one gives NaN (the M3 identity and frozen checks read the raw quaternion).
     */
    public static void yawPitchRoll(double w, double x, double y, double z, double[] out) {
        double n = StrictMath.sqrt(w * w + x * x + y * y + z * z);
        if (!(n > 0.0)) {
            out[0] = Double.NaN;
            out[1] = Double.NaN;
            out[2] = Double.NaN;
            return;
        }
        w /= n;
        x /= n;
        y /= n;
        z /= n;
        double sinPitch = 2.0 * (y * z + w * x);
        if (sinPitch > 1.0) {
            sinPitch = 1.0;
        } else if (sinPitch < -1.0) {
            sinPitch = -1.0;
        }
        out[0] = StrictMath.atan2(2.0 * (w * z - x * y), 1.0 - 2.0 * (x * x + z * z));
        out[1] = StrictMath.asin(sinPitch);
        out[2] = StrictMath.atan2(2.0 * (w * y - x * z), 1.0 - 2.0 * (x * x + y * y));
    }
}
