package org.firstinspires.ftc.teamcode.io.hardware;

/**
 * Where {@link HardwareParts} gets its devices: the robot's {@code HardwareMap} ({@link HardwareMapSource}) or a test's
 * plain fakes. Every method returns null for a device that is missing, of the wrong type, or that threw while being
 * looked up; none throws.
 */
interface DeviceSource {
    /** The Control Hub ({@code ch}) or the Expansion Hub. */
    Dev.Hub hub(boolean ch);

    Dev.Motor motor(String name);

    Dev.Servo servo(String name);

    Dev.CrServo crServo(String name);

    Dev.Analog analog(String name);

    Dev.Digital digital(String name);

    Dev.Pinpoint pinpoint(String name);

    Dev.Imu imu(String name);

    Dev.Limelight limelight(String name);

    Dev.Range range(String name);

    Dev.Color color(String name);

    /** The webcam is configured (M1 reads nothing from it). */
    boolean webcam(String name);

    /** Driver Station gamepad 1 or 2 ({@code index} 0 or 1). */
    Dev.Pad pad(int index);
}
