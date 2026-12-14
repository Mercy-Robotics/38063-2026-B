package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;

/**
 * Thin device adapters (M1-PLAN.md section 4): package-private interfaces around the SDK devices, so the hardware IOs are
 * tested with plain fakes and no mocking library. The live versions are in {@link SdkDev}; each adapter method is one SDK
 * call (one transaction where the SDK makes one), so a test that counts adapter calls counts transactions. Every method
 * may throw whatever the SDK throws; the IOs catch it (ARCHITECTURE.md 6.1).
 * <p>
 * Units are what the SDK gives (counts, volts, mm, rad); the IOs pass them through as raw readings and the subsystems
 * convert (ARCHITECTURE.md 6.1).
 */
final class Dev {
    private Dev() {
    }

    /** One Lynx module (Control Hub or Expansion Hub). */
    interface Hub {
        /** {@code setBulkCachingMode(MANUAL)}. */
        void setManualBulkCaching();

        /** {@code clearBulkCache()}. */
        void clearBulkCache();

        /** One bulk read ({@code getBulkData()}); false when the SDK returned its placeholder (a failed read). */
        boolean bulkRead();

        /** The over-current bit of a motor port from the last bulk read [VERIFY FL-01 that it is in the bulk data]. */
        boolean overCurrent(int motorPort);

        /** {@code getInputVoltage(VOLTS)}: its own transaction (paced, ARCHITECTURE.md 5.5). */
        double inputVolts();

        /** {@code isNotResponding()} (a flag the SDK keeps; no transaction). */
        boolean notResponding();
    }

    /** A DC motor (goBILDA 5203) on a hub port. Reads come from the MANUAL bulk cache after {@link Hub#bulkRead()}. */
    interface Motor {
        void setPower(double power);

        /** Encoder count with the motor object's own direction applied (the SDK negates it for REVERSE). */
        int position();

        /** Encoder counts per second with the motor object's own direction applied. */
        double velocity();

        /** True when the motor object is set to REVERSE. */
        boolean reversed();

        /** The hub port of the motor (for the over-current bit of the bulk data). */
        int port();

        // Slow writes (SlowWriteQueue only, ARCHITECTURE.md 5.6).
        void setReversed(boolean reverse);

        void setBrake(boolean brake);

        void setRunWithoutEncoder();

        void setCurrentAlertAmps(double amps);
    }

    /** A positional servo (Axon, goBILDA LED). */
    interface Servo {
        void setPosition(double position);

        void setReversed(boolean reverse);

        void setPwmEnabled(boolean enabled);
    }

    /** A continuous-rotation servo (turret 25-4s, gate crank). */
    interface CrServo {
        void setPower(double power);

        void setReversed(boolean reverse);

        void setPwmEnabled(boolean enabled);
    }

    /** An analog input (Axon feedback, goBILDA lasers, S3). From the bulk cache. */
    interface Analog {
        double volts();
    }

    /** A digital input (S2 break-beam). From the bulk cache. */
    interface Digital {
        boolean state();
    }

    /** goBILDA Pinpoint (I2C). {@link #update()} is the one read per loop; the getters return what it read. */
    interface Pinpoint {
        void update();

        /** The device status of the last update (the driver's {@code DeviceStatus}). */
        OdometryInputs.Status status();

        double frequencyHz();

        int encoderX();

        int encoderY();

        double xMm();

        double yMm();

        double headingRad();

        double vxMmPerS();

        double vyMmPerS();

        double omegaRadPerS();

        /** {@code getDeviceVersion()}: one register read. */
        int deviceVersion();

        /** {@code setErrorDetectionType(CRC)}; the driver throws on firmware 1 and 2. */
        void enableCrc();

        void setOffsetsMm(double xOffsetMm, double yOffsetMm);

        /** {@code setEncoderResolution(goBILDA_4_BAR_POD)}. */
        void setFourBarPods();

        /** {@code setEncoderResolution(ticksPerMm, MM)}. */
        void setTicksPerMm(double ticksPerMm);

        void setEncoderDirections(boolean xReversed, boolean yReversed);

        void setYawScalar(double scalar);

        /** {@code getXOffset(MM)}: one register read. */
        double readXOffsetMm();

        /** {@code getYOffset(MM)}: one register read. */
        double readYOffsetMm();

        /** The one position write (LOCALIZATION.md 6.1): it also zeroes the gyro. Only as a request handler. */
        void resetPosAndImu();

        /** Gyro-only zero (LOCALIZATION.md 6.6.1). Only as a request handler. */
        void recalibrateImu();
    }

    /** The Control Hub IMU (BHI260AP) through the SDK {@code IMU} interface. */
    interface Imu {
        /** {@code initialize(parameters)} with the hub orientation from {@code QbConfig.Imu}. */
        boolean initialize();

        /** One read; fills {@code out}: yaw, pitch, roll (rad), yaw rate (rad/s), quaternion w, x, y, z. */
        void read(double[] out);
    }

    /** Limelight 3A. {@link #poll()} takes the latest result the SDK poller thread holds; the getters read it. */
    interface Limelight {
        boolean connected();

        /** Takes the latest result; false when there is none. */
        boolean poll();

        boolean valid();

        double timestamp();

        long hubStampNs();

        long stalenessMs();

        double captureLatencyMs();

        double targetingLatencyMs();

        int pipelineIndex();

        int fiducialCount();

        int fiducialId(int i);

        double txDeg(int i);

        double tyDeg(int i);

        double txNcDeg(int i);

        double tyNcDeg(int i);

        double areaPct(int i);

        /** Corner k (0 to 3), axis 0 = x px, 1 = y px; NaN when the result has fewer corners. */
        double corner(int i, int k, int axis);

        /** {@code getStddevMt1()[k]}; NaN when missing. */
        double stddevMt1(int k);

        int botposeTagCount();

        /** Limelight's own botpose (logging only): 0 = x m, 1 = y m, 2 = yaw rad. */
        double botpose(int k);

        boolean pipelineSwitch(int index);
    }

    /** REV 2m distance sensor (VL53L0X), register level, so no call blocks (ARCHITECTURE.md 5.5). */
    interface Range {
        /** {@code RESULT_INTERRUPT_STATUS & 0x07}: non-zero when a new measurement is ready. One I2C read. */
        int interruptStatus();

        /** The range of the ready measurement in mm, then {@code SYSTEM_INTERRUPT_CLEAR}. One read and one write. */
        int readRangeAndClear();
    }

    /** REV Color Sensor V3 (S1). One read covers the four channels and the distance [VERIFY FL-01 the count]. */
    interface Color {
        /** Reads red, green, blue, alpha, and distance (mm) into {@code out} in that order. */
        void read(double[] out);
    }

    /** One Driver Station gamepad. */
    interface Pad {
        boolean connected();

        float leftX();

        float leftY();

        float rightX();

        float rightY();

        float leftTrigger();

        float rightTrigger();

        /** The button bits of {@link GamepadInputs} ({@code A}, {@code B}, ...) that are down. */
        int buttons();

        void rumble(int ms);

        void led(double r, double g, double b);
    }
}
