package org.firstinspires.ftc.teamcode.io.hardware;

import java.util.List;
import java.util.function.BooleanSupplier;

import com.kinetic.Kinetic;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.I2cDeviceSynch;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.TypeConversion;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.math.Quaternions;

/** The live {@link Dev} adapters: one SDK call per method, so they are checked on the robot (FL-01), not in unit tests. */
final class SdkDev {
    private SdkDev() {
    }

    static final class HubImpl implements Dev.Hub {
        private final LynxModule m;
        private LynxModule.BulkData last;

        HubImpl(LynxModule m) {
            this.m = m;
        }

        @Override
        public void setManualBulkCaching() {
            m.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        @Override
        public void clearBulkCache() {
            m.clearBulkCache();
        }

        @Override
        public boolean bulkRead() {
            // getBulkData always issues one bulk read and keeps it as the MANUAL cache the device reads use.
            last = m.getBulkData();
            return last != null && !last.isFake();
        }

        @Override
        public boolean overCurrent(int motorPort) {
            return last != null && last.isMotorOverCurrent(motorPort);
        }

        @Override
        public double inputVolts() {
            return m.getInputVoltage(VoltageUnit.VOLTS);
        }

        @Override
        public boolean notResponding() {
            return m.isNotResponding();
        }
    }

    static final class MotorImpl implements Dev.Motor {
        private final DcMotorEx m;

        MotorImpl(DcMotorEx m) {
            this.m = m;
        }

        @Override
        public void setPower(double power) {
            m.setPower(power);
        }

        @Override
        public int position() {
            return m.getCurrentPosition();
        }

        @Override
        public double velocity() {
            return m.getVelocity();
        }

        @Override
        public boolean reversed() {
            return m.getDirection() == DcMotorSimple.Direction.REVERSE;
        }

        @Override
        public int port() {
            return m.getPortNumber();
        }

        @Override
        public void setReversed(boolean reverse) {
            m.setDirection(reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }

        @Override
        public void setBrake(boolean brake) {
            m.setZeroPowerBehavior(brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        }

        @Override
        public void setRunWithoutEncoder() {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        @Override
        public void setCurrentAlertAmps(double amps) {
            m.setCurrentAlert(amps, CurrentUnit.AMPS);
        }
    }

    static final class ServoImpl implements Dev.Servo {
        private final Servo s;

        ServoImpl(Servo s) {
            this.s = s;
        }

        @Override
        public void setPosition(double position) {
            s.setPosition(position);
        }

        @Override
        public void setReversed(boolean reverse) {
            s.setDirection(reverse ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        }

        @Override
        public void setPwmEnabled(boolean enabled) {
            if (!(s instanceof PwmControl)) {
                return;
            }
            if (enabled) {
                ((PwmControl) s).setPwmEnable();
            } else {
                ((PwmControl) s).setPwmDisable();
            }
        }
    }

    static final class CrServoImpl implements Dev.CrServo {
        private final CRServo s;

        CrServoImpl(CRServo s) {
            this.s = s;
        }

        @Override
        public void setPower(double power) {
            s.setPower(power);
        }

        @Override
        public void setReversed(boolean reverse) {
            s.setDirection(reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
    }

    static final class AnalogImpl implements Dev.Analog {
        private final AnalogInput a;

        AnalogImpl(AnalogInput a) {
            this.a = a;
        }

        @Override
        public double volts() {
            return a.getVoltage();
        }
    }

    static final class DigitalImpl implements Dev.Digital {
        private final DigitalChannel d;

        DigitalImpl(DigitalChannel d) {
            this.d = d;
            d.setMode(DigitalChannel.Mode.INPUT);
        }

        @Override
        public boolean state() {
            return d.getState();
        }
    }

    static final class ImuImpl implements Dev.Imu {
        private final IMU imu;
        private final double[] ypr = new double[3];

        ImuImpl(IMU imu) {
            this.imu = imu;
        }

        @Override
        public boolean initialize() {
            RevHubOrientationOnRobot.LogoFacingDirection logo =
                    RevHubOrientationOnRobot.LogoFacingDirection.valueOf(QbConfig.Imu.LOGO_FACING);
            RevHubOrientationOnRobot.UsbFacingDirection usb =
                    RevHubOrientationOnRobot.UsbFacingDirection.valueOf(QbConfig.Imu.USB_FACING);
            return imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logo, usb)));
        }

        @Override
        public void read(double[] out) {
            // Two hub transactions: the quaternion (yaw, pitch, and roll are computed from it, so all come from one
            // sample), then the angular velocity. Each SDK call returns a new object [MEASURE FL-01: allocation].
            Quaternion q = imu.getRobotOrientationAsQuaternion();
            out[4] = q.w;
            out[5] = q.x;
            out[6] = q.y;
            out[7] = q.z;
            Quaternions.yawPitchRoll(q.w, q.x, q.y, q.z, ypr);
            out[0] = ypr[0];
            out[1] = ypr[1];
            out[2] = ypr[2];
            AngularVelocity w = imu.getRobotAngularVelocity(AngleUnit.RADIANS);
            out[3] = w.zRotationRate;
        }
    }

    static final class LimelightImpl implements Dev.Limelight {
        private final Limelight3A ll;
        private LLResult r;
        private List<LLResultTypes.FiducialResult> tags;

        LimelightImpl(Limelight3A ll) {
            this.ll = ll;
        }

        @Override
        public boolean connected() {
            return ll.isConnected();
        }

        @Override
        public boolean poll() {
            r = ll.getLatestResult();
            tags = r == null ? null : r.getFiducialResults();
            return r != null;
        }

        @Override
        public boolean valid() {
            return r != null && r.isValid();
        }

        @Override
        public double timestamp() {
            return r.getTimestamp();
        }

        @Override
        public long hubStampNs() {
            return r.getControlHubTimeStampNanos();
        }

        @Override
        public long stalenessMs() {
            return r.getStaleness();
        }

        @Override
        public double captureLatencyMs() {
            return r.getCaptureLatency();
        }

        @Override
        public double targetingLatencyMs() {
            return r.getTargetingLatency();
        }

        @Override
        public int pipelineIndex() {
            return r.getPipelineIndex();
        }

        @Override
        public int fiducialCount() {
            return tags == null ? 0 : tags.size();
        }

        @Override
        public int fiducialId(int i) {
            return tags.get(i).getFiducialId();
        }

        @Override
        public double txDeg(int i) {
            return tags.get(i).getTargetXDegrees();
        }

        @Override
        public double tyDeg(int i) {
            return tags.get(i).getTargetYDegrees();
        }

        @Override
        public double txNcDeg(int i) {
            return tags.get(i).getTargetXDegreesNoCrosshair();
        }

        @Override
        public double tyNcDeg(int i) {
            return tags.get(i).getTargetYDegreesNoCrosshair();
        }

        @Override
        public double areaPct(int i) {
            return tags.get(i).getTargetArea();
        }

        @Override
        public double corner(int i, int k, int axis) {
            List<List<Double>> c = tags.get(i).getTargetCorners();
            if (c == null || k >= c.size() || c.get(k) == null || axis >= c.get(k).size()) {
                return Double.NaN;
            }
            Double v = c.get(k).get(axis);
            return v == null ? Double.NaN : v;
        }

        @Override
        public double stddevMt1(int k) {
            double[] s = r.getStddevMt1();
            return s == null || k >= s.length ? Double.NaN : s[k];
        }

        @Override
        public int botposeTagCount() {
            return r.getBotposeTagCount();
        }

        @Override
        public double botpose(int k) {
            Pose3D p = r.getBotpose();
            if (p == null) {
                return Double.NaN;
            }
            switch (k) {
                case 0:
                    return p.getPosition().toUnit(DistanceUnit.METER).x;
                case 1:
                    return p.getPosition().toUnit(DistanceUnit.METER).y;
                default:
                    return p.getOrientation().getYaw(AngleUnit.RADIANS);
            }
        }

        @Override
        public boolean pipelineSwitch(int index) {
            return ll.pipelineSwitch(index);
        }
    }

    /** REV 2m register access (VL53L0X registers 0x13, 0x14 + 10, 0x0B; the driver's own continuous mode is kept). */
    static final class RangeImpl implements Dev.Range {
        private static final int RESULT_INTERRUPT_STATUS = 0x13;
        private static final int RESULT_RANGE_MM = 0x14 + 10;
        private static final int SYSTEM_INTERRUPT_CLEAR = 0x0B;
        private final I2cDeviceSynch client;

        RangeImpl(Rev2mDistanceSensor s) {
            this.client = s.getDeviceClient();
        }

        @Override
        public int interruptStatus() {
            return client.read8(RESULT_INTERRUPT_STATUS) & 0x07;
        }

        @Override
        public int readRangeAndClear() {
            int mm = TypeConversion.byteArrayToShort(client.read(RESULT_RANGE_MM, 2)) & 0xFFFF;
            client.write8(SYSTEM_INTERRUPT_CLEAR, 0x01);
            return mm;
        }
    }

    static final class ColorImpl implements Dev.Color {
        private final ColorSensor c;
        private final DistanceSensor d;
        private final RevColorSensorV3 v3;
        private final Setup setup;
        private int badReads;

        ColorImpl(ColorSensor c) {
            this.c = c;
            this.d = c instanceof DistanceSensor ? (DistanceSensor) c : null;
            this.v3 = c instanceof RevColorSensorV3 ? (RevColorSensorV3) c : null;
            this.setup = v3 == null ? null : new Setup(() -> setFastRates(v3), MonotonicClock.INSTANCE.nowNs());
        }

        @Override
        public boolean fast() {
            return setup == null || setup.done && badReads == 0;
        }

        /** Sets the chip up, and again after each restart until it holds: one setup is about a dozen transactions. */
        static final class Setup {
            private static final long RETRY_NS = 1_000_000_000L;
            private final BooleanSupplier run;
            private long triedNs;
            boolean done;

            Setup(BooleanSupplier run, long nowNs) {
                this.run = run;
                triedNs = nowNs;
                done = run.getAsBoolean();
            }

            void update(boolean restarted, long nowNs) {
                done &= !restarted;
                if (!done && nowNs - triedNs >= RETRY_NS) {
                    triedNs = nowNs;
                    done = run.getAsBoolean();
                }
            }
        }

        /**
         * The SDK starts the chip (APDS-9151) at one proximity and one color measurement per 100 ms; a ball passes S1 in
         * about 25 ms. The shortest the chip allows at the SDK's resolutions: proximity 6.25 ms (11 bit), color 25 ms
         * (16 bit takes 25 ms). A failed write does not throw, so both registers are read back.
         */
        private static boolean setFastRates(RevColorSensorV3 v3) {
            try {
                BroadcomColorSensor.Parameters p = v3.getParameters().clone();
                p.proximityMeasRate = BroadcomColorSensor.PSMeasurementRate.R6_25ms;
                p.lightSensorMeasRate = BroadcomColorSensor.LSMeasurementRate.R25ms;
                boolean set = v3.initialize(p)
                        && v3.read8(BroadcomColorSensor.Register.PS_MEAS_RATE) == 0x19  // 11 bit, 6.25 ms
                        && v3.read8(BroadcomColorSensor.Register.LS_MEAS_RATE) == 0x40; // 16 bit, 25 ms
                v3.read8(BroadcomColorSensor.Register.MAIN_STATUS); // clears the power-on bit, which read() watches
                return set;
            } catch (RuntimeException e) {
                return false;
            }
        }

        /**
         * A V3 takes one I2C transaction: part ID (0x06), status (0x07), proximity (0x08), and the four color channels
         * (0x0A to 0x15) are one run of registers. The SDK's own calls would make one each. A failed read returns zeros
         * without a throw: the ID tells it from an empty lane. The power-on bit says the chip restarted (a cable or a
         * power dip) with its sensors off or at the slow defaults, so it is set up again.
         */
        @Override
        public void read(double[] out) {
            if (v3 != null) {
                byte[] b = v3.read(BroadcomColorSensor.Register.PART_ID, BLOCK);
                badReads = good(b) ? 0 : badReads + 1;
                setup.update(badReads >= LOST_READS || badReads == 0 && (b[1] & 0x20) != 0, MonotonicClock.INSTANCE.nowNs());
                decode(b, out);
                return;
            }
            out[0] = c.red();
            out[1] = c.green();
            out[2] = c.blue();
            out[3] = c.alpha();
            out[4] = d == null ? Double.NaN : d.getDistance(DistanceUnit.MM);
        }

        /** PART_ID up to the last color byte. */
        static final int BLOCK = 16;
        /** This many failed reads in a row are a lost chip, which may come back with its setup gone. */
        private static final int LOST_READS = 3;

        static boolean good(byte[] b) {
            return b[0] == BroadcomColorSensor.BROADCOM_APDS9151_ID;
        }

        /** The block as {@link Dev.Color#read} gives it, colors scaled as SDK 12.0 does. A failed read has no distance. */
        static void decode(byte[] b, double[] out) {
            out[1] = counts(b, 7, 1.0);
            out[2] = counts(b, 10, 1.55);
            out[0] = counts(b, 13, 1.07);
            out[3] = ((int) out[0] + (int) out[1] + (int) out[2]) / 3;
            out[4] = good(b) ? mmOfRaw((b[2] & 0xFF | (b[3] & 0xFF) << 8) & 0x7FF) : Double.NaN;
        }

        private static int counts(byte[] b, int at, double scale) {
            return Math.min(0xFFFF, (int) (scale * (b[at] & 0xFF | (b[at + 1] & 0xFF) << 8)));
        }

        /**
         * The Color V3's own {@code getDistance} (SDK 12.0) in mm: nothing near is its 6 in maximum.
         */
        static double mmOfRaw(int raw) {
            double in = raw <= 26.98 ? 6.0 : Math.min(6.0, Math.pow((raw - 26.98) / 325.961, -0.75934));
            return in * 25.4;
        }
    }

    static final class PadImpl implements Dev.Pad {
        private final Gamepad g;
        /** Kinetic's gamepad number, 1 or 2. */
        private final int number;

        PadImpl(Gamepad g, int number) {
            this.g = g;
            this.number = number;
        }

        @Override
        public boolean connected() {
            // The id is only about the Driver Station's gamepad; Kinetic's answer is always false in competition mode.
            return g.getGamepadId() != Gamepad.ID_UNASSOCIATED || Kinetic.laptopGamepadActive(number);
        }

        @Override
        public float leftX() {
            return g.left_stick_x;
        }

        @Override
        public float leftY() {
            return g.left_stick_y;
        }

        @Override
        public float rightX() {
            return g.right_stick_x;
        }

        @Override
        public float rightY() {
            return g.right_stick_y;
        }

        @Override
        public float leftTrigger() {
            return g.left_trigger;
        }

        @Override
        public float rightTrigger() {
            return g.right_trigger;
        }

        @Override
        public int buttons() {
            int b = 0;
            b |= g.a ? GamepadInputs.A : 0;
            b |= g.b ? GamepadInputs.B : 0;
            b |= g.x ? GamepadInputs.X : 0;
            b |= g.y ? GamepadInputs.Y : 0;
            b |= g.left_bumper ? GamepadInputs.LEFT_BUMPER : 0;
            b |= g.right_bumper ? GamepadInputs.RIGHT_BUMPER : 0;
            b |= g.dpad_up ? GamepadInputs.DPAD_UP : 0;
            b |= g.dpad_down ? GamepadInputs.DPAD_DOWN : 0;
            b |= g.dpad_left ? GamepadInputs.DPAD_LEFT : 0;
            b |= g.dpad_right ? GamepadInputs.DPAD_RIGHT : 0;
            b |= g.back ? GamepadInputs.BACK : 0;
            b |= g.start ? GamepadInputs.START : 0;
            b |= g.guide ? GamepadInputs.GUIDE : 0;
            b |= g.left_stick_button ? GamepadInputs.LEFT_STICK_BUTTON : 0;
            b |= g.right_stick_button ? GamepadInputs.RIGHT_STICK_BUTTON : 0;
            b |= g.touchpad ? GamepadInputs.TOUCHPAD : 0;
            return b;
        }

        @Override
        public void rumble(int ms) {
            g.rumble(ms);
        }

        @Override
        public void led(double r, double gr, double b) {
            g.setLedColor(r, gr, b, Gamepad.LED_DURATION_CONTINUOUS);
        }
    }
}
