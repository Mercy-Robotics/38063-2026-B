package org.firstinspires.ftc.teamcode.io.hardware;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.config.generated.Ports;
import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;

/** Plain fakes for the {@link Dev} adapters, so the hardware IOs run with no SDK device behind them. */
final class Fakes {
    private Fakes() {
    }

    /** A settable clock that counts reads; {@code stepNs} advances it on every read. */
    static final class FakeClock implements Clock {
        long nowNs;
        long stepNs;

        @Override
        public long nowNs() {
            long v = nowNs;
            nowNs += stepNs;
            return v;
        }
    }

    static final class Hub implements Dev.Hub {
        boolean manual;
        int clears;
        int bulkReads;
        boolean ok = true;
        boolean throwOnRead;
        Runnable onRead = () -> { };
        double volts = 12.5;
        final Set<Integer> overCurrent = new HashSet<>();

        @Override
        public void setManualBulkCaching() {
            manual = true;
        }

        @Override
        public void clearBulkCache() {
            clears++;
        }

        @Override
        public boolean bulkRead() {
            bulkReads++;
            onRead.run();
            if (throwOnRead) {
                throw new RuntimeException("hub gone");
            }
            return ok;
        }

        @Override
        public boolean overCurrent(int motorPort) {
            return overCurrent.contains(motorPort);
        }

        @Override
        public double inputVolts() {
            return volts;
        }

        @Override
        public boolean notResponding() {
            return false;
        }
    }

    static final class Motor implements Dev.Motor {
        final List<Double> powers = new ArrayList<>();
        int position;
        double velocity;
        boolean reversed;
        int port;
        boolean throwOnWrite;
        boolean throwOnRead;
        Runnable onWrite = () -> { };
        Boolean brake;
        int runWithoutEncoder;
        double alertA = Double.NaN;
        /** Set: repeats are dropped as in the SDK's {@code LastKnown}, an equal value for 500 ms. */
        FakeClock sdkFilter;
        private Double known;
        private long knownNs;

        @Override
        public void setPower(double power) {
            if (throwOnWrite) {
                throw new RuntimeException("write failed");
            }
            if (sdkFilter != null) {
                Double v = power;
                if (v.equals(known) && sdkFilter.nowNs - knownNs <= 500_000_000L) {
                    return;
                }
                known = v;
                knownNs = sdkFilter.nowNs;
            }
            powers.add(power);
            onWrite.run();
        }

        /** The SDK negates the count of a REVERSE motor ({@code DcMotorImpl}). */
        @Override
        public int position() {
            if (throwOnRead) {
                throw new RuntimeException("read failed");
            }
            return reversed ? -position : position;
        }

        @Override
        public double velocity() {
            return reversed ? -velocity : velocity;
        }

        @Override
        public boolean reversed() {
            return reversed;
        }

        @Override
        public int port() {
            return port;
        }

        @Override
        public void setReversed(boolean reverse) {
            reversed = reverse;
        }

        @Override
        public void setBrake(boolean b) {
            brake = b;
        }

        @Override
        public void setRunWithoutEncoder() {
            runWithoutEncoder++;
        }

        @Override
        public void setCurrentAlertAmps(double amps) {
            alertA = amps;
        }
    }

    static final class Servo implements Dev.Servo {
        boolean throwOnWrite;
        final List<Double> positions = new ArrayList<>();
        final List<Boolean> pwm = new ArrayList<>();
        boolean reversed;

        @Override
        public void setPosition(double position) {
            if (throwOnWrite) {
                throw new RuntimeException("write failed");
            }
            positions.add(position);
        }

        @Override
        public void setReversed(boolean reverse) {
            reversed = reverse;
        }

        @Override
        public void setPwmEnabled(boolean enabled) {
            pwm.add(enabled);
        }
    }

    static final class CrServo implements Dev.CrServo {
        boolean throwOnWrite;
        final List<Double> powers = new ArrayList<>();

        @Override
        public void setPower(double power) {
            if (throwOnWrite) {
                throw new RuntimeException("write failed");
            }
            powers.add(power);
        }

        @Override
        public void setReversed(boolean reverse) {
        }
    }

    static final class Analog implements Dev.Analog {
        double volts;

        @Override
        public double volts() {
            return volts;
        }
    }

    static final class Digital implements Dev.Digital {
        boolean state = true;

        @Override
        public boolean state() {
            return state;
        }
    }

    static final class Pinpoint implements Dev.Pinpoint {
        int updates;
        int version = 3;
        int versionReads;
        boolean throwOnUpdate;
        boolean throwOnVersion;
        boolean throwOnZero;
        OdometryInputs.Status status = OdometryInputs.Status.READY;
        double x;
        double y;
        double h;
        int ex;
        int ey;
        int crc;
        int resets;
        int recalibrations;
        final List<String> writes = new ArrayList<>();
        double xOff;
        double yOff;

        @Override
        public void update() {
            updates++;
            if (throwOnUpdate) {
                throw new RuntimeException("i2c failed");
            }
        }

        @Override
        public OdometryInputs.Status status() {
            return status;
        }

        @Override
        public double frequencyHz() {
            return 1500;
        }

        @Override
        public int encoderX() {
            return ex;
        }

        @Override
        public int encoderY() {
            return ey;
        }

        @Override
        public double xMm() {
            return x;
        }

        @Override
        public double yMm() {
            return y;
        }

        @Override
        public double headingRad() {
            return h;
        }

        @Override
        public double vxMmPerS() {
            return 0;
        }

        @Override
        public double vyMmPerS() {
            return 0;
        }

        @Override
        public double omegaRadPerS() {
            return 0;
        }

        @Override
        public int deviceVersion() {
            versionReads++;
            if (throwOnVersion) {
                throw new RuntimeException("i2c failed");
            }
            return version;
        }

        @Override
        public void enableCrc() {
            if (version < 3) {
                throw new IllegalStateException("CRC needs firmware 3");
            }
            crc++;
            writes.add("crc");
        }

        @Override
        public void setOffsetsMm(double xOffsetMm, double yOffsetMm) {
            xOff = xOffsetMm;
            yOff = yOffsetMm;
            writes.add("offsets");
        }

        @Override
        public void setFourBarPods() {
            writes.add("fourBar");
        }

        @Override
        public void setTicksPerMm(double ticksPerMm) {
            writes.add("ticksPerMm");
        }

        @Override
        public void setEncoderDirections(boolean xReversed, boolean yReversed) {
            writes.add("directions");
        }

        @Override
        public void setYawScalar(double scalar) {
            writes.add("yawScalar");
        }

        @Override
        public double readXOffsetMm() {
            return xOff;
        }

        @Override
        public double readYOffsetMm() {
            return yOff;
        }

        @Override
        public void resetPosAndImu() {
            zeroing();
            resets++;
            writes.add("reset");
        }

        @Override
        public void recalibrateImu() {
            zeroing();
            recalibrations++;
            writes.add("recalibrate");
        }

        private void zeroing() {
            if (throwOnZero) {
                throw new RuntimeException("i2c failed");
            }
        }
    }

    static final class Imu implements Dev.Imu {
        int inits;
        int reads;

        @Override
        public boolean initialize() {
            inits++;
            return true;
        }

        @Override
        public void read(double[] out) {
            reads++;
            out[0] = 0.1;
            out[4] = 1.0;
        }
    }

    static final class Limelight implements Dev.Limelight {
        boolean connected = true;
        double timestamp = 1.0;
        int tags = 1;
        int switches;
        boolean switchAnswer = true;

        @Override
        public boolean connected() {
            return connected;
        }

        @Override
        public boolean poll() {
            return true;
        }

        @Override
        public boolean valid() {
            return true;
        }

        @Override
        public double timestamp() {
            return timestamp;
        }

        @Override
        public long hubStampNs() {
            return 0;
        }

        @Override
        public long stalenessMs() {
            return 5;
        }

        @Override
        public double captureLatencyMs() {
            return 10;
        }

        @Override
        public double targetingLatencyMs() {
            return 5;
        }

        @Override
        public int pipelineIndex() {
            return 0;
        }

        @Override
        public int fiducialCount() {
            return tags;
        }

        @Override
        public int fiducialId(int i) {
            return 20 + i;
        }

        @Override
        public double txDeg(int i) {
            return 1;
        }

        @Override
        public double tyDeg(int i) {
            return 2;
        }

        @Override
        public double txNcDeg(int i) {
            return 1;
        }

        @Override
        public double tyNcDeg(int i) {
            return 2;
        }

        @Override
        public double areaPct(int i) {
            return 0.5;
        }

        @Override
        public double corner(int i, int k, int axis) {
            return k + axis;
        }

        @Override
        public double stddevMt1(int k) {
            return 0.1;
        }

        @Override
        public int botposeTagCount() {
            return tags;
        }

        @Override
        public double botpose(int k) {
            return k;
        }

        @Override
        public boolean pipelineSwitch(int index) {
            switches++;
            return switchAnswer;
        }
    }

    static final class Range implements Dev.Range {
        int polls;
        int rangeReads;
        int status;
        int mm = 300;
        boolean fail;

        @Override
        public int interruptStatus() {
            polls++;
            if (fail) {
                throw new RuntimeException("i2c failed");
            }
            return status;
        }

        @Override
        public int readRangeAndClear() {
            rangeReads++;
            status = 0;
            return mm;
        }
    }

    static final class Color implements Dev.Color {
        int reads;
        boolean fast = true;

        @Override
        public boolean fast() {
            return fast;
        }

        @Override
        public void read(double[] out) {
            reads++;
            out[0] = 10;
            out[1] = 20;
            out[2] = 30;
            out[3] = 40;
            out[4] = 25;
        }
    }

    static final class Pad implements Dev.Pad {
        boolean connected = true;
        int buttons;
        final List<Integer> rumbles = new ArrayList<>();
        int leds;

        @Override
        public boolean connected() {
            return connected;
        }

        @Override
        public float leftX() {
            return 0.25f;
        }

        @Override
        public float leftY() {
            return 0;
        }

        @Override
        public float rightX() {
            return 0;
        }

        @Override
        public float rightY() {
            return 0;
        }

        @Override
        public float leftTrigger() {
            return 0;
        }

        @Override
        public float rightTrigger() {
            return 0;
        }

        @Override
        public int buttons() {
            return buttons;
        }

        @Override
        public void rumble(int ms) {
            rumbles.add(ms);
        }

        @Override
        public void led(double r, double g, double b) {
            leds++;
        }
    }

    /**
     * A full robot of fakes, by generated {@link Ports} name. {@link #missing} names a device to leave out (lookups
     * return null), {@code "CH"} and {@code "EH"} the hubs.
     */
    static final class Source implements DeviceSource {
        /** Null: no pipeline is built. */
        WebcamName webcamName;
        final Set<String> missing = new HashSet<>();
        final Hub ch = new Hub();
        final Hub eh = new Hub();
        final Map<String, Motor> motors = new HashMap<>();
        final Map<String, Servo> servos = new HashMap<>();
        final Map<String, CrServo> crServos = new HashMap<>();
        final Map<String, Analog> analogs = new HashMap<>();
        final Digital s2 = new Digital();
        final Pinpoint pinpoint = new Pinpoint();
        final Imu imu = new Imu();
        final Limelight limelight = new Limelight();
        final Range range = new Range();
        final Color color = new Color();
        final Pad pad1 = new Pad();
        final Pad pad2 = new Pad();
        final List<String> lookups = new ArrayList<>();

        Source() {
            for (String m : new String[] {Ports.FRONT_LEFT, Ports.BACK_LEFT, Ports.FRONT_RIGHT, Ports.BACK_RIGHT,
                    Ports.FLYWHEEL, Ports.LIFT, Ports.INTAKE, Ports.INDEXER}) {
                Motor motor = new Motor();
                int i = HardwareParts.index(m, Ports.Kind.MOTOR);
                motor.port = i < 0 ? 0 : Ports.port(i);
                motors.put(m, motor);
            }
            for (String s : new String[] {Ports.HOOD, Ports.ESCAPEMENT, Ports.LED, Ports.SHOVEL}) {
                servos.put(s, new Servo());
            }
            for (String s : new String[] {Ports.TURRET_A, Ports.TURRET_B, Ports.GATE}) {
                crServos.put(s, new CrServo());
            }
            for (String a : new String[] {Ports.S3_LASER, Ports.HOOD_FEEDBACK, Ports.WALL_LEFT,
                    Ports.SHOVEL_FEEDBACK, Ports.WALL_RIGHT, Ports.WALL_REAR}) {
                analogs.put(a, new Analog());
            }
        }

        private <T> T get(String name, T dev) {
            lookups.add(name);
            return missing.contains(name) ? null : dev;
        }

        @Override
        public Dev.Hub hub(boolean isCh) {
            return isCh ? get("CH", ch) : get("EH", eh);
        }

        @Override
        public Dev.Motor motor(String name) {
            return get(name, motors.get(name));
        }

        @Override
        public Dev.Servo servo(String name) {
            return get(name, servos.get(name));
        }

        @Override
        public Dev.CrServo crServo(String name) {
            return get(name, crServos.get(name));
        }

        @Override
        public Dev.Analog analog(String name) {
            return get(name, analogs.get(name));
        }

        @Override
        public Dev.Digital digital(String name) {
            return get(name, Ports.S2_BEAM.equals(name) ? s2 : null);
        }

        @Override
        public Dev.Pinpoint pinpoint(String name) {
            return get(name, Ports.PINPOINT.equals(name) ? pinpoint : null);
        }

        @Override
        public Dev.Imu imu(String name) {
            return get(name, Ports.IMU.equals(name) ? imu : null);
        }

        @Override
        public Dev.Limelight limelight(String name) {
            return get(name, Ports.LIMELIGHT.equals(name) ? limelight : null);
        }

        @Override
        public Dev.Range range(String name) {
            return get(name, Ports.WALL_FRONT.equals(name) ? range : null);
        }

        @Override
        public Dev.Color color(String name) {
            return get(name, Ports.S1_COLOR.equals(name) ? color : null);
        }

        @Override
        public boolean webcam(String name) {
            return get(name, Boolean.TRUE) != null;
        }

        @Override
        public WebcamName webcamName(String name) {
            return webcamName;
        }

        @Override
        public Dev.Pad pad(int index) {
            return index == 0 ? get("pad1", pad1) : get("pad2", pad2);
        }
    }
}
