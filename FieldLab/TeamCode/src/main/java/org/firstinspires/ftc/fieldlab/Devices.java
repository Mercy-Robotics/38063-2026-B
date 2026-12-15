package org.firstinspires.ftc.fieldlab;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Every device of {@code robot-config/FieldLab.xml}, looked up optionally (a missing device is null and never throws),
 * plus the hubs in MANUAL bulk caching and their firmware strings (M2-PLAN.md 4.2).
 * <p>
 * <b>What FieldLab may command.</b> Only the four drive motors (on blocks, or on the floor where a card says so), the
 * spare ports ({@link #motorEhSpare}, {@link #servoSpare}, {@link #crServoSpare}; nothing attached, G15), and the
 * Pinpoint's own settings. The StarterBot's mechanisms (intake, flywheel, feeder, corner servos, gate) are looked up
 * for FL-00's presence list only and never written (ARCHITECTURE.md 17). {@link #zeroAll()} zeroes what FieldLab
 * commands.
 * <p>
 * The drive motors keep the SDK's default FORWARD direction: turning in place is then the same raw power on all four
 * (the two sides are mounted mirrored) [VERIFY on the StarterBot; FL-09 part d checks the turn sign with the IMU first].
 */
public final class Devices {
    // The StarterBot's names (its public README) and FieldLab's spare and bracket names (FieldLab.xml).
    public static final String FRONT_LEFT = "frontLeft";
    public static final String FRONT_RIGHT = "frontRight";
    public static final String BACK_LEFT = "backLeft";
    public static final String BACK_RIGHT = "backRight";
    public static final String SERVO_LEFT = "servoLeft";
    public static final String SERVO_RIGHT = "servoRight";
    public static final String GATE = "gate";
    public static final String PINPOINT = "pinpoint";
    public static final String IMU_NAME = "imu";
    public static final String INTAKE = "intakeMotor";
    public static final String FLYWHEEL = "flywheel";
    public static final String FEEDER = "feeder";
    public static final String LIMELIGHT = "limelight";
    public static final String MOTOR_EH_SPARE = "flMotorEhSpare";
    public static final String SERVO_SPARE = "flServoSpare";
    public static final String CR_SERVO_SPARE = "flCrServoSpare";
    public static final String REV2M = "flRev2m";
    public static final String COLOR = "flColor";

    /** The hub's logo and USB directions for the IMU [VERIFY on the StarterBot; only the yaw axis matters here]. */
    public static final RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static final RevHubOrientationOnRobot.UsbFacingDirection IMU_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    public final List<LynxModule> hubs;
    /** The Control Hub (the parent module), or null. */
    public final LynxModule ch;
    /** The Expansion Hub, or null. */
    public final LynxModule eh;

    public final DcMotorEx frontLeft;
    public final DcMotorEx frontRight;
    public final DcMotorEx backLeft;
    public final DcMotorEx backRight;
    public final DcMotorEx motorEhSpare;
    public final Servo servoSpare;
    public final CRServo crServoSpare;
    public final GoBildaPinpointDriver pinpoint;
    public final IMU imu;
    public final Rev2mDistanceSensor rev2m;
    public final RevColorSensorV3 color;
    public final Limelight3A limelight;

    // Looked up for FL-00's presence list only: never written.
    private final Object intake;
    private final Object flywheel;
    private final Object feeder;
    private final Object servoLeft;
    private final Object servoRight;
    private final Object gate;

    private boolean imuOk;

    private Devices(HardwareMap map) {
        List<LynxModule> all = new ArrayList<>();
        LynxModule c = null;
        LynxModule e = null;
        try {
            all.addAll(map.getAll(LynxModule.class));
        } catch (Throwable t) {
            // No hubs (a laptop unit test): every lookup below is null.
        }
        for (LynxModule m : all) {
            if (m.isParent()) {
                c = c == null ? m : c;
            } else {
                e = e == null ? m : e;
            }
        }
        hubs = all;
        ch = c;
        eh = e;
        frontLeft = get(map, DcMotorEx.class, FRONT_LEFT);
        frontRight = get(map, DcMotorEx.class, FRONT_RIGHT);
        backLeft = get(map, DcMotorEx.class, BACK_LEFT);
        backRight = get(map, DcMotorEx.class, BACK_RIGHT);
        motorEhSpare = get(map, DcMotorEx.class, MOTOR_EH_SPARE);
        servoSpare = get(map, Servo.class, SERVO_SPARE);
        crServoSpare = get(map, CRServo.class, CR_SERVO_SPARE);
        pinpoint = get(map, GoBildaPinpointDriver.class, PINPOINT);
        imu = get(map, IMU.class, IMU_NAME);
        rev2m = get(map, Rev2mDistanceSensor.class, REV2M);
        color = get(map, RevColorSensorV3.class, COLOR);
        limelight = get(map, Limelight3A.class, LIMELIGHT);
        intake = get(map, DcMotorEx.class, INTAKE);
        flywheel = get(map, DcMotorEx.class, FLYWHEEL);
        feeder = get(map, CRServo.class, FEEDER);
        servoLeft = get(map, CRServo.class, SERVO_LEFT);
        servoRight = get(map, CRServo.class, SERVO_RIGHT);
        gate = get(map, Servo.class, GATE);
    }

    /** Looks every device up and sets both hubs to MANUAL bulk caching. Never throws. */
    public static Devices open(HardwareMap map) {
        Devices d = new Devices(map);
        d.manualBulk();
        d.driveSetup();
        return d;
    }

    private static <T> T get(HardwareMap map, Class<T> type, String name) {
        try {
            return map == null ? null : map.tryGet(type, name);
        } catch (Throwable t) {
            return null;
        }
    }

    /** MANUAL bulk caching on every hub (the caller clears the cache once per loop). */
    public void manualBulk() {
        for (LynxModule m : hubs) {
            try {
                m.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            } catch (Throwable t) {
                // A hub that does not answer: FL-00 shows it.
            }
        }
    }

    /** Clears both hubs' bulk caches (once per loop in MANUAL mode). */
    public void clearBulk() {
        for (LynxModule m : hubs) {
            try {
                m.clearBulkCache();
            } catch (Throwable t) {
                // Reported by the card that times it.
            }
        }
    }

    private void driveSetup() {
        for (DcMotorEx m : drive()) {
            if (m == null) {
                continue;
            }
            try {
                m.setDirection(DcMotorSimple.Direction.FORWARD);
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            } catch (Throwable t) {
                // FL-00 lists the motor; the card refuses to move without all four.
            }
        }
    }

    /** The four drive motors (entries may be null). */
    public DcMotorEx[] drive() {
        return new DcMotorEx[] {frontLeft, frontRight, backLeft, backRight};
    }

    /** True when all four drive motors are present. */
    public boolean driveReady() {
        return frontLeft != null && frontRight != null && backLeft != null && backRight != null;
    }

    /** The same raw power on all four drive motors (a turn in place, see the class note); the guard clamps first. */
    public void turnRaw(double power) {
        setPower(frontLeft, power);
        setPower(frontRight, power);
        setPower(backLeft, power);
        setPower(backRight, power);
    }

    /** Zero power on everything FieldLab commands. Never throws. */
    public void zeroAll() {
        turnRaw(0.0);
        setPower(motorEhSpare, 0.0);
        if (crServoSpare != null) {
            try {
                crServoSpare.setPower(0.0);
            } catch (Throwable t) {
                // Nothing attached; a failed write is harmless.
            }
        }
    }

    private static void setPower(DcMotorEx m, double p) {
        if (m != null) {
            try {
                m.setPower(p);
            } catch (Throwable t) {
                // A hub that stopped answering: the card shows the hub state.
            }
        }
    }

    /** "CH 1.8.2, EH 1.8.2" style firmware line ("?" for a hub that does not say). */
    public String firmwareLine() {
        return "CH " + firmware(ch) + ", EH " + firmware(eh);
    }

    /** One hub's firmware string, "absent", or "?". */
    public static String firmware(LynxModule m) {
        if (m == null) {
            return "absent";
        }
        try {
            String s = m.getNullableFirmwareVersionString();
            return s == null ? "?" : s;
        } catch (Throwable t) {
            return "?";
        }
    }

    /** Initializes the hub IMU (orientation {@link #IMU_LOGO}, {@link #IMU_USB}); false when absent or refused. */
    public boolean initImu() {
        imuOk = false;
        if (imu != null) {
            try {
                imuOk = imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(IMU_LOGO, IMU_USB)));
            } catch (Throwable t) {
                imuOk = false;
            }
        }
        return imuOk;
    }

    public boolean imuOk() {
        return imuOk;
    }

    /** The IMU yaw in radians, or NaN when absent or the read fails. */
    public double imuYawRad() {
        if (imu == null) {
            return Double.NaN;
        }
        try {
            YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
            return a == null ? Double.NaN : a.getYaw(AngleUnit.RADIANS);
        } catch (Throwable t) {
            return Double.NaN;
        }
    }

    /** The IMU yaw rate in deg/s (counterclockwise positive), or NaN. */
    public double imuYawRateDps() {
        if (imu == null) {
            return Double.NaN;
        }
        try {
            return imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;
        } catch (Throwable t) {
            return Double.NaN;
        }
    }

    /** "IMU: OK (yaw 12.3 deg)", "IMU: not initialized", or "IMU: absent". */
    public String imuLine() {
        if (imu == null) {
            return "IMU: absent (add imu on CH I2C bus 0)";
        }
        if (!imuOk) {
            return "IMU: NOT OK (initialize refused)";
        }
        double y = imuYawRad();
        return Double.isNaN(y) ? "IMU: NOT OK (read failed)"
                : String.format(Locale.US, "IMU: OK (yaw %.1f deg)", Math.toDegrees(y));
    }

    /** The Pinpoint's firmware (device version), or -1 when absent or the read fails. */
    public int pinpointFirmware() {
        if (pinpoint == null) {
            return -1;
        }
        try {
            return pinpoint.getDeviceVersion();
        } catch (Throwable t) {
            return -1;
        }
    }

    /**
     * One Pinpoint read for an INIT screen: update, then its status, firmware, and the pose through the read guard.
     * "Pinpoint: READY, firmware 3, pose ok" or "Pinpoint: absent".
     */
    public String pinpointLine(PinpointReadGuard guard) {
        if (pinpoint == null) {
            return "Pinpoint: absent (add pinpoint on CH I2C bus 3)";
        }
        try {
            pinpoint.update();
            GoBildaPinpointDriver.DeviceStatus s = pinpoint.getDeviceStatus();
            double x = pinpoint.getPosX(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);
            double y = pinpoint.getPosY(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);
            double h = pinpoint.getHeading(AngleUnit.RADIANS);
            boolean ok = guard == null || guard.accept(x, y, h, s == GoBildaPinpointDriver.DeviceStatus.READY);
            return "Pinpoint: " + s + ", firmware " + pinpointFirmware() + ", read "
                    + (ok ? "ok" : "REJECTED (" + guard.last() + ")");
        } catch (Throwable t) {
            return "Pinpoint: read failed (" + t.getClass().getSimpleName() + ")";
        }
    }

    /** FL-00's device rows: {device, type, present, detail}. */
    public List<String[]> presence() {
        List<String[]> rows = new ArrayList<>();
        rows.add(row("controlHub", "LynxModule", ch, ch == null ? "" : "firmware " + firmware(ch)));
        rows.add(row("expansionHub", "LynxModule", eh, eh == null ? "" : "firmware " + firmware(eh)));
        rows.add(row(FRONT_LEFT, "motor", frontLeft, "CH motor 0"));
        rows.add(row(FRONT_RIGHT, "motor", frontRight, "CH motor 1"));
        rows.add(row(BACK_LEFT, "motor", backLeft, "CH motor 2"));
        rows.add(row(BACK_RIGHT, "motor", backRight, "CH motor 3"));
        rows.add(row(SERVO_LEFT, "crServo", servoLeft, "CH servo 0 (never written)"));
        rows.add(row(SERVO_RIGHT, "crServo", servoRight, "CH servo 1 (never written)"));
        rows.add(row(SERVO_SPARE, "servo", servoSpare, "CH servo 2 spare"));
        rows.add(row(CR_SERVO_SPARE, "crServo", crServoSpare, "CH servo 3 spare"));
        rows.add(row(GATE, "servo", gate, "CH servo 4 (never written)"));
        rows.add(row(IMU_NAME, "imu", imu, "CH I2C 0"));
        rows.add(row(COLOR, "colorV3", color, "CH I2C 1 bracket (optional)"));
        rows.add(row(REV2M, "rev2m", rev2m, "CH I2C 2 bracket (optional)"));
        rows.add(row(PINPOINT, "pinpoint", pinpoint, "CH I2C 3"));
        rows.add(row(INTAKE, "motor", intake, "EH motor 0 (never written)"));
        rows.add(row(FLYWHEEL, "motor", flywheel, "EH motor 1 (never written)"));
        rows.add(row(MOTOR_EH_SPARE, "motor", motorEhSpare, "EH motor 2 spare"));
        rows.add(row(FEEDER, "crServo", feeder, "EH servo 0 (never written)"));
        rows.add(row(LIMELIGHT, "limelight", limelight, "Ethernet (CH USB 3)"));
        return rows;
    }

    private static String[] row(String name, String type, Object dev, String detail) {
        return new String[] {name, type, dev == null ? "false" : "true", dev == null ? "" : detail};
    }
}
