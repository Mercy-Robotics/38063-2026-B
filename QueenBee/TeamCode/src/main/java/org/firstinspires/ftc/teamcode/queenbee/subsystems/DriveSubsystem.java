package org.firstinspires.ftc.teamcode.queenbee.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.queenbee.config.HardwareNames;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Devices;
import org.firstinspires.ftc.teamcode.queenbee.logic.drive.MecanumMath;
import org.firstinspires.ftc.teamcode.queenbee.logic.drive.OdometryCorrection;
import org.firstinspires.ftc.teamcode.queenbee.logic.geometry.Pose2;

/**
 * Mecanum drive (B's printed parallel-plate base, four 5203 312 rpm) and the goBILDA Pinpoint. Ports: {@code HardwareNames.PORTS}.
 * The pose is in the Pedro field frame (inches, radians); {@link #setPose} anchors Pinpoint to the field at START (robot at
 * rest). In play the Pinpoint is never written: a pose correction ({@link #correct}) only changes the software
 * field-from-odometry transform ({@link OdometryCorrection}), so nothing the Pinpoint integrates during the loop is lost.
 * The front-left motor's encoder port carries the turret Through Bore: this class never resets its encoder.
 */
public final class DriveSubsystem {
    private final DcMotorEx fl;
    private final DcMotorEx bl;
    private final DcMotorEx fr;
    private final DcMotorEx br;
    private final GoBildaPinpointDriver pinpoint;
    private Pose2 raw = new Pose2(0, 0, 0);
    private Pose2 pose = new Pose2(0, 0, 0);
    private final OdometryCorrection correction = new OdometryCorrection();
    private double vxIn;
    private double vyIn;
    private double omega;
    private final double[] lastPowers = new double[4];

    public DriveSubsystem(Devices d) {
        fl = d.get(DcMotorEx.class, HardwareNames.FRONT_LEFT_MOTOR);
        bl = d.get(DcMotorEx.class, HardwareNames.BACK_LEFT_MOTOR);
        fr = d.get(DcMotorEx.class, HardwareNames.FRONT_RIGHT_MOTOR);
        br = d.get(DcMotorEx.class, HardwareNames.BACK_RIGHT_MOTOR);
        pinpoint = d.get(GoBildaPinpointDriver.class, HardwareNames.PINPOINT);
        // Left side reversed so positive power drives forward [VERIFY on the robot].
        setup(fl, DcMotorSimple.Direction.REVERSE);
        setup(bl, DcMotorSimple.Direction.REVERSE);
        setup(fr, DcMotorSimple.Direction.FORWARD);
        setup(br, DcMotorSimple.Direction.FORWARD);
        if (pinpoint != null) {
            pinpoint.setOffsets(QueenBeeConstants.Drive.PINPOINT_X_POD_OFFSET_MM,
                    QueenBeeConstants.Drive.PINPOINT_Y_POD_OFFSET_MM, DistanceUnit.MM);
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.FORWARD);  // [VERIFY]
        }
    }

    private static void setup(DcMotorEx m, DcMotorSimple.Direction dir) {
        if (m == null) {
            return;
        }
        m.setDirection(dir);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // RUN_WITHOUT_ENCODER (never STOP_AND_RESET: the front-left encoder port is the turret Through Bore).
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Reads Pinpoint once per loop. */
    public void read() {
        if (pinpoint == null) {
            return;
        }
        pinpoint.update();
        Pose2D p = pinpoint.getPosition();
        raw = new Pose2(p.getX(DistanceUnit.INCH), p.getY(DistanceUnit.INCH), p.getHeading(AngleUnit.RADIANS));
        pose = correction.toField(raw);
        double[] v = correction.velocityToField(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
        vxIn = v[0];
        vyIn = v[1];
        omega = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
    }

    /**
     * Anchors odometry to a field pose with the robot AT REST (AUTO start, or TeleOp INIT from the AUTO end pose): writes the
     * Pinpoint and clears the software correction. Never call it while the robot moves; use {@link #correct}.
     */
    public void setPose(Pose2 p) {
        correction.clear();
        raw = p;
        pose = p;
        if (pinpoint != null) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, p.x, p.y, AngleUnit.RADIANS, p.heading));
        }
    }

    /**
     * Moves the field pose by a correction (in, rad) without writing the Pinpoint (decisions 14 and 15): the Pinpoint keeps its
     * own integration, and the heading changes only when {@code dHeading} is not 0.
     */
    public void correct(double dx, double dy, double dHeading) {
        correction.correct(raw, dx, dy, dHeading);
        pose = correction.toField(raw);
    }

    /** Robot-frame powers: forward, left, turn counter-clockwise. */
    public void drive(double forward, double left, double turnCcw) {
        double[] w = MecanumMath.wheels(forward, left, turnCcw);
        set(fl, w[0], 0);
        set(bl, w[1], 1);
        set(fr, w[2], 2);
        set(br, w[3], 3);
    }

    public void stop() {
        drive(0, 0, 0);
    }

    private void set(DcMotorEx m, double p, int i) {
        lastPowers[i] = p;
        if (m != null) {
            m.setPower(p);
        }
    }

    public Pose2 pose() {
        return pose;
    }

    public double vxIn() {
        return vxIn;
    }

    public double vyIn() {
        return vyIn;
    }

    public double omega() {
        return omega;
    }

    /** Chassis speed (m/s). */
    public double speedMps() {
        return Math.hypot(vxIn, vyIn) * 0.0254;
    }

    public boolean hasOdometry() {
        return pinpoint != null;
    }

    /** {fl, bl, fr, br} powers last sent. */
    public double[] powers() {
        return lastPowers.clone();
    }

    /** The front-left motor (its encoder port is the turret Through Bore). */
    public DcMotorEx frontLeft() {
        return fl;
    }
}
