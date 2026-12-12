package org.firstinspires.ftc.teamcode.queenbee.subsystems;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.queenbee.config.HardwareNames;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Visor;
import org.firstinspires.ftc.teamcode.queenbee.hardware.AxonServo;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Devices;
import org.firstinspires.ftc.teamcode.queenbee.logic.control.SoftLimits;
import org.firstinspires.ftc.teamcode.queenbee.logic.intake.VisorHeight;
import org.firstinspires.ftc.teamcode.queenbee.logic.sensing.ColorClassifier;

/**
 * Intake hardware: the roller motor ({@code intake}: roller, mecanum ends, vectoring wheels), the visor Axon ({@code visor},
 * feedback {@code visorFeedback}, clamped to its soft limits), and S1 ({@code s1Color}). Ports: {@code HardwareNames.PORTS}.
 * Logic lives in {@code logic.intake.IntakeLogic}.
 */
public final class IntakeSubsystem {
    private final DcMotorEx roller;
    private final AxonServo visor;
    private final RevColorSensorV3 s1;
    private double s1Mm = Double.NaN;
    private double hue = Double.NaN;
    private double sat = Double.NaN;
    private boolean s1Dead;
    private VisorHeight visorCmd = VisorHeight.CLOSED;
    private double visorCmdSinceSec;
    private double lastNow;

    public IntakeSubsystem(Devices d) {
        roller = d.get(DcMotorEx.class, HardwareNames.INTAKE);
        visor = new AxonServo(d.get(Servo.class, HardwareNames.VISOR), d.get(AnalogInput.class, HardwareNames.VISOR_FEEDBACK));
        s1 = d.get(RevColorSensorV3.class, HardwareNames.S1_COLOR);
        if (roller != null) {
            roller.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            roller.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            roller.setCurrentAlert(QueenBeeConstants.Intake.OVERCURRENT_A, CurrentUnit.AMPS);
        }
        if (s1 != null) {
            s1.setGain(8.0f);  // fixed gain [TUNE]
        }
        s1Dead = s1 == null;
    }

    /** Reads S1 (one paid I2C transaction): proximity, then one color sample. Timed: over 15 ms marks S1 dead. */
    public void readS1(double nowSec) {
        lastNow = nowSec;
        if (s1 == null) {
            return;
        }
        long t0 = System.nanoTime();
        try {
            s1Mm = s1.getDistance(DistanceUnit.MM);
            NormalizedRGBA c = s1.getNormalizedColors();
            double[] hs = ColorClassifier.hueSaturation(c.red, c.green, c.blue);
            hue = hs[0];
            sat = hs[1];
        } catch (Throwable t) {
            s1Dead = true;
        }
        if ((System.nanoTime() - t0) / 1e6 > 15.0) {
            s1Dead = true;  // [TUNE] a slow read: move S1 to its own thread
        }
    }

    public void setRoller(double power) {
        if (roller != null) {
            roller.setPower(power);
        }
    }

    public void setVisor(VisorHeight h, double nowSec) {
        if (h != visorCmd) {
            visorCmd = h;
            visorCmdSinceSec = nowSec;
        }
        switch (h) {
            case OPEN:
                visor.setPosition(SoftLimits.visorPos(Visor.OPEN_POS));
                break;
            case FLOWER:
                visor.setPosition(SoftLimits.visorPos(Visor.FLOWER_POS));
                break;
            default:
                visor.setPosition(SoftLimits.visorPos(Visor.CLOSED_POS));
        }
    }

    /** True when the visor is at this height (Axon feedback; without feedback, a timer since the command). */
    public boolean visorAt(VisorHeight h, double nowSec) {
        double fb = visor.feedbackDeg();
        if (Double.isNaN(fb)) {
            return visorCmd == h && nowSec - visorCmdSinceSec >= Visor.MOVE_SEC;
        }
        double want = h == VisorHeight.OPEN ? Visor.OPEN_DEG : h == VisorHeight.FLOWER ? Visor.FLOWER_DEG : Visor.CLOSED_DEG;
        return Math.abs(fb - want) <= Visor.TOLERANCE_DEG;
    }

    public double rollerCurrentA() {
        return roller == null ? Double.NaN : roller.getCurrent(CurrentUnit.AMPS);
    }

    public boolean overCurrent() {
        return roller != null && roller.isOverCurrent();
    }

    public double s1Mm() {
        return s1Mm;
    }

    public double hue() {
        return hue;
    }

    public double saturation() {
        return sat;
    }

    public boolean s1Dead() {
        return s1Dead;
    }

    public boolean hasVisorFeedback() {
        return visor.hasFeedback();
    }

    public double visorFeedbackDeg() {
        return visor.feedbackDeg();
    }
}
