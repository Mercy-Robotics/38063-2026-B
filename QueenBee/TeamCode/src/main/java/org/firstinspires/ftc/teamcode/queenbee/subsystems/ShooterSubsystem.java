package org.firstinspires.ftc.teamcode.queenbee.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.queenbee.config.HardwareNames;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Hood;
import org.firstinspires.ftc.teamcode.queenbee.hardware.AxonServo;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Devices;
import org.firstinspires.ftc.teamcode.queenbee.logic.control.SoftLimits;

/**
 * Shooter hardware: the one flywheel motor ({@code flywheel}, 5203 1:1; the top roller is belted at 0.900) and the hood Axon
 * ({@code hood}, feedback {@code hoodFeedback}; ports in {@code HardwareNames.PORTS}). Speed estimate and control live in
 * {@code logic.shooter}.
 */
public final class ShooterSubsystem {
    private final DcMotorEx flywheel;
    private final AxonServo hood;
    private double hoodCmdDeg = Hood.STOW_DEG;

    public ShooterSubsystem(Devices d) {
        flywheel = d.get(DcMotorEx.class, HardwareNames.FLYWHEEL);
        hood = new AxonServo(d.get(Servo.class, HardwareNames.HOOD), d.get(AnalogInput.class, HardwareNames.HOOD_FEEDBACK));
        if (flywheel != null) {
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    public double ticks() {
        return flywheel == null ? 0.0 : flywheel.getCurrentPosition();
    }

    public void setPower(double p) {
        if (flywheel != null) {
            flywheel.setPower(p);
        }
    }

    /**
     * Hood angle: shots are clamped inside the stops (45.5 to 79.5 deg); a stow request seats on the 80 deg stop
     * ({@link SoftLimits#hoodCommandDeg}). Not commanded in TELEOP INIT (R103).
     */
    public void setHoodDeg(double deg) {
        hoodCmdDeg = SoftLimits.hoodCommandDeg(deg);
        hood.setPosition(AxonServo.map(hoodCmdDeg, 45.0, Hood.POS_AT_45, 80.0, Hood.POS_AT_80));
    }

    /** Hood angle from its feedback (NaN without feedback). */
    public double hoodDeg() {
        double fb = hood.feedbackDeg();
        if (Double.isNaN(fb)) {
            return Double.NaN;
        }
        return AxonServo.map(fb, Hood.FB_DEG_AT_45, 45.0, Hood.FB_DEG_AT_80, 80.0);
    }

    public double hoodCommandDeg() {
        return hoodCmdDeg;
    }

    /** Paid read: only in the gate window and the purge check. */
    public double currentA() {
        return flywheel == null ? Double.NaN : flywheel.getCurrent(CurrentUnit.AMPS);
    }

    public boolean present() {
        return flywheel != null;
    }
}
