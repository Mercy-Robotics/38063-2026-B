package org.firstinspires.ftc.teamcode.queenbee.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.queenbee.config.HardwareNames;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Devices;

/** Lift hardware: one 5203 13.7:1 on the front-right post belt ({@code lift}). Logic: {@code logic.lift.LiftLogic}. */
public final class LiftSubsystem {
    private final DcMotorEx motor;

    public LiftSubsystem(Devices d) {
        motor = d.get(DcMotorEx.class, HardwareNames.LIFT);
        if (motor != null) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    public double ticks() {
        return motor == null ? 0.0 : motor.getCurrentPosition();
    }

    public void setPower(double p) {
        if (motor != null) {
            motor.setPower(p);
        }
    }

    public boolean present() {
        return motor != null;
    }
}
