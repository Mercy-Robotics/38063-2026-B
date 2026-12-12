package org.firstinspires.ftc.teamcode.queenbee.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.queenbee.config.HardwareNames;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Devices;
import org.firstinspires.ftc.teamcode.queenbee.logic.control.SoftLimits;

/**
 * Indexer hardware: the indexer motor ({@code indexer}: L1, L2, E, pinch C, kicker), the gate servo with the escapement
 * ({@code gate}, clamped to its soft limits), and S2 (IR break-beam receiver, {@code s2Beam}). Ports: {@code HardwareNames.PORTS}.
 * Logic lives in {@code logic.indexer}.
 */
public final class IndexerSubsystem {
    private final DcMotorEx motor;
    private final Servo gate;
    private final DigitalChannel s2;
    private boolean staged;

    public IndexerSubsystem(Devices d) {
        motor = d.get(DcMotorEx.class, HardwareNames.INDEXER);
        gate = d.get(Servo.class, HardwareNames.GATE);
        s2 = d.get(DigitalChannel.class, HardwareNames.S2_BEAM);
        if (motor != null) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setCurrentAlert(QueenBeeConstants.Indexer.OVERCURRENT_A, CurrentUnit.AMPS);
        }
        if (s2 != null) {
            s2.setMode(DigitalChannel.Mode.INPUT);
        }
    }

    public void read() {
        if (s2 != null) {
            boolean raw = s2.getState();
            staged = QueenBeeConstants.Sensors.S2_BROKEN_IS_LOW ? !raw : raw;
        }
    }

    public void setPower(double p) {
        if (motor != null) {
            motor.setPower(p);
        }
    }

    /** Gate open or closed. Not commanded in TELEOP INIT (R103). */
    public void setGate(boolean open) {
        if (gate != null) {
            gate.setPosition(SoftLimits.gatePos(
                    open ? QueenBeeConstants.Indexer.GATE_OPEN_POS : QueenBeeConstants.Indexer.GATE_CLOSED_POS));
        }
    }

    public boolean s2Staged() {
        return staged;
    }

    public boolean s2Present() {
        return s2 != null;
    }

    public double ticks() {
        return motor == null ? 0.0 : motor.getCurrentPosition();
    }

    public boolean overCurrent() {
        return motor != null && motor.isOverCurrent();
    }

    public double currentA() {
        return motor == null ? Double.NaN : motor.getCurrent(CurrentUnit.AMPS);
    }
}
