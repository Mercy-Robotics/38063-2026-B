package org.firstinspires.ftc.teamcode.queenbee.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.queenbee.config.HardwareNames;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Flower;
import org.firstinspires.ftc.teamcode.queenbee.hardware.AxonServo;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Devices;
import org.firstinspires.ftc.teamcode.queenbee.logic.control.SoftLimits;
import org.firstinspires.ftc.teamcode.queenbee.logic.flower.FlowerTool;

/**
 * FLOWER tool hardware: servo 1 swing Axon ({@code flowerSwing}, feedback {@code flowerSwingFeedback}), servo 2 bolt and post
 * Axon ({@code flowerBolt}, feedback {@code flowerBoltFeedback}), and S3 ({@code s3Laser}). Ports: {@code HardwareNames.PORTS}.
 * Both servos are clamped to their soft limits. Logic: {@code logic.flower.FlowerTool}.
 */
public final class FlowerToolSubsystem {
    private final AxonServo swing;
    private final AxonServo bolt;
    private final AnalogInput s3;
    private boolean commanded;

    public FlowerToolSubsystem(Devices d) {
        swing = new AxonServo(d.get(Servo.class, HardwareNames.FLOWER_SWING),
                d.get(AnalogInput.class, HardwareNames.FLOWER_SWING_FEEDBACK));
        bolt = new AxonServo(d.get(Servo.class, HardwareNames.FLOWER_BOLT),
                d.get(AnalogInput.class, HardwareNames.FLOWER_BOLT_FEEDBACK));
        s3 = d.get(AnalogInput.class, HardwareNames.S3_LASER);
    }

    /**
     * Swing to b (deg), clamped to the soft limits ({@link SoftLimits#flowerSwingDeg}: at most MAX_PRELOAD_DEG past the far stop,
     * up to the stow stop). The first call starts powering the servo (never in TELEOP INIT, R103).
     */
    public void setSwingDeg(double b) {
        commanded = true;
        swing.setPosition(AxonServo.map(SoftLimits.flowerSwingDeg(b), 0.0, Flower.SWING_POS_AT_0, Flower.STOW_DEG,
                Flower.SWING_POS_AT_STOW));
    }

    public void setBolt(FlowerTool.Bolt b) {
        commanded = true;
        switch (b) {
            case IN:
                bolt.setPosition(SoftLimits.boltPos(Flower.BOLT_IN_POS));
                break;
            case OUT:
                bolt.setPosition(SoftLimits.boltPos(Flower.BOLT_OUT_POS));
                break;
            default:
                bolt.setPosition(SoftLimits.boltPos(Flower.POST_UP_POS));
        }
    }

    /** Swing angle b (deg) from feedback, NaN without feedback. */
    public double swingDeg() {
        double fb = swing.feedbackDeg();
        if (Double.isNaN(fb)) {
            return Double.NaN;
        }
        return AxonServo.map(fb, Flower.SWING_FB_AT_0, 0.0, Flower.SWING_FB_AT_STOW, Flower.STOW_DEG);
    }

    public double boltFbDeg() {
        return bolt.feedbackDeg();
    }

    /** S3 distance (mm), NaN if missing. */
    public double s3Mm() {
        if (s3 == null) {
            return Double.NaN;
        }
        return s3.getVoltage() * QueenBeeConstants.Sensors.S3_MM_PER_VOLT + QueenBeeConstants.Sensors.S3_OFFSET_MM;
    }

    public boolean commanded() {
        return commanded;
    }
}
