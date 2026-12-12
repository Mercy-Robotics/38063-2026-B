package org.firstinspires.ftc.teamcode.queenbee.hardware;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;

/**
 * An Axon MINI MK2 with its analog feedback wire: position out, angle (servo degrees, 0 to 360) back. Either part may be
 * missing; then {@link #feedbackDeg()} is NaN and the logic falls back to timers.
 */
public final class AxonServo {
    private final Servo servo;
    private final AnalogInput feedback;
    private double lastPos = Double.NaN;

    public AxonServo(Servo servo, AnalogInput feedback) {
        this.servo = servo;
        this.feedback = feedback;
    }

    /** Sets the position (0 to 1); skips repeat writes. Never called in TELEOP INIT (R103). */
    public void setPosition(double pos) {
        if (servo == null) {
            return;
        }
        double p = Math.max(0.0, Math.min(1.0, pos));
        if (p != lastPos) {
            servo.setPosition(p);
            lastPos = p;
        }
    }

    /** Feedback angle in servo degrees, NaN if there is no feedback wire. */
    public double feedbackDeg() {
        if (feedback == null) {
            return Double.NaN;
        }
        return feedback.getVoltage() / QueenBeeConstants.Sensors.AXON_VOLTS_FULL * 360.0;
    }

    public boolean present() {
        return servo != null;
    }

    public boolean hasFeedback() {
        return feedback != null;
    }

    /** Linear map from a value to a servo position through two calibration points. */
    public static double map(double value, double v0, double p0, double v1, double p1) {
        if (v1 == v0) {
            return p0;
        }
        return p0 + (value - v0) * (p1 - p0) / (v1 - v0);
    }
}
