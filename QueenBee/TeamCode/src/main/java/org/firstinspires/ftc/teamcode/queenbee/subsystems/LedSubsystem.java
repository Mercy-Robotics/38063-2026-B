package org.firstinspires.ftc.teamcode.queenbee.subsystems;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.queenbee.config.HardwareNames;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Devices;

/** The goBILDA RGB indicator ({@code led}). Pattern: {@code logic.control.LedPattern}. */
public final class LedSubsystem {
    private final Servo led;
    private double last = -1;

    public LedSubsystem(Devices d) {
        led = d.get(Servo.class, HardwareNames.LED);
    }

    public void set(double position) {
        if (led != null && position != last) {
            led.setPosition(position);
            last = position;
        }
    }
}
