package org.firstinspires.ftc.teamcode.queenbee.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.queenbee.config.HardwareNames;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Wall;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Devices;
import org.firstinspires.ftc.teamcode.queenbee.logic.field.WallRanging;

/**
 * The four wall distance sensors (decision 14; ports in {@code HardwareNames.PORTS}). Left, right, and rear are goBILDA analog
 * lasers: their voltages come with the hub bulk read, so they cost no loop time. The front is a REV 2m on I2C: it is read only
 * when {@link WallRanging#armed} says the front could fix the pose, and at most every {@link Wall#FRONT_I2C_PERIOD_SEC}, so its
 * continuous-mode sample (about 33 ms) is always ready and the SDK never busy-waits (about 3 I2C transactions per read).
 * Logic: {@code logic.field.WallRanging}.
 */
public final class WallSensorSubsystem {
    private final DistanceSensor front;
    private final AnalogInput left;
    private final AnalogInput right;
    private final AnalogInput rear;
    private final double[] mm = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private double lastFrontSec = Double.NEGATIVE_INFINITY;

    public WallSensorSubsystem(Devices d) {
        front = d.get(DistanceSensor.class, HardwareNames.WALL_FRONT);
        left = d.get(AnalogInput.class, HardwareNames.WALL_LEFT);
        right = d.get(AnalogInput.class, HardwareNames.WALL_RIGHT);
        rear = d.get(AnalogInput.class, HardwareNames.WALL_REAR);
    }

    /** Reads the analog faces every loop and the front only when armed (and not read in the last period). */
    public void read(boolean frontArmed, double nowSec) {
        mm[WallRanging.Face.LEFT.ordinal()] = analogMm(left);
        mm[WallRanging.Face.RIGHT.ordinal()] = analogMm(right);
        mm[WallRanging.Face.REAR.ordinal()] = analogMm(rear);
        mm[WallRanging.Face.FRONT.ordinal()] = Double.NaN;
        if (front != null && frontArmed && nowSec - lastFrontSec >= Wall.FRONT_I2C_PERIOD_SEC) {
            lastFrontSec = nowSec;
            try {
                double d = front.getDistance(DistanceUnit.MM);
                mm[WallRanging.Face.FRONT.ordinal()] = d > 0 && d < 2000 ? d : Double.NaN;
            } catch (Throwable ignored) {
                // sensor not answering: no front reading this time
            }
        }
    }

    private static double analogMm(AnalogInput a) {
        if (a == null) {
            return Double.NaN;
        }
        return a.getVoltage() * Wall.MM_PER_VOLT + Wall.OFFSET_MM;
    }

    /** Readings (mm, NaN if none this loop) indexed by {@link WallRanging.Face#ordinal()}. */
    public double[] readingsMm() {
        return mm.clone();
    }

    public double mm(WallRanging.Face f) {
        return mm[f.ordinal()];
    }

    /** Reads the front now regardless of arming (Port Check only). */
    public double frontNowMm() {
        if (front == null) {
            return Double.NaN;
        }
        try {
            return front.getDistance(DistanceUnit.MM);
        } catch (Throwable t) {
            return Double.NaN;
        }
    }
}
