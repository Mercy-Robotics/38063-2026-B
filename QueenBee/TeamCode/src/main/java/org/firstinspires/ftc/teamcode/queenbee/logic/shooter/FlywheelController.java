package org.firstinspires.ftc.teamcode.queenbee.logic.shooter;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Shooter;

/**
 * Flywheel power from a target rpm: voltage-compensated feedforward (kS + kV x rpm) plus P on the speed error, so a low
 * battery still reaches the fire window. Also tracks how long the speed has been inside the band. Pure Java.
 */
public final class FlywheelController {
    private double targetRpm;
    private double inBandSinceSec = Double.NaN;
    private double lastBand = Shooter.READY_BAND_POLLEN;

    public void setTarget(double rpm) {
        targetRpm = Math.max(0.0, rpm);
    }

    public double target() {
        return targetRpm;
    }

    /** Power -1 to 1. */
    public double power(double measuredRpm, double batteryVolts) {
        if (targetRpm <= 0.0) {
            return 0.0;
        }
        double volts = (Double.isNaN(batteryVolts) || batteryVolts < 6.0) ? Shooter.NOMINAL_VOLTS : batteryVolts;
        double ff = (Shooter.KS + Shooter.KV * targetRpm) * Shooter.NOMINAL_VOLTS / volts;
        double p = Shooter.KP * (targetRpm - measuredRpm);
        return Math.max(-1.0, Math.min(1.0, ff + p));
    }

    /** Updates the in-band timer for the given band (fraction, for example 0.02). */
    public void track(double measuredRpm, double band, double nowSec) {
        lastBand = band;
        if (inBand(measuredRpm, band)) {
            if (Double.isNaN(inBandSinceSec)) {
                inBandSinceSec = nowSec;
            }
        } else {
            inBandSinceSec = Double.NaN;
        }
    }

    public boolean inBand(double measuredRpm, double band) {
        return targetRpm > 0.0 && Math.abs(measuredRpm - targetRpm) <= band * targetRpm;
    }

    /** Seconds the speed has stayed in the last band (0 if out). */
    public double inBandFor(double nowSec) {
        return Double.isNaN(inBandSinceSec) ? 0.0 : nowSec - inBandSinceSec;
    }

    public double lastBand() {
        return lastBand;
    }
}
