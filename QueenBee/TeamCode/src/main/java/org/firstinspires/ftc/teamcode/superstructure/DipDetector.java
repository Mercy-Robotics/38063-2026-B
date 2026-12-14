package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * Flywheel confirmation events (sensors.md "Shot"): speed below (1 - k) x the speed just before the gate opened for 2 or more
 * samples, then recovering. Arm it when the gate opens; it reports each event once, on the loop the dip starts counting.
 * A slow sag that never recovers within the window is not counted twice. Pure Java.
 */
@PortedFrom("skeleton:logic/shooter/DipDetector.java")
public final class DipDetector {
    private double reference = Double.NaN;
    private double fraction;
    private int lowSamples;
    private boolean inDip;
    private boolean eventFlag;

    /** Arms the detector with the pre-gate speed and the dip fraction for the head ball's type. */
    public void arm(double preGateRpm, double dipFraction) {
        reference = preGateRpm;
        fraction = dipFraction;
        lowSamples = 0;
        inDip = false;
    }

    public void disarm() {
        reference = Double.NaN;
        inDip = false;
        lowSamples = 0;
    }

    public boolean armed() {
        return !Double.isNaN(reference);
    }

    /** Feeds one speed sample; returns true once per dip. */
    public boolean update(double rpm) {
        eventFlag = false;
        if (!armed() || reference <= 0) {
            return false;
        }
        double low = reference * (1.0 - fraction);
        double recovered = reference * (1.0 - fraction / 2.0);
        if (!inDip) {
            if (rpm < low) {
                lowSamples++;
                if (lowSamples >= 2) {
                    inDip = true;
                    eventFlag = true;
                }
            } else {
                lowSamples = 0;
            }
        } else if (rpm >= recovered) {
            inDip = false;
            lowSamples = 0;
        }
        return eventFlag;
    }

    public boolean inDip() {
        return inDip;
    }
}
