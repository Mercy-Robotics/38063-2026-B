package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/** One AprilTag in one Limelight frame, as reported (tx right-positive, ty up-positive, deg, no crosshair offset). Plain data. */
@PortedFrom("skeleton:logic/vision/TagObservation.java")
public final class TagObservation {
    public final int id;
    public final double txDeg;
    public final double tyDeg;

    public TagObservation(int id, double txDeg, double tyDeg) {
        this.id = id;
        this.txDeg = txDeg;
        this.tyDeg = tyDeg;
    }
}
