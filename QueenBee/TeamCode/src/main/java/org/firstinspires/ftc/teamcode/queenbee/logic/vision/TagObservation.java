package org.firstinspires.ftc.teamcode.queenbee.logic.vision;

/** One AprilTag in one Limelight frame, as reported (tx right-positive, ty up-positive, deg, no crosshair offset). Plain data. */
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
