package org.firstinspires.ftc.teamcode.subsystems;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.io.IntakeInputs;
import org.firstinspires.ftc.teamcode.io.IntakeOutputs;

/**
 * The intake roller and the left corner-pocket laser S3. A missing S3 reading leaves the pocket UNKNOWN, which blocks
 * SEAT and DRAIN.
 */
public final class Intake {
    public enum Pocket { UNKNOWN, EMPTY, HELD }

    /** S3 reads inside this band (V) with a ball in the pocket. MEASURE */
    public double s3BallLowV = 0.2;
    public double s3BallHighV = 1.2;
    /** The roller's free speed at full power (counts/s). VERIFY */
    public double freeCountsPerS = 1150.0 / 60.0 * 145.1;

    private final KineticMechanismControl ctl;
    private Pocket pocket = Pocket.UNKNOWN;

    public static Intake create(KineticPort port) {
        return new Intake(port.mechanismControl("Intake", KineticMechanismControl.Type.ROLLER));
    }

    public Intake(KineticMechanismControl ctl) {
        this.ctl = ctl != null ? ctl : new KineticMechanismControl("Intake", KineticMechanismControl.Type.ROLLER);
        this.ctl.units("ticks").maxPower(1.0);
    }

    public void read(IntakeInputs in) {
        double v = in.s3V;
        if (!in.connected || Double.isNaN(v) || Double.isInfinite(v)) {
            pocket = Pocket.UNKNOWN;
        } else {
            pocket = v >= s3BallLowV && v <= s3BallHighV ? Pocket.HELD : Pocket.EMPTY;
        }
    }

    public void apply(IntakeInputs in, double rollerPower, double batteryV, double dtS, IntakeOutputs out) {
        ctl.power(Double.isNaN(rollerPower) ? 0.0 : rollerPower);
        out.rollerPower = ctl.update(in.rollerCounts, in.rollerCountsPerS, batteryV, dtS);
    }

    /** counts/s, magnitude */
    public double expectedSpeed(double power) {
        return Math.abs(power) * freeCountsPerS;
    }

    public Pocket pocket() {
        return pocket;
    }

    public KineticMechanismControl control() {
        return ctl;
    }
}
