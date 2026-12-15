package org.firstinspires.ftc.teamcode.subsystems;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.io.IntakeInputs;
import org.firstinspires.ftc.teamcode.io.IntakeOutputs;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;

/**
 * The intake (KINETIC-PLAN.md 11.1; ARCHITECTURE.md 6.2): the roller (a Kinetic {@code ROLLER} in power mode, encoder
 * velocity published for {@code JamWatch}) and the left corner-pocket laser S3. The roller's power comes from
 * {@code IndexMachine}; the shovel's GATE pose is the ball gate now (M5-PLAN.md G3), so <b>no code commands the visor</b>
 * ({@code visorCommanded} stays false; the visor IO stays until the CAD drops the part). S3 reads a ball in the left
 * pocket when its voltage is inside {@link #s3BallLowV} to {@link #s3BallHighV} [TUNE on the bench]; a non-finite or
 * missing reading leaves the pocket unknown (G18: unknown refuses SEAT and DRAIN). Allocation-free apart from the
 * Kinetic {@code update} allowance.
 */
@PortedFrom("skeleton:logic/intake/IntakeLogic.java")
public final class Intake {
    /** The left pocket from S3. */
    public enum Pocket { UNKNOWN, EMPTY, HELD }

    /** S3 volts with a ball in the pocket: low end [TUNE]. */
    public double s3BallLowV = 0.2;
    /** ... and high end [TUNE]. */
    public double s3BallHighV = 1.2;
    /** The roller's free speed at full power (counts/s) for {@code JamWatch} [VERIFY]. */
    public double freeCountsPerS = 1150.0 / 60.0 * 145.1;

    private int[] slots;
    private final KineticMechanismControl ctl;
    private Pocket pocket = Pocket.UNKNOWN;

    /** The robot's {@code Intake}: its control from {@code KineticPort.mechanismControl("Intake", ROLLER)}. */
    public static Intake create(KineticPort port) {
        return new Intake(port.mechanismControl("Intake", KineticMechanismControl.Type.ROLLER));
    }

    public Intake(KineticMechanismControl ctl) {
        this.ctl = ctl != null ? ctl : new KineticMechanismControl("Intake", KineticMechanismControl.Type.ROLLER);
        this.ctl.units("ticks").maxPower(1.0);
    }

    /** The S3 pocket band is a CORE handoff (start values until it lands). */
    private static final String[] NAMES = {"Intake.S3_BALL_LOW_V", "Intake.S3_BALL_HIGH_V"};

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        s3BallLowV = Superstructure.read(v, slots[0], s3BallLowV);
        s3BallHighV = Superstructure.read(v, slots[1], s3BallHighV);
    }

    /** Step 9's sensor pass: the left pocket. */
    public void read(IntakeInputs in) {
        double v = in.s3V;
        if (!in.connected || Double.isNaN(v) || Double.isInfinite(v)) {
            pocket = Pocket.UNKNOWN;
        } else {
            pocket = v >= s3BallLowV && v <= s3BallHighV ? Pocket.HELD : Pocket.EMPTY;
        }
    }

    /** Step 11: the roller through its control (power mode, the measured uncapped {@code dt}); never the visor. */
    public void apply(IntakeInputs in, double rollerPower, double batteryV, double dtS, IntakeOutputs out) {
        ctl.power(Double.isNaN(rollerPower) ? 0.0 : rollerPower);
        out.rollerPower = ctl.update(in.rollerCounts, in.rollerCountsPerS, batteryV, dtS);
        out.visorCommanded = false;
    }

    /** The expected roller speed at a power (counts/s, magnitude). */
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
