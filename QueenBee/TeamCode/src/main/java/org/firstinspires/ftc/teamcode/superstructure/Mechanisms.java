package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.IndexerPowerLimit;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Lift;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * The mechanism controllers and step 11. Step 9 sets the setpoints and the fields below; {@link #run} updates every
 * controller with the measured, uncapped {@code dt} and writes {@link Outputs}. When not {@link #enabled}, or on stale
 * Expansion Hub data, the outputs are safe.
 */
public final class Mechanisms {
    public final Turret turret;
    public final Shooter shooter;
    public final Lift lift;
    public final Indexer indexer;
    public final Intake intake;
    public final Shovel shovel = new Shovel();

    /** False in INIT, after a rule stop, or on a FATAL. */
    public boolean enabled;
    /** Expansion Hub outputs stay safe; the turret and the hood are on the Control Hub and keep working. */
    public boolean ehStale;
    public double intakePower;
    public double indexerPower;
    public double gatePower;
    /** From the open stop (rad); NaN sends nothing. */
    public double escapementRad = Double.NaN;
    public boolean turretZeroValid;
    public double turretOffsetCounts;
    public boolean liftZeroValid;
    public long liftZeroCounts;
    private final IndexerPowerLimit indexerLimit = new IndexerPowerLimit();

    public Mechanisms(KineticPort port) {
        turret = Turret.create(port);
        shooter = Shooter.create(port);
        lift = Lift.create(port);
        indexer = Indexer.create(port);
        intake = Intake.create(port);
    }

    public void fill(TuningView v) {
        turret.fill(v);
        shooter.fill(v);
        lift.fill(v);
        indexer.fill(v);
        int slot = v.slotOf("Indexer.DIRECTION_VERIFIED", 0);
        indexerLimit.directionVerified = slot >= 0 && v.getBoolean(slot);
    }

    public void run(Inputs in, LoopContext ctx, Outputs out) {
        double dt = ctx.dtS;
        double v = in.hub.batteryV;
        indexerLimit.update(ctx.tS, in.hub);
        indexerLimit.apply(out.indexer);
        if (!enabled) {
            out.safeMechanisms();
            shovel.apply(out.shovel); // NONE, LIMP, or a hold: ShovelMachine starts no move when stopped
            return;
        }
        out.turret.power = turret.update(in.turret.rawCounts, turretOffsetCounts, in.turret.rawCountsPerS,
                turretZeroValid, v, dt);
        if (ehStale) {
            out.lift.power = 0.0;
            out.intake.rollerPower = 0.0;
            out.indexer.rollerPower = 0.0;
            out.indexer.gatePower = Double.isNaN(gatePower) ? 0.0 : Math.max(-1.0, Math.min(1.0, gatePower));
            indexer.applyEscapement(escapementRad, out.indexer);
            out.indexer.s1Enabled = true;
            shooter.apply(in.shooter, v, dt, out.shooter);
            out.shooter.wheelPower = 0.0;
        } else {
            shooter.apply(in.shooter, v, dt, out.shooter);
            out.lift.power = lift.update(in.lift.rawCounts, liftZeroCounts, in.lift.rawCountsPerS, liftZeroValid, v,
                    dt);
            indexer.apply(in.indexer, indexerPower, gatePower, v, dt, out.indexer);
            indexer.applyEscapement(escapementRad, out.indexer);
            intake.apply(in.intake, intakePower, v, dt, out.intake);
        }
        shovel.apply(out.shovel);
    }
}
