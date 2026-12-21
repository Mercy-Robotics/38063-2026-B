package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Lift;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * The mechanism controllers and step 11 (KINETIC-PLAN.md 11.1; M5-PLAN.md 4.1): each controller comes from
 * {@link KineticPort#mechanismControl} (the live port registers it with Kinetic so the app's mechanism and tuning
 * pages find it; tests and the sim get a plain controller), and {@link #run} calls each one's
 * {@code update(pos, vel, batteryV, dt)} with the loop's <b>measured, uncapped</b> {@code dt} ({@link LoopContext#dtS}),
 * writing the powers into {@link Outputs}. Step 9 ({@link Superstructure}) sets the setpoints and the per-loop drive
 * values below; step 11 only runs the controllers on them. A false {@link #enabled} (INIT, a rule stop, a FATAL) or a
 * stale EH reading writes the safe outputs. Allocation-free per loop.
 */
public final class Mechanisms {
    public final Turret turret;
    public final Shooter shooter;
    public final Lift lift;
    public final Indexer indexer;
    public final Intake intake;
    public final Shovel shovel = new Shovel();

    // ---- step 9's decisions for step 11
    /** Every mechanism may run this loop (false in INIT, after a rule stop, or on a FATAL). */
    public boolean enabled;
    /** The EH readings are stale this loop (EH_LOST, or the settle loop after it): EH outputs safe. */
    public boolean ehStale;
    public double intakePower;
    public double indexerPower;
    public double gatePower;
    /** The escapement pad angle ({@link Escapement#commandRad}, rad from the open stop); NaN sends nothing. */
    public double escapementRad = Double.NaN;
    public boolean turretZeroValid;
    public double turretOffsetCounts;
    public boolean liftZeroValid;
    public long liftZeroCounts;

    public Mechanisms(KineticPort port) {
        turret = Turret.create(port);
        shooter = Shooter.create(port);
        lift = Lift.create(port);
        indexer = Indexer.create(port);
        intake = Intake.create(port);
    }

    /** Looks every controller's tunable slots up once (setup). The shovel binds through its machine. */
    public void bind(TuningView v) {
        turret.bind(v);
        shooter.bind(v);
        lift.bind(v);
        indexer.bind(v);
        intake.bind(v);
    }

    /** Reads every controller's tunables (step 9; allocation-free). */
    public void fill(TuningView v) {
        turret.fill(v);
        shooter.fill(v);
        lift.fill(v);
        indexer.fill(v);
        intake.fill(v);
    }

    /** Step 11: every controller with the measured, uncapped {@code dt}; the outputs into {@code out}. */
    public void run(Inputs in, LoopContext ctx, Outputs out) {
        double dt = ctx.dtS;
        double v = in.hub.batteryV;
        if (!enabled) {
            out.safeMechanisms();
            shovel.apply(out.shovel); // the shovel's NONE or LIMP only (INIT never commands a position)
            return;
        }
        // turret and hood are on the Control Hub: they keep working through an EH loss
        out.turret.power = turret.update(in.turret.rawCounts, turretOffsetCounts, in.turret.rawCountsPerS,
                turretZeroValid, v, dt);
        if (ehStale) {
            out.shooter.wheelPower = 0.0;
            out.lift.power = 0.0;
            out.intake.rollerPower = 0.0;
            out.indexer.rollerPower = 0.0;
            out.indexer.gatePower = clamp1(gatePower);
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

    private static double clamp1(double p) {
        return Double.isNaN(p) ? 0.0 : Math.max(-1.0, Math.min(1.0, p));
    }
}
