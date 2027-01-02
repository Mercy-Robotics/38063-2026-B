package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.kinetic.KineticTestGuard;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.check.TurretTuningProgram;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.superstructure.TurretZero;

/**
 * Turret steps and sweeps on the match controller, so its graph and gains show on Kinetic's Mechanisms page (whose own
 * tests cannot run a CR-servo turret with a separate encoder). Robot on blocks. Before the first run, set the turret by
 * hand on the +200 deg stop (LEFT) and hold the right stick button for 1 s.
 */
@TeleOp(name = "QB Turret Tuning", group = "Queen Bee Tuning")
public final class QbTurretTuning extends TuningOpMode {
    private static final double CONFIRM_S = 1.0;

    private final TurretTuningProgram program = new TurretTuningProgram();
    private final TurretZero zero = new TurretZero();
    private Turret turret;
    private double heldS;

    @Override
    void setUp() {
        turret = Turret.create(kinetic);
        turret.fill(view);
    }

    @Override
    KineticTestGuard newGuard() {
        return KineticTestGuard.mechanism(KineticTestGuard.Tier.STAND, Turret.TOP_DEG_PER_S)
                .maxPower(TurretTuningProgram.POWER_CLAMP);
    }

    @Override
    int declaredKeys() {
        return TurretTuningProgram.DECLARED;
    }

    @Override
    void read() {
        parts.turret().updateInputs(in.turret);
        zero.update(in.turret.rawCounts, in.turret.connected, in.turret.rawCountsPerS / TurretZero.COUNTS_PER_RAD,
                out.turret.power, dtS);
        turret.fill(view);
        turret.maxPower = Math.min(turret.maxPower, guard.maxPower());
    }

    @Override
    void idle() {
        boolean held = ((in.gamepad.buttons[0] | in.gamepad.buttons[1]) & GamepadInputs.RIGHT_STICK_BUTTON) != 0;
        heldS = held ? heldS + dtS : 0.0;
        if (heldS >= CONFIRM_S && in.turret.connected) {
            zero.confirmAtStop(in.turret.rawCounts);
            heldS = 0.0;
        }
    }

    @Override
    void step() {
        program.update(in.gamepad, zero.valid() ? Math.toDegrees(zero.angleRad(in.turret.rawCounts)) : Double.NaN, tS);
        turret.unproven = zero.unproven();
        if (program.active()) {
            turret.hold(Math.toRadians(program.targetDeg()));
        } else {
            turret.off();
        }
        out.turret.power = guard.clamp(turret.update(in.turret.rawCounts, zero.offsetCounts(), in.turret.rawCountsPerS,
                zero.valid() && in.turret.connected, in.hub.batteryV, dtS)); // a failed read: stop, the count is old
    }

    @Override
    void write() {
        parts.turret().applyOutputs(out.turret);
    }

    @Override
    void stopProgram() {
        program.stop();
        turret.off();
    }

    @Override
    double power() {
        return turret.lastPower();
    }

    @Override
    double speed() {
        return in.turret.rawCountsPerS / Turret.COUNTS_PER_DEG;
    }

    @Override
    String status() {
        return !zero.valid() ? "No zero: turret on the " + TurretZero.START_STOP + ", hold the right stick button 1 s"
                : program.phase() + "  angle " + Math.round(turret.angleDeg()) + "  queued " + program.queuedDeg()
                + "\nD-pad left or right: 30 deg step, Y: sweep, A: run it";
    }
}
