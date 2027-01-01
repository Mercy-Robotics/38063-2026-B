package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.kinetic.KineticTestGuard;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.Locale;
import org.firstinspires.ftc.teamcode.check.ShovelTuningProgram;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.firstinspires.ftc.teamcode.superstructure.ShovelMachine;

/** Finds the shovel's DRAIN angle ({@code Shovel.DRAIN_DEG}) while docked on the FLOWER. */
@TeleOp(name = "QB Shovel Tuning", group = "Queen Bee Tuning")
public final class QbShovelTuning extends TuningOpMode {
    private static final double STEP_DEG = 0.25; // VERIFY

    private final Shovel shovel = new Shovel();
    private ShovelTuningProgram program;

    @Override
    void setUp() {
        shovel.fill(view);
        ShovelMachine m = new ShovelMachine(shovel);
        program = new ShovelTuningProgram(shovel,
                m.ridingSet ? Math.toDegrees(m.ridingDrainRad) : QbTuning.Shovel.DRAIN_DEG,
                Math.toDegrees(m.drainLowRad),
                Math.toDegrees(m.ridingSet ? m.ridingDrainHighRad : m.drainHighRad), STEP_DEG,
                Math.toDegrees(m.stowAlphaRad), Math.toDegrees(m.insertAlphaRad), m.seatStillS,
                Math.toDegrees(m.seatStillBandRad), m.moveTimeoutS);
    }

    @Override
    KineticTestGuard newGuard() {
        return KineticTestGuard.mechanism(KineticTestGuard.Tier.STAND, 1.0);
    }

    @Override
    int declaredKeys() {
        return ShovelTuningProgram.DECLARED;
    }

    @Override
    void read() {
        parts.shovel().updateInputs(in.shovel);
        shovel.fill(view);
    }

    @Override
    void step() {
        program.update(in.gamepad, in.shovel, tS, dtS);
    }

    @Override
    void write() {
        shovel.apply(out.shovel);
        parts.shovel().applyOutputs(out.shovel);
    }

    @Override
    void stopProgram() {
        program.stop();
    }

    /** 0: a position servo, so there is no power for the guard's stall rule. The program times each move out. */
    @Override
    double power() {
        return 0.0;
    }

    @Override
    double speed() {
        return 0.0;
    }

    @Override
    String status() {
        if (!shovel.stowMeasured()) {
            return "A and Y are off: STOW_SERVO_POS is not measured.\nFind it with Kinetic's Device Tester, save it, then"
                    + " restart this OpMode.";
        }
        return program.phase() + String.format(Locale.US, "  alpha %.2f  DRAIN %.2f deg", shovel.alphaDeg(),
                program.drainAlphaDeg()) + "\nA: STOW or INSERT, Y: DRAIN, D-pad up or down: DRAIN angle";
    }
}
