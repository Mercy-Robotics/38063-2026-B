package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.kinetic.KineticTestGuard;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.check.GateTuningProgram;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.io.IndexerPowerLimit;
import org.firstinspires.ftc.teamcode.superstructure.GateCrank;

/** Measures the gate crank's speed for {@code GateCrank.rateTurnsPerS} from ball edges on S2. */
@TeleOp(name = "QB Gate Tuning", group = "Queen Bee Tuning")
public final class QbGateTuning extends TuningOpMode {
    private final IndexerPowerLimit limit = new IndexerPowerLimit();
    private final GateTuningProgram program = new GateTuningProgram(
            2.0 * Math.PI * new GateCrank().rateTurnsPerS);
    private boolean lastBlocked;

    @Override
    void setUp() {
        limit.directionVerified = QbTuning.Indexer.DIRECTION_VERIFIED;
    }

    @Override
    KineticTestGuard newGuard() {
        return KineticTestGuard.mechanism(KineticTestGuard.Tier.STAND, 1.0);
    }

    @Override
    int declaredKeys() {
        return GateTuningProgram.DECLARED;
    }

    @Override
    void read() {
        parts.indexer().updateInputs(in.indexer);
        limit.update(tS, in.hub);
        limit.apply(out.indexer);
    }

    @Override
    void step() {
        boolean read = in.hub.chBulkOk; // without it S2 is an old reading
        boolean edge = read && in.indexer.s2Blocked && !lastBlocked;
        lastBlocked = read ? in.indexer.s2Blocked : lastBlocked;
        program.update(in.gamepad, tS, edge);
        out.indexer.gatePower = guard.clamp(program.gatePower());
        out.indexer.rollerPower = out.indexer.limited(guard.clamp(program.indexerPower()));
    }

    @Override
    void write() {
        parts.indexer().applyOutputs(out.indexer);
    }

    @Override
    void stopProgram() {
        program.stop();
    }

    /** 0: the gate servo has no encoder, so the guard's stall rule cannot judge it. Each move times out instead. */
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
        return program.action() + String.format(java.util.Locale.US,
                "  rate %.2f rad/s  measured %.3f turns/s", program.rateRadPerS(), program.measuredTurnsPerS())
                + "\nA: one turn, Y: quarter, D-pad right: 3 timed turns with balls, LB: reverse, D-pad up or down: rate";
    }
}
