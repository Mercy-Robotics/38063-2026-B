package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.IntakeIO;
import org.firstinspires.ftc.teamcode.io.IntakeInputs;
import org.firstinspires.ftc.teamcode.io.IntakeOutputs;

/**
 * The intake roller (EH motor), the visor (CH servo, feedback on CH analog 1), and the S3 laser (CH analog 0). With the
 * M5 ball world on, the roller carries the balls' load (slower counts, more current) and its over-current alert comes
 * from the plant (the EH bulk snapshot has no such bit yet [handoff: SimBus]); S3's pocket ball is not modeled.
 */
public final class IntakeIOSim implements IntakeIO {
    private final SimBus bus;

    IntakeIOSim(SimBus bus) {
        this.bus = bus;
    }

    @Override
    public void updateInputs(IntakeInputs in) {
        SimBus.EhSnapshot eh = bus.eh();
        SimBus.ChSnapshot ch = bus.ch();
        in.connected = eh.ok;
        in.rollerCounts = eh.intakeCounts;
        in.rollerCountsPerS = eh.intakeCountsPerS;
        in.overCurrent = bus.world.balls != null && eh.ok && bus.world.intake.overCurrent;
        in.visorFeedbackV = ch.visorV;
        in.s3V = ch.s3V;
        in.sampleNs = eh.sampleNs;
    }

    @Override
    public void applyOutputs(IntakeOutputs out) {
        long at = bus.write(bus.chIntake, out.rollerPower);
        if (at >= 0) {
            bus.world.intake.power.schedule(out.rollerPower, at);
        }
        if (out.visorCommanded) {
            long v = bus.write(bus.chVisor, out.visorPos);
            if (v >= 0) {
                bus.world.visor.commanded = true;
                bus.world.visor.position.schedule(out.visorPos, v);
            }
        }
    }
}
