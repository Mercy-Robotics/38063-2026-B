package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.IntakeIO;
import org.firstinspires.ftc.teamcode.io.IntakeInputs;
import org.firstinspires.ftc.teamcode.io.IntakeOutputs;

/** The intake roller (EH motor), the visor (CH servo, feedback on CH analog 1), and the S3 laser (CH analog 0). */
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
        in.overCurrent = false;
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
