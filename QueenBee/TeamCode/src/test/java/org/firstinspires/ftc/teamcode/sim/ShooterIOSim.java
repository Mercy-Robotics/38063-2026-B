package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.ShooterIO;
import org.firstinspires.ftc.teamcode.io.ShooterInputs;
import org.firstinspires.ftc.teamcode.io.ShooterOutputs;

/**
 * The flywheel (EH motor, bulk data) and the hood (CH servo, feedback on CH analog 2).
 *
 * <p>M5 ball world: a launched ball drops the wheel to {@code TruthLaunch}'s speed after the ball (the dip, in the
 * plant), so the counts and the over-current alert here carry the ball load with no change to this class's reads.
 */
public final class ShooterIOSim implements ShooterIO {
    private final SimBus bus;

    ShooterIOSim(SimBus bus) {
        this.bus = bus;
    }

    @Override
    public void updateInputs(ShooterInputs in) {
        SimBus.EhSnapshot eh = bus.eh();
        SimBus.ChSnapshot ch = bus.ch();
        in.connected = eh.ok;
        in.wheelCounts = eh.flywheelCounts;
        in.wheelCountsPerS = eh.flywheelCountsPerS;
        in.wheelOverCurrent = eh.flywheelOverCurrent;
        in.hoodFeedbackV = ch.hoodV;
        in.sampleNs = eh.sampleNs;
    }

    @Override
    public void applyOutputs(ShooterOutputs out) {
        long at = bus.write(bus.chFlywheel, out.wheelPower);
        if (at >= 0) {
            bus.world.flywheel.power.schedule(out.wheelPower, at);
        }
        if (out.hoodCommanded) {
            long h = bus.write(bus.chHood, out.hoodPos);
            if (h >= 0) {
                bus.world.hood.commanded = true;
                bus.world.hood.position.schedule(out.hoodPos, h);
            }
        }
    }
}
