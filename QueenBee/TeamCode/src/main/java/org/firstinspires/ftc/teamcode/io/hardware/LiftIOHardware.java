package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.LiftIO;
import org.firstinspires.ftc.teamcode.io.LiftInputs;
import org.firstinspires.ftc.teamcode.io.LiftOutputs;

/**
 * The lift 5203 13.7:1 (EH motor 1, encoder 1; ARCHITECTURE.md 6.2): counts, velocity, and the over-current bit from the
 * EH bulk data. Like the turret encoder, the count is made raw (the motor object's direction undone) and then given the
 * lift encoder's own sign ({@code QbConfig.Directions.LIFT_ENCODER}), so a motor direction change never flips the count.
 * The count is passed as read; the zero is {@code LiftMachine}'s (M5), never an encoder reset. Never throws.
 */
public final class LiftIOHardware implements LiftIO {
    private final CachedMotor motor;
    private final boolean encoderReversed;
    private final Dev.Hub eh;
    private final HardwareLoop loop;

    LiftIOHardware(CachedMotor motor, boolean encoderReversed, Dev.Hub eh, HardwareLoop loop) {
        this.motor = motor;
        this.encoderReversed = encoderReversed;
        this.eh = eh;
        this.loop = loop;
    }

    @Override
    public void updateInputs(LiftInputs in) {
        Dev.Motor m = motor.dev();
        if (m == null || !loop.ehOk) {
            in.connected = false;
            return;
        }
        try {
            int sign = (m.reversed() ? -1 : 1) * (encoderReversed ? -1 : 1);
            in.rawCounts = (long) sign * m.position();
            in.rawCountsPerS = sign * m.velocity();
            in.overCurrent = eh != null && eh.overCurrent(m.port());
            in.connected = true;
        } catch (Throwable t) {
            in.connected = false;
            motor.fault();
        }
        in.sampleNs = loop.ehSampleNs;
    }

    @Override
    public void applyOutputs(LiftOutputs out) {
        motor.setPower(out.power);
    }
}
