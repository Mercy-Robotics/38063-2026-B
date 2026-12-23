package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.LiftIO;
import org.firstinspires.ftc.teamcode.io.LiftInputs;
import org.firstinspires.ftc.teamcode.io.LiftOutputs;

/**
 * The lift motor and encoder (EH motor 1). The count is made raw (the motor object's direction undone), then given the
 * encoder's own sign, so a motor direction change never flips it. The zero is {@code LiftMachine}'s, never an encoder reset.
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
