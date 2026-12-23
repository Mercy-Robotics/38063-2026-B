package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.hardware.LedIOHardware;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.io.LedIO;
import org.firstinspires.ftc.teamcode.io.LedInputs;
import org.firstinspires.ftc.teamcode.io.LedOutputs;

/** The goBILDA RGB indicator (a CH servo PWM): sent on change at 5 Hz at most; the world records what landed. */
public final class LedIOSim implements LedIO {
    static final long MIN_GAP_NS = (long) (1_000_000_000L / LedIOHardware.MAX_HZ);

    private final SimBus bus;
    private long lastNs = Long.MIN_VALUE / 2;

    LedIOSim(SimBus bus) {
        this.bus = bus;
    }

    @Override
    public void updateInputs(LedInputs in) {
        in.connected = true;
    }

    @Override
    public void applyOutputs(LedOutputs out) {
        long now = bus.world.nowNs();
        if (now - lastNs < MIN_GAP_NS && bus.cache.keepAliveChannel() != bus.chLed) {
            return;
        }
        long at = bus.write(bus.chLed, out.pos);
        if (at >= 0) {
            lastNs = now;
            bus.world.ledPos = out.pos;
            bus.world.ledWrites++;
        }
    }
}
