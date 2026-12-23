package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.LedIO;
import org.firstinspires.ftc.teamcode.io.LedInputs;
import org.firstinspires.ftc.teamcode.io.LedOutputs;

/** The driver LED, a goBILDA RGB indicator on CH servo 5: the color is a servo position. */
public final class LedIOHardware implements LedIO {
    /** Color changes per second at most. */
    public static final double MAX_HZ = 5.0;

    private final CachedServo led;
    private final HardwareLoop loop;
    private double lastChangeS = Double.NEGATIVE_INFINITY;
    private double lastPos = Double.NaN;

    LedIOHardware(CachedServo led, HardwareLoop loop) {
        this.led = led;
        this.loop = loop;
    }

    @Override
    public void updateInputs(LedInputs in) {
        in.connected = led.connected();
    }

    @Override
    public void applyOutputs(LedOutputs out) {
        double pos = out.pos;
        if (pos != lastPos && loop.tS - lastChangeS < 1.0 / MAX_HZ) {
            pos = lastPos; // too soon: hold the shown color (the keep-alive may still resend it)
        }
        if (Double.isNaN(pos)) {
            return;
        }
        if (pos != lastPos) {
            lastPos = pos;
            lastChangeS = loop.tS;
        }
        led.setPosition(pos);
    }
}
