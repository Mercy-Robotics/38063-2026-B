package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.io.LedIO;
import org.firstinspires.ftc.teamcode.io.LedInputs;
import org.firstinspires.ftc.teamcode.io.LedOutputs;

/**
 * The driver LED, a goBILDA RGB indicator on a PWM port (CH servo 5; ARCHITECTURE.md 5.4, 6.2; PORT-MAP.md 15 M1 row):
 * the color is a servo position, sent on change only and at most {@link #MAX_HZ} times a second (the write cache adds its
 * keep-alive). The pattern logic is {@code Leds} (M5). Never throws.
 */
public final class LedIOHardware implements LedIO {
    /** Color changes per second at most (ARCHITECTURE.md 5.4; home: {@code QbTuning.Led}). */
    static final double MAX_HZ = QbTuning.Led.MAX_CHANGE_HZ;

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
