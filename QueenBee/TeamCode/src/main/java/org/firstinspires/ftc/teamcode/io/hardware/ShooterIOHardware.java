package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.ShooterIO;
import org.firstinspires.ftc.teamcode.io.ShooterInputs;
import org.firstinspires.ftc.teamcode.io.ShooterOutputs;

/**
 * The flywheel (EH motor 0) and the hood Axon (CH servo 2) with its feedback (CH analog 2). A reading whose hub's bulk data
 * is bad keeps its last value, with {@code connected} false.
 */
public final class ShooterIOHardware implements ShooterIO {
    private final CachedMotor wheel;
    private final CachedServo hood;
    private final Dev.Analog hoodFeedback;
    private final Dev.Hub eh;
    private final HardwareLoop loop;

    ShooterIOHardware(CachedMotor wheel, CachedServo hood, Dev.Analog hoodFeedback, Dev.Hub eh, HardwareLoop loop) {
        this.wheel = wheel;
        this.hood = hood;
        this.hoodFeedback = hoodFeedback;
        this.eh = eh;
        this.loop = loop;
    }

    @Override
    public void updateInputs(ShooterInputs in) {
        boolean ok = wheel.present() && hood.present() && hoodFeedback != null;
        Dev.Motor m = wheel.dev();
        if (m != null && loop.ehOk) {
            try {
                in.wheelCounts = m.position();
                in.wheelCountsPerS = m.velocity();
                in.wheelOverCurrent = eh != null && eh.overCurrent(m.port());
            } catch (Throwable t) {
                ok = false;
                wheel.fault();
            }
        } else {
            ok = false;
        }
        if (hoodFeedback != null && loop.chOk) {
            try {
                in.hoodFeedbackV = hoodFeedback.volts();
            } catch (Throwable t) {
                ok = false;
            }
        } else {
            ok = false;
        }
        in.connected = ok;
        in.sampleNs = loop.ehSampleNs;
    }

    @Override
    public void applyOutputs(ShooterOutputs out) {
        wheel.setPower(out.wheelPower);
        if (out.hoodCommanded) {
            hood.setPosition(out.hoodPos);
        }
    }
}
