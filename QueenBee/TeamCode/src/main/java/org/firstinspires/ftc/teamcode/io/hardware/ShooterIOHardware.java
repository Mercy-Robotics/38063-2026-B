package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.ShooterIO;
import org.firstinspires.ftc.teamcode.io.ShooterInputs;
import org.firstinspires.ftc.teamcode.io.ShooterOutputs;

/**
 * The shooter (ARCHITECTURE.md 6.2, 5.3): the flywheel 5203 (EH motor 0; counts, velocity, and the over-current bit from
 * the EH bulk data) and the hood Axon (CH servo 2) with its feedback (CH analog 2, CH bulk data). The hood is sent only
 * while {@code hoodCommanded}. EH readings are skipped while the EH bulk data is bad (quarantine: no EH transaction), and
 * keep their last values with {@code connected} false. Never throws.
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
