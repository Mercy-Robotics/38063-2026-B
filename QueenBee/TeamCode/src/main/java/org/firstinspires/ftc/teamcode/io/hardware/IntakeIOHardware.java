package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.IntakeIO;
import org.firstinspires.ftc.teamcode.io.IntakeInputs;
import org.firstinspires.ftc.teamcode.io.IntakeOutputs;

/**
 * The intake (ARCHITECTURE.md 6.2): the roller 5203 (EH motor 2; counts, velocity, over-current bit from the EH bulk
 * data), the visor Axon (CH servo 4, sent only while {@code visorCommanded}) with its feedback (CH analog 1), and the S3
 * laser (CH analog 0). Analog reads come from the CH bulk data. Never throws.
 */
public final class IntakeIOHardware implements IntakeIO {
    private final CachedMotor roller;
    private final CachedServo visor;
    private final Dev.Analog visorFeedback;
    private final Dev.Analog s3;
    private final Dev.Hub eh;
    private final HardwareLoop loop;

    IntakeIOHardware(CachedMotor roller, CachedServo visor, Dev.Analog visorFeedback, Dev.Analog s3, Dev.Hub eh,
            HardwareLoop loop) {
        this.roller = roller;
        this.visor = visor;
        this.visorFeedback = visorFeedback;
        this.s3 = s3;
        this.eh = eh;
        this.loop = loop;
    }

    @Override
    public void updateInputs(IntakeInputs in) {
        boolean ok = roller.present() && visor.present() && visorFeedback != null && s3 != null;
        Dev.Motor m = roller.dev();
        if (m != null && loop.ehOk) {
            try {
                in.rollerCounts = m.position();
                in.rollerCountsPerS = m.velocity();
                in.overCurrent = eh != null && eh.overCurrent(m.port());
            } catch (Throwable t) {
                ok = false;
                roller.fault();
            }
        } else {
            ok = false;
        }
        if (loop.chOk) {
            try {
                if (visorFeedback != null) {
                    in.visorFeedbackV = visorFeedback.volts();
                }
                if (s3 != null) {
                    in.s3V = s3.volts();
                }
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
    public void applyOutputs(IntakeOutputs out) {
        roller.setPower(out.rollerPower);
        if (out.visorCommanded) {
            visor.setPosition(out.visorPos);
        }
    }
}
