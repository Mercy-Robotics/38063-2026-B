package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.IntakeIO;
import org.firstinspires.ftc.teamcode.io.IntakeInputs;
import org.firstinspires.ftc.teamcode.io.IntakeOutputs;

/**
 * The intake (ARCHITECTURE.md 6.2): the roller 5203 (EH motor 2; counts, velocity, over-current bit from the EH bulk
 * data) and the S3 laser (CH analog 0). The analog read comes from the CH bulk data. Never throws.
 */
public final class IntakeIOHardware implements IntakeIO {
    private final CachedMotor roller;
    private final Dev.Analog s3;
    private final Dev.Hub eh;
    private final HardwareLoop loop;

    IntakeIOHardware(CachedMotor roller, Dev.Analog s3, Dev.Hub eh, HardwareLoop loop) {
        this.roller = roller;
        this.s3 = s3;
        this.eh = eh;
        this.loop = loop;
    }

    @Override
    public void updateInputs(IntakeInputs in) {
        boolean ok = roller.present() && s3 != null;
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
    }
}
