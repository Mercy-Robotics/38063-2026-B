package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.IndexerIO;
import org.firstinspires.ftc.teamcode.io.IndexerInputs;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;

/**
 * The indexer (ARCHITECTURE.md 6.2, 10.3): the roller 5203 (EH motor 3; counts, velocity, over-current bit from the EH
 * bulk data), the gate crank (CH servo 3, a CR power, no phase sensor: decision A6 default), the escapement Axon (CH
 * servo 4 through SPM 4, sent only while {@code escapementCommanded}), the S1 Color V3 (CH I2C 1,
 * read every loop only while {@code s1Enabled} was last sent true, one I2C read each, timed into {@code s1ReadNs}), and
 * the S2 break-beam (CH digital 3, bulk data; blocked = the receiver pulled low [VERIFY the receiver's polarity]).
 * Never throws.
 */
public final class IndexerIOHardware implements IndexerIO {
    private final CachedMotor roller;
    private final CachedCrServo gate;
    private final CachedServo escapement;
    private final Dev.Color s1;
    private final Dev.Digital s2;
    private final Dev.Hub eh;
    private final HardwareLoop loop;
    private final TxCounter tx;
    private final Faults faults;
    private final int s1Id;
    private final double[] color = new double[5];
    private boolean s1Enabled;

    IndexerIOHardware(CachedMotor roller, CachedCrServo gate, CachedServo escapement, Dev.Color s1, Dev.Digital s2,
            Dev.Hub eh, HardwareLoop loop, TxCounter tx, Faults faults) {
        this.roller = roller;
        this.gate = gate;
        this.escapement = escapement;
        this.s1 = s1;
        this.s2 = s2;
        this.eh = eh;
        this.loop = loop;
        this.tx = tx;
        this.faults = faults;
        this.s1Id = faults.register("S1 Color V3");
        if (s1 == null) {
            faults.setConnected(s1Id, false);
        }
    }

    @Override
    public void updateInputs(IndexerInputs in) {
        boolean ok = roller.present() && gate.present() && escapement.present() && s1 != null && s2 != null;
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
        in.s1Fresh = false;
        in.s1ReadNs = 0L;
        if (s1Enabled && s1 != null) {
            long t0 = loop.nowNs();
            tx.add(TxKind.I2C_READ, s1Id);
            try {
                s1.read(color);
                in.s1Red = (int) color[0];
                in.s1Green = (int) color[1];
                in.s1Blue = (int) color[2];
                in.s1Alpha = (int) color[3];
                in.s1DistMm = color[4];
                in.s1Fresh = true;
                faults.setConnected(s1Id, true);
            } catch (Throwable t) {
                ok = false;
                faults.fault(s1Id);
            }
            in.s1ReadNs = loop.nowNs() - t0;
        }
        if (s2 != null && loop.chOk) {
            try {
                in.s2Blocked = !s2.state();
            } catch (Throwable t) {
                ok = false;
            }
        }
        in.connected = ok;
        in.sampleNs = loop.ehSampleNs;
    }

    @Override
    public void applyOutputs(IndexerOutputs out) {
        roller.setPower(out.rollerPower);
        gate.setPower(out.gatePower);
        if (out.escapementCommanded) {
            escapement.setPosition(out.escapementPos);
        }
        s1Enabled = out.s1Enabled;
    }
}
