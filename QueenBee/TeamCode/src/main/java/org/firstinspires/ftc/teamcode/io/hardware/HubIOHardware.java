package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.HubIO;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.LinkWatch;
import org.firstinspires.ftc.teamcode.io.OutputCache;

/**
 * Both hubs: the bulk reads, the Expansion Hub link watch with its 2 Hz recovery probe, the paced battery read, and the
 * setup writes a hub needs again after a reset. A missing Expansion Hub is {@code LOST_FINAL} from INIT.
 */
public final class HubIOHardware implements HubIO {
    /** An EH motor commanded above this power counts for the frozen-value rule. */
    static final double EH_COMMANDED_MIN = 0.1; // VERIFY

    private final HardwareLoop loop;
    private final TxCounter tx;
    private final Faults faults;
    private final OutputCache cache;
    private final LinkWatch link;
    private final LinkWatch.StopWriter stopWriter = this::stopMotor;
    final HubBulk ch;
    final HubBulk eh;

    private CachedOutput[] chOutputs = new CachedOutput[0];
    private CachedOutput[] ehOutputs = new CachedOutput[0];
    private CachedMotor[] ehMotors = new CachedMotor[0];
    private int[] ehChannels = new int[0];
    private Dev.Analog[] ehAnalogs = new Dev.Analog[0];
    private boolean chFailedLast;

    HubIOHardware(Dev.Hub chDev, Dev.Hub ehDev, HardwareLoop loop, TxCounter tx, Faults faults, OutputCache cache) {
        this.loop = loop;
        this.tx = tx;
        this.faults = faults;
        this.cache = cache;
        this.ch = new HubBulk(chDev, "Control Hub", faults, tx);
        this.eh = new HubBulk(ehDev, "Expansion Hub", faults, tx);
        this.link = new LinkWatch(cache, () -> queueSetup(ehOutputs));
        if (ehDev == null) {
            cache.setQuarantined(OutputCache.HUB_EH, true);
        }
    }

    /** Set once after every IO is built: the outputs to set up again, and the EH readings that show a frozen link. */
    void attach(CachedOutput[] chOuts, CachedOutput[] ehOuts, CachedMotor[] ehMotorList, Dev.Analog[] ehAnalogList) {
        chOutputs = chOuts;
        ehOutputs = ehOuts;
        ehMotors = ehMotorList;
        ehChannels = new int[ehMotorList.length];
        for (int i = 0; i < ehChannels.length; i++) {
            ehChannels[i] = ehMotorList[i].channel;
        }
        ehAnalogs = ehAnalogList;
    }

    @Override
    public void beginLoop(long loopIndex, double tS) {
        loop.loopIndex = loopIndex;
        loop.tS = tS;
        ch.clear();
        eh.clear();
        cache.beginLoop(loopIndex);
        boolean probe = eh.present() && link.probeWanted(loop.tS);
        loop.schedule.plan(loopIndex, loop.frontArmed, loop.docking, loop.imuBurst, loop.imuFast, probe);
    }

    @Override
    public void endOutputs(boolean stopped) {
        if (eh.present()) {
            link.sendStops(stopped, ehChannels, stopWriter);
        }
    }

    private long stopMotor(int k) {
        long t0 = loop.nowNs();
        tx.add(TxKind.WRITE, ehMotors[k].id);
        ehMotors[k].stopNow();
        return loop.nowNs() - t0;
    }

    @Override
    public void updateInputs(HubInputs in) {
        boolean chOk = ch.read(TxKind.BULK);
        in.chBulkOk = chOk;
        in.sampleNs = loop.nowNs();
        loop.chSampleNs = in.sampleNs;
        loop.chOk = chOk;
        in.chResetSuspect = chOk && chFailedLast;
        chFailedLast = ch.present() && !chOk;
        if (in.chResetSuspect) {
            cache.markHubDirty(OutputCache.HUB_CH);
            queueSetup(chOutputs);
        }

        in.ehProbeThisLoop = false;
        in.ehProbeNs = 0L;
        boolean ehRead = false;
        if (eh.present() && !link.ehLost()) {
            ehRead = eh.read(TxKind.BULK);
            link.update(loop.tS, !ehRead, ehRead ? fingerprint() : 0L, ehRead && ehTurning());
        } else if (eh.present() && loop.schedule.ehProbe) {
            long t0 = loop.nowNs();
            ehRead = eh.read(TxKind.EH_PROBE);
            in.ehProbeNs = loop.nowNs() - t0;
            link.probeResult(loop.tS, ehRead, in.ehProbeNs);
            in.ehProbeThisLoop = true;
        }
        in.ehBulkOk = ehRead && !link.ehLost();
        in.ehLink = eh.present() ? link.state() : HubInputs.Link.LOST_FINAL;
        in.ehSampleNs = loop.nowNs();
        loop.ehSampleNs = in.ehSampleNs;
        loop.ehOk = in.ehBulkOk;

        in.batteryFresh = false;
        if (loop.schedule.battery && ch.present()) {
            tx.add(TxKind.I2C_READ, ch.id);
            try {
                in.batteryV = ch.dev.inputVolts();
                in.batteryFresh = true;
            } catch (Throwable t) {
                faults.fault(ch.id);
            }
        }
    }

    private static void queueSetup(CachedOutput[] outputs) {
        for (CachedOutput o : outputs) {
            o.queueSetup();
        }
    }

    /** An EH motor was commanded above {@link #EH_COMMANDED_MIN} at the last write, and its speed is not 0 (a stall). */
    private boolean ehTurning() {
        for (CachedMotor m : ehMotors) {
            double p = m.lastSent();
            if (!Double.isNaN(p) && Math.abs(p) > EH_COMMANDED_MIN && m.dev() != null) {
                try {
                    if (m.dev().velocity() != 0.0) {
                        return true;
                    }
                } catch (Throwable t) {
                    return true;
                }
            }
        }
        return false;
    }

    /** A hash of every EH encoder and analog value this loop (bulk-cached reads, no transaction). */
    private long fingerprint() {
        long h = 0xcbf29ce484222325L;
        for (CachedMotor m : ehMotors) {
            Dev.Motor d = m.dev();
            if (d == null) {
                continue;
            }
            try {
                h = mix(h, d.position());
                h = mix(h, Double.doubleToRawLongBits(d.velocity()));
            } catch (Throwable t) {
                h = mix(h, -1L);
            }
        }
        for (Dev.Analog a : ehAnalogs) {
            if (a == null) {
                continue;
            }
            try {
                h = mix(h, Double.doubleToRawLongBits(a.volts()));
            } catch (Throwable t) {
                h = mix(h, -1L);
            }
        }
        return h;
    }

    private static long mix(long h, long v) {
        h ^= v;
        return h * 0x100000001b3L;
    }
}
