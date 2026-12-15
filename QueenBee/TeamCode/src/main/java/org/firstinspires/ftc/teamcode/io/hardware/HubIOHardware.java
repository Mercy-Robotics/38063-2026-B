package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.HubIO;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.LinkWatch;
import org.firstinspires.ftc.teamcode.io.OutputCache;

/**
 * Both hubs on the robot (ARCHITECTURE.md 5.3 to 5.6, 7.2; M1-PLAN.md section 4, G12, G13):
 * <ul>
 *   <li>{@link #beginLoop} (step 2): the hardware loop time, one {@link HubBulk#clear()} per hub, the write cache's
 *       keep-alive pick, and this loop's paced I2C plan ({@code I2cSchedule});</li>
 *   <li>{@link #updateInputs} (first read of step 3): one CH bulk read, one EH bulk read (or, while quarantined, the
 *       2 Hz probe in its paced slot, timed, with the time as the logged {@code ehProbeNs}), the EH link watch through
 *       the shared {@link LinkWatch} (a failed read, or bit-identical EH values for 5 loops while an EH motor is commanded),
 *       {@code CH_RESET} evidence (a failed CH bulk read followed by a good one: every CH output dirty, every CH setup
 *       re-queued), and the paced battery read;</li>
 *   <li>EH recovery: {@link LinkWatch} marks every EH output dirty, then this class re-queues every EH motor mode and
 *       current alert through the slow-write queue, then the quarantine ends. No servo PWM enable is queued: a dirty
 *       servo re-sends its last commanded value (which enables the PWM), and an uncommanded one stays off.</li>
 * </ul>
 * A missing Expansion Hub is {@code LOST_FINAL} from INIT (every EH output skipped and counted). Never throws.
 */
public final class HubIOHardware implements HubIO {
    /** An EH motor commanded above this power counts for the frozen-value rule [TUNE] (home: {@code QbTuning.Io}). */
    static final double EH_COMMANDED_MIN = QbTuning.Io.EH_COMMANDED_MIN;

    private final HardwareLoop loop;
    private final TxCounter tx;
    private final Faults faults;
    private final OutputCache cache;
    private final LinkWatch link;
    final HubBulk ch;
    final HubBulk eh;

    private CachedOutput[] chOutputs = new CachedOutput[0];
    private CachedOutput[] ehOutputs = new CachedOutput[0];
    private CachedMotor[] ehMotors = new CachedMotor[0];
    private Dev.Analog[] ehAnalogs = new Dev.Analog[0];
    private boolean chFailedLast;

    HubIOHardware(Dev.Hub chDev, Dev.Hub ehDev, HardwareLoop loop, TxCounter tx, Faults faults, OutputCache cache) {
        this.loop = loop;
        this.tx = tx;
        this.faults = faults;
        this.cache = cache;
        this.ch = new HubBulk(chDev, "Control Hub", faults, tx);
        this.eh = new HubBulk(ehDev, "Expansion Hub", faults, tx);
        this.link = new LinkWatch(cache, this::requeueEh);
        if (ehDev == null) {
            cache.setQuarantined(OutputCache.HUB_EH, true);
        }
    }

    /**
     * The outputs and EH readings the hub needs, set once by {@link HardwareParts} after every IO is built: the outputs
     * of each hub (dirty-mark and re-queue on recovery), the EH motors (commanded test and fingerprint), and the EH analog
     * inputs (fingerprint).
     */
    void attach(CachedOutput[] chOuts, CachedOutput[] ehOuts, CachedMotor[] ehMotorList, Dev.Analog[] ehAnalogList) {
        chOutputs = chOuts;
        ehOutputs = ehOuts;
        ehMotors = ehMotorList;
        ehAnalogs = ehAnalogList;
    }

    LinkWatch linkWatch() {
        return link;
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
    public void updateInputs(HubInputs in) {
        // Control Hub.
        boolean chOk = ch.read(TxKind.BULK);
        in.chBulkOk = chOk;
        in.sampleNs = loop.nowNs();
        loop.chSampleNs = in.sampleNs;
        loop.chOk = chOk;
        in.chResetSuspect = chOk && chFailedLast;
        chFailedLast = ch.present() && !chOk;
        if (in.chResetSuspect) {
            cache.markHubDirty(OutputCache.HUB_CH);
            for (CachedOutput o : chOutputs) {
                o.queueRecovery();
            }
        }

        // Expansion Hub.
        in.ehProbeThisLoop = false;
        in.ehProbeNs = 0L;
        if (!eh.present()) {
            in.ehBulkOk = false;
            in.ehLink = HubInputs.Link.LOST_FINAL;
        } else if (!link.ehLost()) {
            boolean ok = eh.read(TxKind.BULK);
            link.update(loop.tS, !ok, ok ? fingerprint() : 0L, ehCommanded());
            in.ehBulkOk = ok && !link.ehLost();
            in.ehLink = link.state();
        } else if (loop.schedule.ehProbe) {
            long t0 = loop.nowNs();
            boolean ok = eh.read(TxKind.EH_PROBE);
            long probeNs = loop.nowNs() - t0;
            link.probeResult(loop.tS, ok, probeNs);
            in.ehProbeThisLoop = true;
            in.ehProbeNs = probeNs;
            in.ehBulkOk = ok && !link.ehLost();
            in.ehLink = link.state();
        } else {
            in.ehBulkOk = false;
            in.ehLink = link.state();
        }
        in.ehSampleNs = loop.nowNs();
        loop.ehSampleNs = in.ehSampleNs;
        loop.ehOk = in.ehBulkOk;

        // Battery (paced, loop mod 10 = 1).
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

    /** Re-queues every EH setup write ({@link LinkWatch.Recovery}); the dirty marks are already set. */
    private void requeueEh() {
        for (CachedOutput o : ehOutputs) {
            o.queueRecovery();
        }
    }

    /** An EH motor was commanded above {@link #EH_COMMANDED_MIN} at the last write. */
    private boolean ehCommanded() {
        for (CachedMotor m : ehMotors) {
            double p = m.lastSent();
            if (!Double.isNaN(p) && Math.abs(p) > EH_COMMANDED_MIN) {
                return true;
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
