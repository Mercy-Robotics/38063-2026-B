package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.config.QbTuning;

/**
 * The Expansion Hub link watch (ARCHITECTURE.md 7.2; G3), shared by the hardware and sim hub IOs:
 * <ul>
 *   <li>{@code EH_LOST} when an EH transaction throws or times out, or every EH value is bit-identical for
 *       {@link #FROZEN_LOOPS} loops [TUNE] while an EH motor is commanded (no false alarm with nothing commanded);</li>
 *   <li>then QUARANTINE: no EH read or write (the {@link OutputCache} skips and counts), one probe every
 *       {@link #PROBE_PERIOD_S} s in a paced slot;</li>
 *   <li>a good probe ends it only after every EH output is dirty-marked and every EH mode and PIDF is re-queued
 *       ({@link Recovery}), in that order (no servo PWM enable: a dirty servo's next position write enables it);</li>
 *   <li>one probe longer than {@code EH_PROBE_MAX_MS} ({@link #PROBE_MAX_NS} [VERIFY in FL-01]) is {@code LOST_FINAL}:
 *       probing stops for the rest of the OpMode.</li>
 * </ul>
 * Inputs are the loop time, logged flags, a fingerprint of the EH values, and the measured probe time (a logged input,
 * G13), so replay repeats every decision. Allocation-free.
 */
public final class LinkWatch {
    /** Bit-identical EH loops, while an EH motor is commanded, that mean the link is lost [TUNE] (home: {@code QbTuning.Io}). */
    public static final int FROZEN_LOOPS = QbTuning.Io.EH_FROZEN_LOOPS;
    /** One probe every this many seconds while quarantined (2 Hz) [TUNE] (home: {@code QbTuning.Io}). */
    public static final double PROBE_PERIOD_S = QbTuning.Io.EH_PROBE_PERIOD_S;
    /** {@code EH_PROBE_MAX_MS}: a slower probe ends probing (ns; start 25 ms [est, VERIFY in FL-01]). */
    public static final long PROBE_MAX_NS = QbTuning.Io.EH_PROBE_MAX_MS * 1_000_000L;

    /** Re-queues every EH motor mode and PIDF through the {@link SlowWriteQueue}. */
    public interface Recovery {
        void requeueEhSetup();
    }

    private final OutputCache cache;
    private final Recovery recovery;
    private HubInputs.Link state = HubInputs.Link.LINK_OK;
    private long lastFingerprint;
    private int sameCount;
    private double lastProbeS;
    private long losses;
    private long probes;
    private long recoveries;

    public LinkWatch(OutputCache cache, Recovery recovery) {
        this.cache = cache;
        this.recovery = recovery;
    }

    /** A new OpMode: link OK, nothing quarantined. */
    public void reset() {
        state = HubInputs.Link.LINK_OK;
        sameCount = 0;
        cache.setQuarantined(OutputCache.HUB_EH, false);
    }

    /**
     * One normal loop's EH evidence: {@code ehFailed} (a throw or timeout), the fingerprint of every EH encoder and
     * analog value, and whether an EH motor is commanded above the threshold.
     */
    public void update(double tS, boolean ehFailed, long ehFingerprint, boolean ehCommanded) {
        if (state != HubInputs.Link.LINK_OK) {
            return;
        }
        if (ehFailed) {
            quarantine(tS);
            return;
        }
        if (!ehCommanded) {
            sameCount = 0;
        } else if (sameCount > 0 && ehFingerprint == lastFingerprint) {
            sameCount++;
        } else {
            sameCount = 1;
        }
        lastFingerprint = ehFingerprint;
        if (sameCount >= FROZEN_LOOPS) {
            quarantine(tS);
        }
    }

    /** True while quarantined and a probe is due (every {@link #PROBE_PERIOD_S} s, the first one a period after the loss). */
    public boolean probeWanted(double tS) {
        return state == HubInputs.Link.QUARANTINE && tS - lastProbeS >= PROBE_PERIOD_S;
    }

    /** The result of a probe that ran this loop. */
    public void probeResult(double tS, boolean ok, long probeNs) {
        if (state != HubInputs.Link.QUARANTINE) {
            return;
        }
        lastProbeS = tS;
        probes++;
        if (probeNs > PROBE_MAX_NS) {
            state = HubInputs.Link.LOST_FINAL;
            return;
        }
        if (ok) {
            cache.markHubDirty(OutputCache.HUB_EH);
            recovery.requeueEhSetup();
            cache.setQuarantined(OutputCache.HUB_EH, false);
            state = HubInputs.Link.LINK_OK;
            sameCount = 0;
            recoveries++;
        }
    }

    public HubInputs.Link state() {
        return state;
    }

    /** True while the EH is not usable (QUARANTINE or LOST_FINAL). */
    public boolean ehLost() {
        return state != HubInputs.Link.LINK_OK;
    }

    public long losses() {
        return losses;
    }

    public long probes() {
        return probes;
    }

    public long recoveries() {
        return recoveries;
    }

    private void quarantine(double tS) {
        state = HubInputs.Link.QUARANTINE;
        cache.setQuarantined(OutputCache.HUB_EH, true);
        lastProbeS = tS;
        sameCount = 0;
        losses++;
    }
}
