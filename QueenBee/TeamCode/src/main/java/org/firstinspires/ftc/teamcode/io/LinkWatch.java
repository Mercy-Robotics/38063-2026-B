package org.firstinspires.ftc.teamcode.io;

/**
 * The Expansion Hub link watch, shared by the hardware and sim hub IOs. A failed EH transaction, or EH values that stay
 * bit-identical while an EH motor is commanded, starts a quarantine: no EH read or write but one paced probe. A good
 * probe ends it, only after every EH output is dirty-marked and every EH mode is re-queued. One slow probe ends probing
 * for the OpMode ({@code LOST_FINAL}). Inputs are logged values and the measured probe time, so replay repeats it.
 */
public final class LinkWatch {
    /** A probe slower than this ends probing. */
    public static final int PROBE_MAX_MS = 25; // VERIFY
    public static final long PROBE_MAX_NS = PROBE_MAX_MS * 1_000_000L;
    /** Bit-identical EH loops, while an EH motor is commanded, that mean the link is lost. */
    public static final int FROZEN_LOOPS = 5; // VERIFY
    public static final double PROBE_PERIOD_S = 0.5; // VERIFY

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

    public LinkWatch(OutputCache cache, Recovery recovery) {
        this.cache = cache;
        this.recovery = recovery;
    }

    public void reset() {
        state = HubInputs.Link.LINK_OK;
        sameCount = 0;
        cache.setQuarantined(OutputCache.HUB_EH, false);
    }

    /**
     * One normal loop's EH evidence: a throw or timeout, a fingerprint of every EH encoder and analog value, and whether
     * an EH motor is commanded.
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

    /** True while quarantined and a probe is due (the first one a period after the loss). */
    public boolean probeWanted(double tS) {
        return state == HubInputs.Link.QUARANTINE && tS - lastProbeS >= PROBE_PERIOD_S;
    }

    /** The result of a probe that ran this loop. */
    public void probeResult(double tS, boolean ok, long probeNs) {
        if (state != HubInputs.Link.QUARANTINE) {
            return;
        }
        lastProbeS = tS;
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
        }
    }

    public HubInputs.Link state() {
        return state;
    }

    /** True while the EH is not usable (QUARANTINE or LOST_FINAL). */
    public boolean ehLost() {
        return state != HubInputs.Link.LINK_OK;
    }

    private void quarantine(double tS) {
        state = HubInputs.Link.QUARANTINE;
        cache.setQuarantined(OutputCache.HUB_EH, true);
        lastProbeS = tS;
        sameCount = 0;
    }
}
