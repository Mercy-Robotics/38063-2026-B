package org.firstinspires.ftc.teamcode.io;

/**
 * The Expansion Hub link watch, shared by the hardware and sim hub IOs. A failed EH transaction, or EH values that stay
 * bit-identical while an EH motor is commanded, starts a quarantine: no EH read or write but one paced probe. A good
 * probe ends it, only after every EH output is dirty-marked and every EH mode is re-queued. A slow probe
 * ({@code LOST_FINAL}) ends probing for the OpMode, but in TeleOp a probe still runs every {@link #RETRY_PERIOD_S}, so a
 * cable that comes back is used again. Inputs are logged values and the measured probe time, so replay repeats it.
 */
public final class LinkWatch {
    /** A probe slower than this ends probing, or in TeleOp slows it to {@link #RETRY_PERIOD_S}. */
    public static final int PROBE_MAX_MS = 25; // VERIFY
    public static final long PROBE_MAX_NS = PROBE_MAX_MS * 1_000_000L;
    /** Bit-identical EH loops, while an EH motor is commanded, that mean the link is lost. */
    public static final int FROZEN_LOOPS = 5; // VERIFY
    public static final double PROBE_PERIOD_S = 0.5; // VERIFY
    /** The time between probes after a slow one, in TeleOp: each may stall the loop by up to {@link #PROBE_STALL_S}. */
    public static final double RETRY_PERIOD_S = 3.0; // VERIFY
    /**
     * The longest a probe of a dead hub stalls the loop (s). The first failed read, before the hub is known lost, can
     * stall as long with the normal limits still in force.
     */
    public static final double PROBE_STALL_S = 0.15; // MEASURE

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
    private boolean retry;
    /** The last probe answered, but slowly: the next loop probes again, and only a fast answer restores the link. */
    private boolean confirm;

    public LinkWatch(OutputCache cache, Recovery recovery) {
        this.cache = cache;
        this.recovery = recovery;
    }

    /** True in TeleOp: keep probing after a slow probe. */
    public void retryAfterSlow(boolean on) {
        retry = on;
    }

    public void reset() {
        state = HubInputs.Link.LINK_OK;
        sameCount = 0;
        confirm = false;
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

    /** True while the link is lost and a probe is due (the first one a period after the loss). */
    public boolean probeWanted(double tS) {
        double period = state == HubInputs.Link.QUARANTINE ? PROBE_PERIOD_S : RETRY_PERIOD_S;
        return probing() && (confirm || tS - lastProbeS >= period);
    }

    private boolean probing() {
        return state == HubInputs.Link.QUARANTINE || (retry && state == HubInputs.Link.LOST_FINAL);
    }

    /** The result of a probe that ran this loop. */
    public void probeResult(double tS, boolean ok, long probeNs) {
        if (!probing()) {
            return;
        }
        lastProbeS = tS;
        boolean slow = probeNs > PROBE_MAX_NS;
        confirm = slow && ok && retry && !confirm;
        if (slow) {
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
