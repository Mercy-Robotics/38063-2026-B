package org.firstinspires.ftc.teamcode.io;

/**
 * The Expansion Hub link watch, shared by the hardware and sim hub IOs. A failed EH transaction, or EH values that stay
 * bit-identical while an EH motor turns, starts a quarantine: no EH read or write but one paced probe, and an exact 0 to
 * each EH motor after the loss and after each probe ({@link #sendStops}). A good probe ends it, only after every EH output
 * is dirty-marked and every EH mode is re-queued. After a slow probe ({@code LOST_FINAL}) the next one waits
 * {@link #RETRY_PERIOD_S}, so a cable that comes back is used again. Inputs are logged values and the measured probe time,
 * so replay repeats it.
 */
public final class LinkWatch {
    /** A probe slower than this slows probing to {@link #RETRY_PERIOD_S}; a stop this slow ends its round. */
    public static final int PROBE_MAX_MS = 25; // VERIFY
    public static final long PROBE_MAX_NS = PROBE_MAX_MS * 1_000_000L;
    /** Bit-identical EH loops, while an EH motor turns, that mean the link is lost. */
    public static final int FROZEN_LOOPS = 5; // VERIFY
    public static final double PROBE_PERIOD_S = 0.5; // VERIFY
    /** The time between probes after a slow one: each may stall the loop by up to {@link #PROBE_STALL_S}. */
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

    /** Sends an exact 0 to EH motor {@code k} past the cache. */
    public interface StopWriter {
        /** The time the write took (ns). */
        long stop(int k);
    }

    private final OutputCache cache;
    private final Recovery recovery;
    private HubInputs.Link state = HubInputs.Link.LINK_OK;
    private long lastFingerprint;
    private int sameCount;
    private double lastProbeS;
    /** A round of stops is due this loop. */
    private boolean stopsDue;
    private int nextStop;
    /** The last probe answered, but slowly: the next loop probes again, and only a fast answer restores the link. */
    private boolean confirm;

    public LinkWatch(OutputCache cache, Recovery recovery) {
        this.cache = cache;
        this.recovery = recovery;
    }

    public void reset() {
        state = HubInputs.Link.LINK_OK;
        sameCount = 0;
        confirm = false;
        stopsDue = false;
        cache.setQuarantined(OutputCache.HUB_EH, false);
    }

    /**
     * One normal loop's EH evidence: a throw or timeout, a fingerprint of every EH encoder and analog value, and whether
     * an EH motor is commanded and turns (a stalled one also gives the same values each loop).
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
        return ehLost() && (confirm || tS - lastProbeS >= period);
    }

    /** The result of a probe that ran this loop. */
    public void probeResult(double tS, boolean ok, long probeNs) {
        if (!ehLost()) {
            return;
        }
        lastProbeS = tS;
        boolean slow = probeNs > PROBE_MAX_NS;
        confirm = slow && ok && !confirm;
        stopsDue = !confirm; // the next loop probes at once: its stall and a stop's would fall between two turret commands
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

    /**
     * After this loop's other outputs: while the link is lost, 0 to each motor whose last power was not 0. A round runs in
     * the loop that saw the loss and in the loop of each probe, but not before a confirming probe. On a dead hub that
     * loop stalls twice, each up to {@link #PROBE_STALL_S}, with the turret command between the two. A slow write ends the round: the next one starts at the next motor. {@code stopped} (the OpMode's last loop) sends every one at once.
     */
    public void sendStops(boolean stopped, int[] channels, StopWriter motors) {
        if (!ehLost()) {
            return;
        }
        if (!stopsDue && !stopped) {
            return;
        }
        stopsDue = false;
        int first = nextStop;
        for (int i = 0; i < channels.length; i++) {
            int k = (first + i) % channels.length;
            double last = cache.lastSent(channels[k]);
            if (Double.isNaN(last) || last == 0.0) {
                continue;
            }
            nextStop = k + 1;
            if (motors.stop(k) > PROBE_MAX_NS && !stopped) {
                return;
            }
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
        stopsDue = true;
    }
}
