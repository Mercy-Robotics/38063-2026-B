package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Both hubs, read at step 3 (ARCHITECTURE.md 5.3, 5.5, 7.2): bulk-read health, the Expansion Hub link state from
 * {@code LinkWatch}, the EH probe and its measured duration (a logged input, G13), Control Hub reset evidence, and the
 * paced battery voltage. Raw readings only; plain public fields reused every loop.
 */
public final class HubInputs {
    /** Expansion Hub link (ARCHITECTURE.md 7.2). */
    public enum Link { LINK_OK, QUARANTINE, LOST_FINAL }

    private static final Link[] LINK_VALUES = Link.values();

    /** The Control Hub bulk read succeeded this loop. */
    public boolean chBulkOk;
    /** The Expansion Hub bulk read succeeded this loop (false while quarantined). */
    public boolean ehBulkOk;
    /** The EH link state ({@code LinkWatch}). */
    public Link ehLink = Link.LINK_OK;
    /** An EH probe (one bulk read while quarantined) ran this loop. */
    public boolean ehProbeThisLoop;
    /** Measured duration of this loop's EH probe (ns; 0 when none). Logged so the {@code EH_PROBE_MAX_MS} decision replays (G13). */
    public long ehProbeNs;
    /** Evidence of a Control Hub module reset or brownout this loop (ARCHITECTURE.md 7.2 {@code CH_RESET}). */
    public boolean chResetSuspect;
    /** Battery voltage at the last paced read (V). */
    @KineticInput(role = KineticRoles.BATTERY_VOLTS, units = "V") public double batteryV;
    /** The battery was read this loop (paced, loop mod 10 = 1). */
    public boolean batteryFresh;
    /** Control Hub bulk-read stamp (ns, the hub monotonic base); turret samples use it. */
    public long sampleNs;
    /** Expansion Hub bulk-read stamp (ns); lift and EH encoder samples use it. */
    public long ehSampleNs;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(chBulkOk);
        r.putBool(ehBulkOk);
        r.putEnum(ehLink);
        r.putBool(ehProbeThisLoop);
        r.putLong(ehProbeNs);
        r.putBool(chResetSuspect);
        r.putDouble(batteryV);
        r.putBool(batteryFresh);
        r.putLong(sampleNs);
        r.putLong(ehSampleNs);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        chBulkOk = r.getBool();
        ehBulkOk = r.getBool();
        ehLink = orDefault(r.getEnum(LINK_VALUES), Link.LINK_OK);
        ehProbeThisLoop = r.getBool();
        ehProbeNs = r.getLong();
        chResetSuspect = r.getBool();
        batteryV = r.getDouble();
        batteryFresh = r.getBool();
        sampleNs = r.getLong();
        ehSampleNs = r.getLong();
    }

    private static <E> E orDefault(E v, E d) {
        return v == null ? d : v;
    }
}
