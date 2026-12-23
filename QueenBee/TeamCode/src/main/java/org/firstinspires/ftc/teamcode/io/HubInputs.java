package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Both hubs: bulk-read health, the Expansion Hub link state, and the paced battery voltage. */
public final class HubInputs implements LogFields {
    public enum Link { LINK_OK, QUARANTINE, LOST_FINAL }

    private static final Link[] LINK_VALUES = Link.values();

    public boolean chBulkOk;
    public boolean ehBulkOk; // false while quarantined
    public Link ehLink = Link.LINK_OK;
    public boolean ehProbeThisLoop; // one bulk read ran while quarantined
    public long ehProbeNs; // probe duration (0 = none); logged so the probe-limit decision replays
    public boolean chResetSuspect; // evidence of a Control Hub reset or brownout this loop
    @KineticInput(units = "V") public double batteryV; // at the last paced read
    public boolean batteryFresh;
    public long sampleNs; // CH bulk-read stamp
    public long ehSampleNs; // EH bulk-read stamp

    @Override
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

    @Override
    public void read(LogRecord r) {
        chBulkOk = r.getBool();
        ehBulkOk = r.getBool();
        ehLink = r.getEnum(LINK_VALUES, Link.LINK_OK);
        ehProbeThisLoop = r.getBool();
        ehProbeNs = r.getLong();
        chResetSuspect = r.getBool();
        batteryV = r.getDouble();
        batteryFresh = r.getBool();
        sampleNs = r.getLong();
        ehSampleNs = r.getLong();
    }
}
