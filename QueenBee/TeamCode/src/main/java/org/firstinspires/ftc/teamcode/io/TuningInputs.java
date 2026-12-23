package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The {@code TuningShadow} changes this loop; replay applies them at their logged loop. */
public final class TuningInputs implements LogFields {
    public static final int CAPACITY = 32;

    public int count; // changes this loop
    public final int[] slot = new int[CAPACITY]; // the TuningShadow slot
    public final long[] bits = new long[CAPACITY]; // the new value: double raw bits, an int or long, or 0 and 1 for a boolean
    public boolean pending; // more changes wait for the next loop

    @Override
    public void write(LogRecord r) {
        r.putInt(count);
        int n = LogRecord.clampCount(count, CAPACITY);
        r.putInts(slot, n);
        r.putLongs(bits, n);
        r.putBool(pending);
    }

    @Override
    public void read(LogRecord r) {
        count = r.getCount(CAPACITY);
        r.getCounted(slot, count);
        r.getCounted(bits, count);
        pending = r.getBool();
    }
}
