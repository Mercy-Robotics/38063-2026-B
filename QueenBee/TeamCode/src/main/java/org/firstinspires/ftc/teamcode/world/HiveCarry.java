package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** What AUTO knows of our HIVE, kept for the TeleOp that follows in the same app process. */
public final class HiveCarry {
    public boolean valid;
    public boolean red;
    public boolean upAudience;
    /** Loop clock of the last tag frame that showed this side. */
    public long seenNs;
    /** Our up CELL: the fill table and the expected balls in it. The other CELL spilled, or was never filled. */
    public final double[] fill = new double[WorldView.FILL_BINS];
    public double pollenIn;
    public double nectarIn;

    public void copyFrom(HiveCarry o) {
        valid = o.valid;
        red = o.red;
        upAudience = o.upAudience;
        seenNs = o.seenNs;
        System.arraycopy(o.fill, 0, fill, 0, fill.length);
        pollenIn = o.pollenIn;
        nectarIn = o.nectarIn;
    }

    public void write(LogRecord r) {
        r.putBool(valid);
        r.putBool(red);
        r.putBool(upAudience);
        r.putLong(seenNs);
        r.putDoubles(fill, fill.length);
        r.putDouble(pollenIn);
        r.putDouble(nectarIn);
    }

    public void read(LogRecord r) {
        valid = r.getBool();
        red = r.getBool();
        upAudience = r.getBool();
        seenNs = r.getLong();
        r.getDoubles(fill, fill.length);
        pollenIn = r.getDouble();
        nectarIn = r.getDouble();
    }
}
