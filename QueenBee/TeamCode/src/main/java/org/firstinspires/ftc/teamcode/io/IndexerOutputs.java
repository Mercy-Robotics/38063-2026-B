package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Indexer roller power, gate crank CR power (timed crank, no phase sensor, decision A6), and the S1 read enable.
 */
public final class IndexerOutputs {
    /** Roller power, -1 to 1. */
    public double rollerPower;
    /** Gate crank CR power, -1 to 1. */
    public double gatePower;
    /** Read S1 every loop (only while the intake runs forward). */
    public boolean s1Enabled;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putDouble(rollerPower);
        r.putDouble(gatePower);
        r.putBool(s1Enabled);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        rollerPower = r.getDouble();
        gatePower = r.getDouble();
        s1Enabled = r.getBool();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        rollerPower = 0.0;
        gatePower = 0.0;
        s1Enabled = false;
    }
}
