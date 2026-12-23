package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Indexer roller, gate crank (timed, no phase sensor), escapement servo, and the S1 read enable. */
public final class IndexerOutputs implements LogFields {
    public double rollerPower; // -1 to 1
    public double gatePower; // CR power, -1 to 1
    public boolean s1Enabled; // read S1 every loop (only while the intake runs forward)
    public boolean escapementCommanded; // false = no escapement position is sent
    public double escapementPos; // servo units

    @Override
    public void write(LogRecord r) {
        r.putDouble(rollerPower);
        r.putDouble(gatePower);
        r.putBool(s1Enabled);
        r.putBool(escapementCommanded);
        r.putDouble(escapementPos);
    }

    @Override
    public void read(LogRecord r) {
        rollerPower = r.getDouble();
        gatePower = r.getDouble();
        s1Enabled = r.getBool();
        escapementCommanded = r.getBool();
        escapementPos = r.getDouble();
    }

    /** The safe default: nothing moves. */
    public void safe() {
        rollerPower = 0.0;
        gatePower = 0.0;
        s1Enabled = false;
        escapementCommanded = false;
    }
}
