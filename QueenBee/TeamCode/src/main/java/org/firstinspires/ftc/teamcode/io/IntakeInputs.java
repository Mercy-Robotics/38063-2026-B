package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Intake roller (EH bulk read), visor feedback (CH analog 1), and the S3 laser (CH analog 0) (ARCHITECTURE.md 6.2).
 */
public final class IntakeInputs {
    /** Roller encoder counts. */
    @KineticInput(role = KineticRoles.POSITION, units = "counts") public long rollerCounts;
    /** Roller velocity (counts/s). */
    @KineticInput(role = KineticRoles.VELOCITY, units = "counts/s") public double rollerCountsPerS;
    /** The roller motor's over-current bit. */
    public boolean overCurrent;
    /** Visor Axon feedback (V). */
    @KineticInput(units = "V") public double visorFeedbackV;
    /** S3 laser output (V). */
    @KineticInput(units = "V") public double s3V;
    /** The EH bulk read succeeded. */
    public boolean connected;
    /** EH bulk-read stamp (ns). */
    public long sampleNs;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putLong(rollerCounts);
        r.putDouble(rollerCountsPerS);
        r.putBool(overCurrent);
        r.putDouble(visorFeedbackV);
        r.putDouble(s3V);
        r.putBool(connected);
        r.putLong(sampleNs);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        rollerCounts = r.getLong();
        rollerCountsPerS = r.getDouble();
        overCurrent = r.getBool();
        visorFeedbackV = r.getDouble();
        s3V = r.getDouble();
        connected = r.getBool();
        sampleNs = r.getLong();
    }
}
