package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Indexer roller, gate crank (timed, no phase sensor), escapement servo, and the S1 read enable. */
public final class IndexerOutputs implements LogFields {
    /**
     * Most volts the roller motor gets each way: a stall can crack the printed bracket QB-IDX-03, and its stress follows
     * the volts. Linear FE of the final part (PET-CF17, 100% solid) at a 12 V stall: forward 19.9 MPa with 8.3 of
     * tension across the layers, reverse 41.7 with 25.2 (0.75 mm grid, still rising as the grid gets finer). The layers
     * at the bearing seat are the weak point. At these limits: 16.6 with 6.9, factors of about 2.0 and 1.95, and 10.4
     * with 6.3, about 3.2 and 2.1. Derated strength: 32.9 MPa in the layers and
     * 13.5 across (Polymaker TDS V1.0: 65.9 and 27.9, less printing, 45 C, and moisture; its bars were annealed, ours
     * are not known to be, and the heat factor is from PETG-CF). Forward may go to 12 V only after the stall test, docs/ROBOT-TESTS.md step 7a.
     */
    public static final double MAX_FORWARD_V = 10.0;
    /** 1.5 times the least that clears a simulated jam (2.0 V). The sim does not know how hard a real ball wedges: at most
     * 4.25 V, and only when step 19 shows that a real jam needs it. */
    public static final double MAX_REVERSE_V = 3.0;
    /** The limits with no usable battery reading: no more than those volts on a full battery (13.8 V). */
    public static final double FALLBACK_FORWARD_POWER = 0.72;
    public static final double FALLBACK_REVERSE_POWER = 0.21;

    /** This loop's power limits, from {@link IndexerPowerLimit}. Not logged: they follow from the hub inputs. */
    public transient double maxForwardPower = FALLBACK_FORWARD_POWER;
    public transient double maxReversePower = FALLBACK_REVERSE_POWER;
    public double rollerPower; // limited by {@link #limited}, again where it is written
    public double gatePower; // CR power, -1 to 1
    public boolean s1Enabled; // read S1 every loop (only while the intake runs forward)
    public boolean escapementCommanded; // false = no escapement position is sent
    public double escapementPos; // servo units

    /** {@code power} inside both limits; NaN stays NaN. */
    public double limited(double power) {
        return Math.max(-maxReversePower, Math.min(maxForwardPower, power));
    }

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
