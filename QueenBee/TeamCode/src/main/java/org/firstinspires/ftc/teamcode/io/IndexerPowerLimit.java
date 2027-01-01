package org.firstinspires.ftc.teamcode.io;

/**
 * The indexer motor's power limits from the battery: {@link IndexerOutputs#MAX_FORWARD_V} and {@link
 * IndexerOutputs#MAX_REVERSE_V} over the highest reading of the last one to two seconds. The newest reading is not
 * enough: a battery recovers from a sag within one read period, and a power set for the sag would then be too much.
 */
public final class IndexerPowerLimit {
    /** Readings outside these are ignored (V). */
    static final double MIN_V = 8.0;
    static final double MAX_V = 15.0;
    /** Readings are kept at least this long; with none this recent, the fallback limits hold (s). */
    static final double WINDOW_S = 1.0;

    private double highV;
    private double lastHighV;
    private double windowStartS = Double.NEGATIVE_INFINITY;
    private double readS = Double.NEGATIVE_INFINITY;
    private double forward = IndexerOutputs.FALLBACK_FORWARD_POWER;
    private double reverse = IndexerOutputs.FALLBACK_REVERSE_POWER;

    /** Once per loop, after the hub read. */
    public void update(double tS, HubInputs hub) {
        double v = hub.batteryV;
        if (hub.batteryFresh && v >= MIN_V && v <= MAX_V) { // NaN fails
            if (tS - windowStartS >= WINDOW_S) {
                lastHighV = highV;
                highV = 0.0;
                windowStartS = tS;
            }
            highV = Math.max(highV, v);
            readS = tS;
        }
        if (tS - readS <= WINDOW_S) {
            double high = Math.max(highV, lastHighV);
            forward = Math.min(1.0, IndexerOutputs.MAX_FORWARD_V / high);
            reverse = Math.min(1.0, IndexerOutputs.MAX_REVERSE_V / high);
        } else {
            forward = IndexerOutputs.FALLBACK_FORWARD_POWER;
            reverse = IndexerOutputs.FALLBACK_REVERSE_POWER;
        }
    }

    public void apply(IndexerOutputs out) {
        out.maxForwardPower = forward;
        out.maxReversePower = reverse;
    }

    /** The share of {@link IndexerOutputs#MAX_FORWARD_V} the motor gets while feeding, 0 to 1: under 1 in a sag. */
    public double feedFrac(double batteryV) {
        return Math.min(1.0, forward * batteryV / IndexerOutputs.MAX_FORWARD_V);
    }
}
