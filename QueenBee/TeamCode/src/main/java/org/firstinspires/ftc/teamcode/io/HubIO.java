package org.firstinspires.ftc.teamcode.io;

/** Both hubs: MANUAL bulk caching, battery voltage, and link health. Never throws. */
public interface HubIO {
    double JAM_CURRENT_ALERT_A = 6.0; // MEASURE

    /** Fills {@code in} from hardware, a sim plant, or a log record. */
    void updateInputs(HubInputs in);

    /**
     * Clears both bulk caches before any read (without it a read returns last loop's values) and plans this loop's paced
     * reads. {@code tS} is the loop's one logged clock reading.
     */
    void beginLoop(long loopIndex, double tS);

    /** After every other output of the loop: the stops for a lost Expansion Hub's motors. */
    default void endOutputs(boolean stopped) {
    }
}
