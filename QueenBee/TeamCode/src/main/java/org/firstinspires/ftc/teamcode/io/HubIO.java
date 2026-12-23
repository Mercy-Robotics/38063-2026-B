package org.firstinspires.ftc.teamcode.io;

/**
 * Both hubs (ARCHITECTURE.md 6.2): MANUAL bulk caching, battery voltage, link health. {@link #beginLoop} clears both
 * bulk caches at step 2 (G12), before any read; a read with no clear that loop returns last loop's values (the sim models
 * that exactly). The EH link watch runs through the shared {@code LinkWatch} policy.
 */
public interface HubIO {
    static final double JAM_CURRENT_ALERT_A = 6.0; // MEASURE

    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(HubInputs in);

    /**
     * Step 2: clear both bulk caches (MANUAL) for this loop and plan its paced reads. {@code tS} is the loop's one logged
     * clock reading ({@code LoopContext.tS}): the EH probe period and the front-sensor measurement period run on it, so
     * no IO needs a clock of its own for them. Never throws.
     */
    void beginLoop(long loopIndex, double tS);
}
