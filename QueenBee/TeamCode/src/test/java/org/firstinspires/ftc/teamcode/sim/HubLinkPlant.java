package org.firstinspires.ftc.teamcode.sim;

/**
 * Expansion Hub link: fresh, frozen (bit-identical), throwing, or timeout (each call costs {@link #ehTimeoutMs}).
 * The Control Hub never drops.
 */
final class HubLinkPlant {
    /** Link states. */
    enum Mode { FRESH, FROZEN, THROWING, TIMEOUT }

    /** The EH call timeout, ms [est until FL-01]. */
    double ehTimeoutMs = 100.0;
    Mode eh = Mode.FRESH;
    /** EH calls made while the link was down (the probe counts too). */
    long downCalls;

    boolean ehFresh() {
        return eh == Mode.FRESH;
    }
}
