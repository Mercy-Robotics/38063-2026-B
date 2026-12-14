package org.firstinspires.ftc.teamcode.sim;

/**
 * The Expansion Hub link (TEST-PLAN.md 6.3 hub-link row): EH data {@link Mode#FRESH}, {@link Mode#FROZEN} (every EH
 * value bit-identical), {@link Mode#THROWING} (each EH call throws), or {@link Mode#TIMEOUT} (each EH call costs
 * {@link #ehTimeoutMs} and returns nothing new). The Control Hub never drops in M1 (the robot is its Control Hub).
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
