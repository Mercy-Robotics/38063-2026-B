package org.firstinspires.ftc.teamcode.config;

/**
 * The event build switch, a constant so that nothing can change it at run time. When on, {@code init()} turns on
 * Kinetic competition mode (R704), and only {@code QbTeleOp.stop()} or {@code QbPitUnlock} turns it off. An event also
 * needs Kinetic's Driver Station flag file ({@code /sdcard/FIRST/kinetic.competition}).
 */
public final class MatchLock {
    private MatchLock() {
    }

    /** True for an event build; false for practice. */
    public static final boolean MATCH_LOCK = false;
}
