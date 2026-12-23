package org.firstinspires.ftc.teamcode.config;

/**
 * The event build switch. Set {@link #MATCH_LOCK} to true for an event build and false for
 * practice and the shop. It is a compile-time constant, so a match build cannot change it at run time.
 * <p>
 * With {@code MATCH_LOCK} on:
 * <ul>
 *   <li>{@code QbAuto.init()} and {@code QbTeleOp.init()} turn on Kinetic competition mode (R704); {@code QbAuto.stop()}
 *       never turns it off, because the AUTO-to-TeleOp transition is part of the match. Only {@code QbTeleOp.stop()} (and the
 *       pit OpMode {@code QbPitUnlock}) may turn it off.</li>
 *   <li>Later milestones add: only the APK copy of a route or {@code .kpath} is used; a shot-surface hash mismatch is a
 *       WARNING, never FATAL; trims are frozen; beta and tuning OpModes refuse to start. {@code MatchLockTest}
 *       checks those when they exist.</li>
 * </ul>
 * The event checklist also requires Kinetic's Driver Station flag file ({@code /sdcard/FIRST/kinetic.competition}).
 */
public final class MatchLock {
    private MatchLock() {
    }

    /** True in an event build. FALSE for practice (live tuning, the dashboard, and beta tests stay available). */
    public static final boolean MATCH_LOCK = false;
}
