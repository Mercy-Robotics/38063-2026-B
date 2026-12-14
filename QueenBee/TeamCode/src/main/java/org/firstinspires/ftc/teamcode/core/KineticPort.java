package org.firstinspires.ftc.teamcode.core;

/**
 * The only door from {@code Robot} to {@code com.kinetic} (ARCHITECTURE.md 6.3; it was named {@code KineticHooks} in
 * earlier drafts). Pure: the real one is {@code kinetic/KineticPortLive} (HARDWARE), tests use a counting fake
 * ({@code core/CountingKineticPort}), and batch sims count what would have been published. Every call must be no-throw
 * and, in competition mode, a no-op apart from {@link #competitionMode} and {@link #loop} (Kinetic's own check).
 */
public interface KineticPort {
    /** Once per app process: tunables, field frame, extents, the tunable listener ({@code TuningShadow.bump}). */
    void setupOnce();

    /** At OpMode start: Kinetic's command clock follows the loop clock ({@code KineticCommands.setClock}). */
    void forOpMode(Clock loopClock);

    /** At OpMode stop: the command clock is cleared. */
    void afterOpMode();

    /** {@code Kinetic.loop()}: called exactly once per loop, last (step 16). */
    void loop();

    /** {@code Kinetic.inputs(group, obj)}: publishes every public instance field of {@code inputs}. */
    void inputs(String group, Object inputs);

    /** A pose topic in meters and radians (the live port converts to inches); {@code frame} is "pedro" or "ftc". */
    void pose(String topic, double xM, double yM, double headingRad, String frame);

    /** Kinetic competition mode (R704): every publishing call becomes a no-op. */
    void competitionMode(boolean on);

    boolean isCompetitionMode();

    /** The Kinetic Pedro adapter for a follower (10 Hz, never in competition mode); the follower is a Pedro object. */
    void pedroAdapter(Object follower);

    /** A port that does nothing (no Kinetic). */
    KineticPort NONE = new KineticPort() {
        @Override
        public void setupOnce() {
        }

        @Override
        public void forOpMode(Clock loopClock) {
        }

        @Override
        public void afterOpMode() {
        }

        @Override
        public void loop() {
        }

        @Override
        public void inputs(String group, Object inputs) {
        }

        @Override
        public void pose(String topic, double xM, double yM, double headingRad, String frame) {
        }

        @Override
        public void competitionMode(boolean on) {
        }

        @Override
        public boolean isCompetitionMode() {
            return false;
        }

        @Override
        public void pedroAdapter(Object follower) {
        }
    };
}
