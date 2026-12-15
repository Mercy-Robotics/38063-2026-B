package org.firstinspires.ftc.teamcode.core;

import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticPoseEstimator;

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

    /**
     * Publishes the pose estimator's topics ({@code est.send()}), called only from step 15 (LOCALIZATION.md 12.2 and 16;
     * M3 G3). The live port sends only with competition mode off (R704); the estimator itself is pure math that
     * {@code QbLocalizer} drives in step 5. The default does nothing ({@link #NONE}, and ports that do not publish).
     */
    default void estimator(KineticPoseEstimator est) {
    }

    /**
     * A mechanism controller for a subsystem (KINETIC-PLAN.md 11.1; M5-PLAN.md G22), made once at construction, never
     * per loop. The live port returns {@code Kinetic.mechanismControl(name, type)}, cached per name in Kinetic's registry
     * so the app's mechanism and tuning pages find it; this default (tests, replay, and the batch sim) returns a plain,
     * uncached {@code new KineticMechanismControl(name, type)}, whose control math is the same. Never null.
     */
    default KineticMechanismControl mechanismControl(String name, KineticMechanismControl.Type type) {
        return new KineticMechanismControl(name, type);
    }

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
