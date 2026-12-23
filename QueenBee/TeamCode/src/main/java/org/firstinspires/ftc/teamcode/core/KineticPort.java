package org.firstinspires.ftc.teamcode.core;

import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticPoseEstimator;

/**
 * The only door from {@code Robot} to {@code com.kinetic} (it was named {@code KineticHooks} in
 * earlier drafts). Pure: the real one is {@code kinetic/KineticPortLive} (HARDWARE), tests use a counting fake
 * ({@code core/CountingKineticPort}), and batch sims count what would have been published. Every call must be no-throw
 * and, in competition mode, a no-op apart from {@link #competitionMode} and {@link #loop} (Kinetic's own check).
 */
public interface KineticPort {
    /** A port that does nothing (no Kinetic). */
    KineticPort NONE = new KineticPort() {
    };

    /** Once per app process: tunables, field frame, extents, and the tunable listener. */
    default void setupOnce() {
    }

    /** At OpMode start: Kinetic's command clock follows the loop clock. */
    default void forOpMode(Clock loopClock) {
    }

    /** At OpMode stop: the command clock is cleared. */
    default void afterOpMode() {
    }

    /** {@code Kinetic.loop()}: once per loop, last. */
    default void loop() {
    }

    /** Publishes every public instance field of {@code inputs} under {@code group}. */
    default void inputs(String group, Object inputs) {
    }

    /** A pose topic, given in meters and radians; {@code frame} is "pedro" or "ftc". */
    default void pose(String topic, double xM, double yM, double headingRad, String frame) {
    }

    default void competitionMode(boolean on) {
    }

    default boolean isCompetitionMode() {
        return false;
    }

    /** True when {@code telemetry/Dashboard} may call Kinetic directly (the robot; never a sim or test port). */
    default boolean live() {
        return false;
    }

    /** Publishes a Pedro follower's pose, target, and path; {@code PedroBridge} calls it at 10 Hz. */
    default void pedroAdapter(Object follower) {
    }

    /** Publishes the pose estimator's topics. */
    default void estimator(KineticPoseEstimator est) {
    }

    /**
     * A mechanism controller for a subsystem, made once at construction, never
     * per loop. The live port returns {@code Kinetic.mechanismControl(name, type)}, cached per name in Kinetic's registry
     * so the app's mechanism and tuning pages find it; this default (tests, replay, and the batch sim) returns a plain,
     * uncached {@code new KineticMechanismControl(name, type)}, whose control math is the same. Never null.
     */
    default KineticMechanismControl mechanismControl(String name, KineticMechanismControl.Type type) {
        return new KineticMechanismControl(name, type);
    }
}
