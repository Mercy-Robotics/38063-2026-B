package org.firstinspires.ftc.teamcode.core;

import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticPoseEstimator;

/**
 * The only door from {@code Robot} to {@code com.kinetic}. Every call must be no-throw and, in competition mode, a no-
 * op apart from {@link #competitionMode} and {@link #loop}.
 */
public interface KineticPort {
    KineticPort NONE = new KineticPort() {
    };

    /** Once per app process. */
    default void setupOnce() {
    }

    /** At OpMode start: Kinetic's command clock follows the loop clock. */
    default void forOpMode(Clock loopClock) {
    }

    /** At OpMode stop: the command clock is cleared. */
    default void afterOpMode() {
    }

    /** Once per loop, last. */
    default void loop() {
    }

    /** Publishes every public instance field of {@code inputs} under {@code group}. */
    default void inputs(String group, Object inputs) {
    }

    /** {@code frame} is "pedro" or "ftc"; meters and radians. */
    default void pose(String topic, double xM, double yM, double headingRad, String frame) {
    }

    default void competitionMode(boolean on) {
    }

    default boolean isCompetitionMode() {
        return false;
    }

    /** True when {@code Dashboard} may call Kinetic directly (never a sim or test port). */
    default boolean live() {
        return false;
    }

    /** Publishes a Pedro follower's pose, target, and path. */
    default void pedroAdapter(Object follower) {
    }

    default void estimator(KineticPoseEstimator est) {
    }

    /**
     * A controller made once at construction. The live port returns Kinetic's registered one, so its tuning pages find
     * it; the control math is the same. Never null.
     */
    default KineticMechanismControl mechanismControl(String name, KineticMechanismControl.Type type) {
        return new KineticMechanismControl(name, type);
    }
}
