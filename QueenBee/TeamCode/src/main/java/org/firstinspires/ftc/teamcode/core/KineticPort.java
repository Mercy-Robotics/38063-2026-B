package org.firstinspires.ftc.teamcode.core;

import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticPoseEstimator;

/**
 * The only door from {@code Robot} to {@code com.kinetic}. The live one is {@code kinetic/KineticPortLive}; tests and the
 * sim use fakes. No call throws, and in competition mode nothing is published (R704).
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
     * A mechanism controller, made once at construction. The live port registers it so the app's pages find it; this
     * default returns a plain one with the same control math. Never null.
     */
    default KineticMechanismControl mechanismControl(String name, KineticMechanismControl.Type type) {
        return new KineticMechanismControl(name, type);
    }
}
