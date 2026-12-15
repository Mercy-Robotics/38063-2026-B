package org.firstinspires.ftc.teamcode.kinetic;

import com.kinetic.Kinetic;
import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticPoseEstimator;
import com.kinetic.adapt.KineticAdapters;

import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * The real {@link KineticPort} (ARCHITECTURE.md 6.3; M1-PLAN.md section 4): the only door from {@code Robot} to the
 * public {@code com.kinetic} API. Positions arrive in meters and leave in inches (Kinetic's unit). Every call is in a
 * catch-all: Kinetic is optional and never stops the loop. Holds no static state (the competition flag lives in Kinetic).
 */
public final class KineticPortLive implements KineticPort {
    /** Pedro's pose topic and path topic for the adapter (KINETIC-PLAN.md 12: {@code Field/Robot} stays the fused pose). */
    static final String PEDRO_POSE = "Pedro";
    static final String PEDRO_PATH = "Path";

    /** False: the OpMode shell calls {@code Kinetic.loop()} itself as its last statement, so step 16 does not. */
    private final boolean robotLoops;

    /** {@code Robot}'s step 16 calls {@code Kinetic.loop()} (tests, tools). */
    public KineticPortLive() {
        this(true);
    }

    /** {@code robotLoops} false: a match OpMode shell calls {@code Kinetic.loop()} last in its own {@code loop()}. */
    public KineticPortLive(boolean robotLoops) {
        this.robotLoops = robotLoops;
    }

    @Override
    public void setupOnce() {
        KineticSetup.once();
    }

    @Override
    public void forOpMode(Clock loopClock) {
        KineticSetup.forOpMode(loopClock);
    }

    @Override
    public void afterOpMode() {
        KineticSetup.afterOpMode();
    }

    @Override
    public void loop() {
        if (!robotLoops) {
            return;
        }
        try {
            Kinetic.loop();
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

    @Override
    public void inputs(String group, Object inputs) {
        try {
            Kinetic.inputs(group, inputs);
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

    @Override
    public void pose(String topic, double xM, double yM, double headingRad, String frame) {
        try {
            Kinetic.pose(topic, FieldFrames.toInches(xM), FieldFrames.toInches(yM), headingRad, frame);
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

    @Override
    public void competitionMode(boolean on) {
        try {
            Kinetic.competitionMode(on);
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

    @Override
    public boolean isCompetitionMode() {
        try {
            return Kinetic.isCompetitionMode();
        } catch (Throwable t) {
            return false;
        }
    }

    @Override
    public void estimator(KineticPoseEstimator est) {
        if (est == null) {
            return;
        }
        try {
            if (!Kinetic.isCompetitionMode()) {
                est.send(); // R704: nothing is published in competition mode (send() also checks, as a backstop)
            }
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

    /**
     * {@code Kinetic.mechanismControl}: cached per name, so the app's mechanism and tuning pages find the controller
     * (KINETIC-PLAN.md 11.1). If Kinetic fails, a plain controller (the same control math, not registered).
     */
    @Override
    public KineticMechanismControl mechanismControl(String name, KineticMechanismControl.Type type) {
        try {
            KineticMechanismControl c = Kinetic.mechanismControl(name, type);
            if (c != null) {
                return c;
            }
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
        return new KineticMechanismControl(name, type);
    }

    @Override
    public void pedroAdapter(Object follower) {
        if (follower == null) {
            return;
        }
        try {
            KineticAdapters.pedro(follower, PEDRO_POSE, PEDRO_PATH);
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }
}
