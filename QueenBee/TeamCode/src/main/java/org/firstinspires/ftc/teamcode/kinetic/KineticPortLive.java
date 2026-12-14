package org.firstinspires.ftc.teamcode.kinetic;

import com.kinetic.Kinetic;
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
