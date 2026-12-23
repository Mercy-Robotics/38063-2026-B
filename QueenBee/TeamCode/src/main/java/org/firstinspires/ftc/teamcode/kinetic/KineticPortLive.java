package org.firstinspires.ftc.teamcode.kinetic;

import com.kinetic.Kinetic;
import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticPoseEstimator;
import com.kinetic.adapt.KineticAdapters;

import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/** The live {@link KineticPort}. Every call is caught: Kinetic is optional and never stops the loop. */
public final class KineticPortLive implements KineticPort {
    /** Pedro's pose and path topics; {@code Field/Robot} is the localizer's pose. */
    static final String PEDRO_POSE = "Pedro";
    static final String PEDRO_PATH = "Path";

    private final boolean robotLoops;

    /** {@code Robot} calls {@code Kinetic.loop()} as its last step. */
    public KineticPortLive() {
        this(true);
    }

    /** {@code robotLoops} false: the OpMode calls {@code Kinetic.loop()} itself, last. */
    public KineticPortLive(boolean robotLoops) {
        this.robotLoops = robotLoops;
    }

    private static void safely(Runnable call) {
        try {
            call.run();
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

    @Override
    public boolean live() {
        return true;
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
        if (robotLoops) {
            safely(Kinetic::loop);
        }
    }

    // The per-loop calls below keep their own try blocks: a capturing lambda would allocate every loop.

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
        safely(() -> Kinetic.competitionMode(on));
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
        try {
            if (est != null && !Kinetic.isCompetitionMode()) {
                est.send();
            }
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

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
        if (follower != null) {
            safely(() -> KineticAdapters.pedro(follower, PEDRO_POSE, PEDRO_PATH));
        }
    }
}
