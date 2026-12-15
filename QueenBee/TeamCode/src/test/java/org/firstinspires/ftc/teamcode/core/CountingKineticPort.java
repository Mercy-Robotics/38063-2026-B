package org.firstinspires.ftc.teamcode.core;

import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticPoseEstimator;

import java.util.ArrayList;
import java.util.List;

/** A {@link KineticPort} that counts and records every call (UpdateOrderTest, PublisherTest, batch sims). */
public final class CountingKineticPort implements KineticPort {
    public final List<String> calls = new ArrayList<>();
    public final List<String> inputGroups = new ArrayList<>();
    public final List<Object> inputObjects = new ArrayList<>();
    public int setupOnce;
    public int forOpMode;
    public int afterOpMode;
    public int loops;
    public int poses;
    /** {@link #estimator} calls (EstimatorPublishTest: only from step 15). */
    public int estimators;
    public KineticPoseEstimator lastEstimator;
    public boolean competition;
    public Clock clock;
    public Object follower;
    public String lastPoseTopic;
    public String lastPoseFrame;
    public RuntimeException throwOnLoop;
    /** {@link #mechanismControl} calls (made once at construction, never per loop). */
    public int mechanismControls;

    @Override
    public void setupOnce() {
        setupOnce++;
        calls.add("setupOnce");
    }

    @Override
    public void forOpMode(Clock loopClock) {
        forOpMode++;
        clock = loopClock;
        calls.add("forOpMode");
    }

    @Override
    public void afterOpMode() {
        afterOpMode++;
        clock = null;
        calls.add("afterOpMode");
    }

    @Override
    public void loop() {
        loops++;
        calls.add("loop");
        if (throwOnLoop != null) {
            throw throwOnLoop;
        }
    }

    @Override
    public void inputs(String group, Object inputs) {
        inputGroups.add(group);
        inputObjects.add(inputs);
        calls.add("inputs " + group);
    }

    @Override
    public void pose(String topic, double xM, double yM, double headingRad, String frame) {
        poses++;
        lastPoseTopic = topic;
        lastPoseFrame = frame;
        calls.add("pose " + topic);
    }

    @Override
    public void competitionMode(boolean on) {
        competition = on;
        calls.add("competitionMode " + on);
    }

    @Override
    public boolean isCompetitionMode() {
        return competition;
    }

    @Override
    public void estimator(KineticPoseEstimator est) {
        estimators++;
        lastEstimator = est;
        calls.add("estimator");
    }

    @Override
    public void pedroAdapter(Object f) {
        follower = f;
        calls.add("pedroAdapter");
    }

    /** A plain controller (the same control math as the live one, not registered with Kinetic). */
    @Override
    public KineticMechanismControl mechanismControl(String name, KineticMechanismControl.Type type) {
        mechanismControls++;
        calls.add("mechanismControl " + name);
        return new KineticMechanismControl(name, type);
    }
}
