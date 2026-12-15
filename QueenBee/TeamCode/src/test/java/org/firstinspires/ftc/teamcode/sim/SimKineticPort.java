package org.firstinspires.ftc.teamcode.sim;

import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticPoseEstimator;

import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.core.KineticPort;

/**
 * A {@link KineticPort} for batch sim runs (ARCHITECTURE.md 19): counts every call and keeps the last pose, so tests can
 * check {@code Field/Truth} and the Pedro adapter rate without a Kinetic server. Unlike {@code core/CountingKineticPort}
 * (which records every call in lists), it allocates nothing per loop, so long runs stay flat.
 */
public final class SimKineticPort implements KineticPort {
    public long loops;
    public long inputsCalls;
    public long poseCalls;
    public long truthPoses;
    public long pedroAdapterCalls;
    /** Estimator publish calls (step 15; never sent in a batch sim). */
    public long estimatorCalls;
    /** Mechanism controllers made (once each at construction, never per loop). */
    public long mechanismControlCalls;
    public String lastPoseTopic = "";
    public String lastPoseFrame = "";
    public double lastTruthX;
    public double lastTruthY;
    public double lastTruthHeading;
    private boolean competition;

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
        loops++;
    }

    @Override
    public void inputs(String group, Object inputs) {
        inputsCalls++;
    }

    @Override
    public void pose(String topic, double xM, double yM, double headingRad, String frame) {
        poseCalls++;
        lastPoseTopic = topic;
        lastPoseFrame = frame;
        if (MatchRunner.TRUTH_TOPIC.equals(topic)) {
            truthPoses++;
            lastTruthX = xM;
            lastTruthY = yM;
            lastTruthHeading = headingRad;
        }
    }

    @Override
    public void competitionMode(boolean on) {
        competition = on;
    }

    @Override
    public boolean isCompetitionMode() {
        return competition;
    }

    @Override
    public void estimator(KineticPoseEstimator est) {
        estimatorCalls++;
    }

    @Override
    public void pedroAdapter(Object follower) {
        pedroAdapterCalls++;
    }

    /** A plain controller (the same control math as the live one, not registered with Kinetic). */
    @Override
    public KineticMechanismControl mechanismControl(String name, KineticMechanismControl.Type type) {
        mechanismControlCalls++;
        return new KineticMechanismControl(name, type);
    }
}
