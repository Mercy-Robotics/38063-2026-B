package org.firstinspires.ftc.teamcode.io.hardware;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * Pedro's localizer, fed from Queen Bee's own pose (frame F, SI) and read back in inches. The start pose lives in the
 * odometry offset, never in a device write, so {@link #setPose} and {@link #reset} only count that Pedro asked.
 * Allocates one {@link MotionState} per {@link #update}, and only when the pose changed.
 */
public final class PedroLocalizerShim implements Localizer {
    private double xM;
    private double yM;
    private double headingRad;
    private double vxMps;
    private double vyMps;
    private double omegaRadPerS;
    private boolean dirty = true;
    private MotionState state = MotionState.zero();

    /** Pedro's requests, counted and never sent to a device. */
    public int poseRequests;
    public int resetRequests;

    /** Copies the pose view in, once per loop before the follower runs; the velocity is field-frame. */
    public void set(double xM, double yM, double headingRad, double vxMps, double vyMps, double omegaRadPerS) {
        if (xM != this.xM || yM != this.yM || headingRad != this.headingRad || vxMps != this.vxMps
                || vyMps != this.vyMps || omegaRadPerS != this.omegaRadPerS) {
            this.xM = xM;
            this.yM = yM;
            this.headingRad = headingRad;
            this.vxMps = vxMps;
            this.vyMps = vyMps;
            this.omegaRadPerS = omegaRadPerS;
            dirty = true;
        }
    }

    @Override
    public void setPose(Pose pose) {
        poseRequests++;
    }

    @Override
    public MotionState state() {
        return state;
    }

    @Override
    public void update() {
        if (dirty) {
            state = MotionState.ofVelocity(
                    new Pose(FieldFrames.toInches(xM), FieldFrames.toInches(yM), headingRad),
                    new Velocity(FieldFrames.toInches(vxMps), FieldFrames.toInches(vyMps), omegaRadPerS));
            dirty = false;
        }
    }

    @Override
    public void reset() {
        resetRequests++;
    }
}
