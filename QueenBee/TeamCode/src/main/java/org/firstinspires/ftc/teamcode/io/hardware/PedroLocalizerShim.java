package org.firstinspires.ftc.teamcode.io.hardware;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * Pedro's localizer, fed from Queen Bee's own pose (ARCHITECTURE.md 6.4, M1-PLAN.md 5.2). It reads no hardware: each
 * loop, before {@code follower.update(dt)}, {@code drive/PedroBridge} copies the pose view of {@code RobotState} (frame
 * F, meters, radians, field-frame velocity) in with {@link #set}; Pedro then reads it back in inches (frame "pedro",
 * {@link FieldFrames}).
 *
 * <p>The start pose lives in the odometry offset of {@code localization/OdometryOnlyPose}, never in a device write
 * ("reset once, never write", LOCALIZATION.md 6.1). So {@link #setPose} and {@link #reset} touch no device: they only
 * record the request ({@link #poseRequests}, {@link #resetRequests}) so a test and the log can see that Pedro asked.
 * Pedro's own {@code PinpointLocalizer} (its INIT zero and 500 ms sleep, AUTO-SPIN C1) is never built.
 *
 * <p>Allocation: one {@link MotionState} (with its pose and velocity) per {@link #update}, inside Pedro's allowance
 * ({@code pedro-alloc.json}, TEST-PLAN.md 3.6), and only when the pose changed.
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

    /** Pedro called {@link #setPose} this many times (recorded, never sent to a device). */
    public int poseRequests;
    /** Pedro called {@link #reset} this many times (recorded, never sent to a device). */
    public int resetRequests;
    /** The last pose Pedro asked for, inches and radians (frame "pedro"); NaN until asked. */
    public double requestedXIn = Double.NaN;
    /** See {@link #requestedXIn}. */
    public double requestedYIn = Double.NaN;
    /** See {@link #requestedXIn}. */
    public double requestedHeadingRad = Double.NaN;

    /**
     * Copies Queen Bee's pose view in (frame F, SI). Called once per loop by {@code PedroBridge} before the follower runs.
     *
     * @param vxMps field-frame velocity along +x, m/s
     * @param vyMps field-frame velocity along +y, m/s
     */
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

    /** Records the request only; the device is never written (see the class note). */
    @Override
    public void setPose(Pose pose) {
        poseRequests++;
        requestedXIn = pose.x();
        requestedYIn = pose.y();
        requestedHeadingRad = pose.heading();
    }

    @Override
    public MotionState state() {
        return state;
    }

    /** Builds Pedro's view from the values {@link #set} copied in. Reads no hardware. */
    @Override
    public void update() {
        if (dirty) {
            state = MotionState.ofVelocity(
                    new Pose(FieldFrames.toInches(xM), FieldFrames.toInches(yM), headingRad),
                    new Velocity(FieldFrames.toInches(vxMps), FieldFrames.toInches(vyMps), omegaRadPerS));
            dirty = false;
        }
    }

    /** Records the request only; the device is never reset from here (see the class note). */
    @Override
    public void reset() {
        resetRequests++;
    }
}
