package org.firstinspires.ftc.teamcode.perception;

/**
 * The webcam's pinhole model and mount (AUTONOMY.md 5; lane B): pixel to a horizontal field plane and back, with the
 * robot pose at the frame's capture time. The mount pose comes from the generated config (CAD values never appear in
 * this file); intrinsics are [VERIFY] until FieldLab FL-VIS-1. SKELETON: lane B fills in the math. Pure, allocation-free.
 */
public final class CameraModel {
    private final double fxPx;
    private final double fyPx;
    private final double cxPx;
    private final double cyPx;
    private final double mountXM;
    private final double mountYM;
    private final double mountZM;
    private final double pitchDownRad;
    private final double yawRad;

    /** Intrinsics (px) and the mount in the robot frame (m, +x forward, +y left, +z up; pitch down positive). */
    public CameraModel(double fxPx, double fyPx, double cxPx, double cyPx, double mountXM, double mountYM, double mountZM,
                       double pitchDownRad, double yawRad) {
        this.fxPx = fxPx;
        this.fyPx = fyPx;
        this.cxPx = cxPx;
        this.cyPx = cyPx;
        this.mountXM = mountXM;
        this.mountYM = mountYM;
        this.mountZM = mountZM;
        this.pitchDownRad = pitchDownRad;
        this.yawRad = yawRad;
    }

    /**
     * The field point (x, y m) where the ray through pixel (u, v) meets the plane z = {@code planeZM}, for the robot at
     * (x, y, heading). False (and {@code outXY} untouched) when the ray does not hit the plane ahead of the camera.
     */
    public boolean pixelToFloor(double uPx, double vPx, double planeZM, double robotXM, double robotYM,
                                double robotHeadingRad, double[] outXY) {
        return false; // lane B
    }

    /** The pixel (u, v) of field point (x, y, z) for the robot at (x, y, heading); false when behind the camera. */
    public boolean floorToPixel(double xM, double yM, double zM, double robotXM, double robotYM, double robotHeadingRad,
                                double[] outUV) {
        return false; // lane B
    }

    public double fxPx() {
        return fxPx;
    }

    public double fyPx() {
        return fyPx;
    }

    public double cxPx() {
        return cxPx;
    }

    public double cyPx() {
        return cyPx;
    }

    public double mountXM() {
        return mountXM;
    }

    public double mountYM() {
        return mountYM;
    }

    public double mountZM() {
        return mountZM;
    }

    public double pitchDownRad() {
        return pitchDownRad;
    }

    public double yawRad() {
        return yawRad;
    }
}
