package org.firstinspires.ftc.teamcode.perception;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The webcam's pinhole model and mount: pixel to a horizontal field plane and back, with the robot pose at the frame's
 * capture time.
 * <p>
 * Robot frame: +x forward, +y left, +z up (m). The camera looks along {@code f}; image u grows along {@code r} (right),
 * v along {@code d} (down). Methods ending in {@code Cs} take the heading's cosine and sine.
 */
public final class CameraModel {
    /** Image size the intrinsics are for (VisionPortal at 320 x 240). */
    public static final int WIDTH_PX = 320;
    public static final int HEIGHT_PX = 240;

    private final int widthPx;
    private final int heightPx;
    private final double fxPx;
    private final double fyPx;
    private final double cxPx;
    private final double cyPx;
    private final double mountXM;
    private final double mountYM;
    private final double mountZM;
    private final double pitchDownRad;
    private final double yawRad;
    // camera axes in the robot frame
    private final double fX;
    private final double fY;
    private final double fZ;
    private final double rX;
    private final double rY;
    private final double dX;
    private final double dY;
    private final double dZ;

    /** Intrinsics (px) and the mount in the robot frame (m, +x forward, +y left, +z up; pitch down positive). */
    public CameraModel(double fxPx, double fyPx, double cxPx, double cyPx, double mountXM, double mountYM, double mountZM,
                       double pitchDownRad, double yawRad) {
        this(WIDTH_PX, HEIGHT_PX, fxPx, fyPx, cxPx, cyPx, mountXM, mountYM, mountZM, pitchDownRad, yawRad);
    }

    /** As above, for an image of another size. */
    public CameraModel(int widthPx, int heightPx, double fxPx, double fyPx, double cxPx, double cyPx, double mountXM,
                       double mountYM, double mountZM, double pitchDownRad, double yawRad) {
        this.widthPx = widthPx;
        this.heightPx = heightPx;
        this.fxPx = fxPx;
        this.fyPx = fyPx;
        this.cxPx = cxPx;
        this.cyPx = cyPx;
        this.mountXM = mountXM;
        this.mountYM = mountYM;
        this.mountZM = mountZM;
        this.pitchDownRad = pitchDownRad;
        this.yawRad = yawRad;
        double cp = StrictMath.cos(pitchDownRad);
        double sp = StrictMath.sin(pitchDownRad);
        double cy = StrictMath.cos(yawRad);
        double sy = StrictMath.sin(yawRad);
        fX = cp * cy;
        fY = cp * sy;
        fZ = -sp;
        rX = sy;
        rY = -cy;
        dX = -sp * cy;
        dY = -sp * sy;
        dZ = -cp;
    }

    /** The configured mount with the C270's nominal 45 x 35 deg intrinsics. */
    public static CameraModel fromConfig() {
        double fx = 386.3; // VERIFY
        double fy = 380.6; // VERIFY
        double cx = 160.0; // VERIFY
        double cy = 120.0; // VERIFY
        // QbConfig pitch is negative nose down
        return new CameraModel(fx, fy, cx, cy, QbConfig.Webcam.CENTER_X_M, QbConfig.Webcam.CENTER_Y_M,
                QbConfig.Webcam.CENTER_Z_M, -QbConfig.Webcam.PITCH_RAD, QbConfig.Webcam.YAW_RAD);
    }

    /** The configured rear webcam: 480 x 640 upright, with the FTC SDK's C270 calibration. */
    public static CameraModel rearFromConfig() {
        double f = 822.3; // VERIFY
        return new CameraModel(480, 640, f, f, 240.0, 320.0, QbConfig.RearWebcam.CENTER_X_M,
                QbConfig.RearWebcam.CENTER_Y_M, QbConfig.RearWebcam.CENTER_Z_M, -QbConfig.RearWebcam.PITCH_RAD,
                QbConfig.RearWebcam.YAW_RAD);
    }

    /** The configured camera at another pitch. */
    public static CameraModel fromConfigAtPitch(double pitchDownRad) {
        CameraModel c = fromConfig();
        return new CameraModel(c.fxPx, c.fyPx, c.cxPx, c.cyPx, c.mountXM, c.mountYM, c.mountZM, pitchDownRad, c.yawRad);
    }

    /**
     * The field point (x, y m) where the ray through pixel (u, v) meets the plane z = {@code planeZM}, for the robot at
     * (x, y, heading). False (and {@code outXY} untouched) when the ray does not hit the plane ahead of the camera.
     */
    public boolean pixelToFloor(double uPx, double vPx, double planeZM, double robotXM, double robotYM,
                                double robotHeadingRad, double[] outXY) {
        return pixelToFloorCs(uPx, vPx, planeZM, robotXM, robotYM, StrictMath.cos(robotHeadingRad),
                StrictMath.sin(robotHeadingRad), outXY);
    }

    public boolean pixelToFloorCs(double uPx, double vPx, double planeZM, double robotXM, double robotYM, double cosH,
                                  double sinH, double[] outXY) {
        double a = (uPx - cxPx) / fxPx;
        double b = (vPx - cyPx) / fyPx;
        double rxR = fX + a * rX + b * dX;
        double ryR = fY + a * rY + b * dY;
        double rz = fZ + b * dZ;
        double dz = planeZM - mountZM;
        if (rz * dz <= 0.0 || Math.abs(rz) < 1e-9) {
            return false; // parallel, or the plane is behind the ray
        }
        double t = dz / rz;
        double px = mountXM + t * rxR;
        double py = mountYM + t * ryR;
        outXY[0] = robotXM + cosH * px - sinH * py;
        outXY[1] = robotYM + sinH * px + cosH * py;
        return true;
    }

    /** The pixel (u, v) of field point (x, y, z) for the robot at (x, y, heading); false when behind the camera. */
    public boolean floorToPixel(double xM, double yM, double zM, double robotXM, double robotYM, double robotHeadingRad,
                                double[] outUV) {
        return floorToPixelCs(xM, yM, zM, robotXM, robotYM, StrictMath.cos(robotHeadingRad),
                StrictMath.sin(robotHeadingRad), outUV);
    }

    public boolean floorToPixelCs(double xM, double yM, double zM, double robotXM, double robotYM, double cosH,
                                  double sinH, double[] outUV) {
        double ex = xM - robotXM;
        double ey = yM - robotYM;
        double qx = cosH * ex + sinH * ey - mountXM;
        double qy = -sinH * ex + cosH * ey - mountYM;
        double qz = zM - mountZM;
        double zf = qx * fX + qy * fY + qz * fZ;
        if (zf <= 1e-6) {
            return false;
        }
        outUV[0] = cxPx + fxPx * (qx * rX + qy * rY) / zf;
        outUV[1] = cyPx + fyPx * (qx * dX + qy * dY + qz * dZ) / zf;
        return true;
    }

    /** Distance along the optical axis (m) of field point (x, y, z): the depth that sets its size in pixels. */
    public double depthCs(double xM, double yM, double zM, double robotXM, double robotYM, double cosH, double sinH) {
        double ex = xM - robotXM;
        double ey = yM - robotYM;
        double qx = cosH * ex + sinH * ey - mountXM;
        double qy = -sinH * ex + cosH * ey - mountYM;
        double qz = zM - mountZM;
        return qx * fX + qy * fY + qz * fZ;
    }

    /** The image row of the horizon (rays above it never reach the floor); may lie outside the image. */
    public double horizonRowPx() {
        // r has no z part, so the horizon row is the same for every column: fZ + b dZ = 0.
        return cyPx - fyPx * fZ / dZ;
    }

    /**
     * The diameter (px) of a ball of {@code diameterM} resting on the floor with its center on image row {@code vPx},
     * center column; 0 above the horizon.
     */
    public double expectedDiameterPx(double vPx, double diameterM) {
        double b = (vPx - cyPx) / fyPx;
        double rz = fZ + b * dZ;
        double dz = diameterM / 2.0 - mountZM;
        if (rz * dz <= 0.0 || Math.abs(rz) < 1e-9) {
            return 0.0;
        }
        double t = dz / rz;
        double qx = t * (fX + b * dX);
        double qy = t * (fY + b * dY);
        double qz = t * rz;
        double depth = qx * fX + qy * fY + qz * fZ;
        return depth > 1e-6 ? fxPx * diameterM / depth : 0.0;
    }

    /** Ground range (m) from the lens to the point where row {@code vPx} (image center column) meets plane z. */
    public double groundRangeAtRow(double vPx, double planeZM) {
        double b = (vPx - cyPx) / fyPx;
        double rz = fZ + b * dZ;
        double dz = planeZM - mountZM;
        if (rz * dz <= 0.0 || Math.abs(rz) < 1e-9) {
            return Double.POSITIVE_INFINITY;
        }
        double t = dz / rz;
        double hx = t * (fX + b * dX);
        double hy = t * (fY + b * dY);
        return Math.sqrt(hx * hx + hy * hy);
    }

    /** The lens position in the field (x, y) for the robot at (x, y) with heading cosine and sine. */
    public void lensCs(double robotXM, double robotYM, double cosH, double sinH, double[] outXY) {
        outXY[0] = robotXM + cosH * mountXM - sinH * mountYM;
        outXY[1] = robotYM + sinH * mountXM + cosH * mountYM;
    }

    /** True when pixel (u, v) lies inside the image with {@code marginPx} to spare. */
    public static boolean inImage(double uPx, double vPx, double marginPx) {
        return uPx >= marginPx && uPx <= WIDTH_PX - 1 - marginPx && vPx >= marginPx && vPx <= HEIGHT_PX - 1 - marginPx;
    }

    /** As {@link #inImage}, for this camera's image. */
    public boolean sees(double uPx, double vPx, double marginPx) {
        return uPx >= marginPx && uPx <= widthPx - 1 - marginPx && vPx >= marginPx && vPx <= heightPx - 1 - marginPx;
    }

    public int widthPx() {
        return widthPx;
    }

    public int heightPx() {
        return heightPx;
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
