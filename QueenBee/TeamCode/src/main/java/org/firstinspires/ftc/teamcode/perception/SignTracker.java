package org.firstinspires.ftc.teamcode.perception;

import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.world.TrackKind;

/**
 * ROBOT SIGN boxes to robot evidence (AUTONOMY.md 4.2; R401 to R403 guarantee a red or blue rectangle at least
 * 6.5 x 2.5 in on two faces). A sign's color against our alliance makes it PARTNER or OPPONENT. A sign over a free-space
 * obstacle cluster names that cluster's kind; a sign with no cluster under it becomes a rough observation of its own,
 * ranged from its width (signs are at least 6.5 in wide; a nominal width is assumed [est]). Pure, allocation-free.
 */
public final class SignTracker {
    /** Nominal sign width for ranging (m): above the 6.5 in minimum, typical of printed signs [est]. */
    public static final double NOMINAL_WIDTH_M = 0.20;
    /** Sigma of a range-from-width observation (m). */
    public static final double WIDTH_RANGE_SIGMA_M = 0.45;
    /** A sign farther than this is ignored. */
    public static final double MAX_RANGE_M = 3.0;

    private final CameraModel camera;
    private int lastKinds;

    public SignTracker(CameraModel camera) {
        this.camera = camera;
    }

    /**
     * Applies one frame's signs to {@code free}'s observations (after {@link FreeSpace#scan}). {@code red} is our
     * alliance. Returns the number of signs used.
     */
    public int apply(WebcamInputs f, FreeSpace free, boolean red, double rx, double ry, double cosH, double sinH) {
        int used = 0;
        int count = Math.min(Math.max(f.signCount, 0), WebcamInputs.MAX_SIGNS);
        for (int k = 0; k < count; k++) {
            int color = f.signColor[k];
            if (color != WebcamInputs.CLASS_NECTAR_RED && color != WebcamInputs.CLASS_NECTAR_BLUE) {
                continue;
            }
            boolean signRed = color == WebcamInputs.CLASS_NECTAR_RED;
            int kind = signRed == red ? TrackKind.PARTNER.ordinal() : TrackKind.OPPONENT.ordinal();
            int bin = (int) Math.floor(f.signX[k] * FreeSpace.BINS / CameraModel.WIDTH_PX);
            bin = Math.max(0, Math.min(FreeSpace.BINS - 1, bin));
            int obs = free.observationAtBin(bin);
            if (obs >= 0) {
                free.setObservationKind(obs, kind);
                used++;
                continue;
            }
            double w = f.signW[k];
            if (w < 2.0) {
                continue;
            }
            // Range along the optical axis from the width, then along the ray through the sign's column.
            double depth = camera.fxPx() * NOMINAL_WIDTH_M / w;
            if (depth > MAX_RANGE_M) {
                continue;
            }
            double a = (f.signX[k] - camera.cxPx()) / camera.fxPx();
            double yaw = camera.yawRad();
            double cy = StrictMath.cos(yaw);
            double sy = StrictMath.sin(yaw);
            double cp = StrictMath.cos(camera.pitchDownRad());
            // Horizontal part of the ray through the sign's column (image center row): cp f_h plus a times right.
            double hx = cp * cy + a * sy;
            double hy = cp * sy - a * cy;
            double len = Math.sqrt(hx * hx + hy * hy);
            // A sign near lens height lies on a nearly level ray, so its depth along the pitched axis is dist cos(pitch).
            double dist = depth / Math.max(0.2, cp);
            double px = camera.mountXM() + dist * hx / len;
            double py = camera.mountYM() + dist * hy / len;
            double fx = rx + cosH * px - sinH * py;
            double fy = ry + sinH * px + cosH * py;
            if (!StaticMap.insideField(fx, fy, 0.1)) {
                continue;
            }
            if (free.addObservation(fx, fy, WIDTH_RANGE_SIGMA_M, kind, bin)) {
                used++;
            }
        }
        lastKinds = used;
        return used;
    }

    /** Signs used in the last frame. */
    public int lastUsed() {
        return lastKinds;
    }
}
