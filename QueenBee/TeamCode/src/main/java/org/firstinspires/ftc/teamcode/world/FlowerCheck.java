package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.perception.StaticMap;

/** Asks the webcam to count the yellow pixels on a FLOWER's staged column, and turns the count into a belief update. */
final class FlowerCheck {
    /** Check ranges from the lens (m). */
    private static final double MIN_M = 0.5;
    private static final double MAX_M = 2.0;
    /** The box was asked for a loop or two before: turning slower than this (rad/s), it still covers the column. */
    private static final double MAX_TURN_RAD_S = 0.35;
    /** Share of each staged POLLEN the pipes leave visible. */
    private static final double VISIBLE_SHARE = 0.6; // MEASURE

    /** From the axis to past the pipes' outer faces (m). */
    private static final double HALF_M = 0.057;
    /** The pipes beside the POLLEN, both together: their width (m), and the share of them a readable frame shows. */
    private static final double PIPES_WIDE_M = 0.053;
    private static final double MIN_PIPES = 0.7; // MEASURE
    /** The pipes start above the ring, the official model (m): a view of the opening below it alone cannot be judged. */
    private static final double PIPES_FROM_M = 0.108;

    private final CameraModel camera;
    private final FlowerBelief flowers;
    private final double[] uv = new double[2];
    private final double[] lens = new double[2];
    /** Center x, y, width, height (px). */
    private final double[] box = new double[4];

    FlowerCheck(CameraModel camera, FlowerBelief flowers) {
        this.camera = camera;
        this.flowers = flowers;
    }

    /**
     * Uses a frame's FLOWER count. The column drains from the bottom, so fewer balls than slots in view is an exact
     * count, and as many is "at least that many". The slots are recomputed at the capture pose, never taken from the
     * request, so replay gives the same result.
     */
    void read(WebcamInputs w, double rx, double ry, double cosH, double sinH, double omegaRadPerS, double stampS) {
        int key = w.flowerKey;
        if (key < 0 || key >= StaticMap.FLOWER_COUNT || Math.abs(omegaRadPerS) > MAX_TURN_RAD_S) {
            return;
        }
        int slots = columnBox(key, rx, ry, cosH, sinH);
        if (slots <= 0) {
            return;
        }
        double depth = camera.depthCs(StaticMap.flowerX(key), StaticMap.flowerY(key),
                FieldConfig.PIECE_POLLEN_DIAMETER_M, rx, ry, cosH, sinH);
        if (depth <= 1e-3) {
            return;
        }
        double top = StaticMap.flowerSlotBottomZ(slots);
        double pipes = (top - PIPES_FROM_M) / (top - StaticMap.flowerSlotBottomZ(0));
        double pipesPx = MIN_PIPES * PIPES_WIDE_M * camera.fxPx() / depth * box[3] * pipes;
        if (pipes <= 0.0 || w.flowerColumnPx - w.flowerYellowPx < pipesPx) {
            return; // too dark, or something is in front: nothing yellow does not mean empty
        }
        double dPx = camera.fxPx() * FieldConfig.PIECE_POLLEN_DIAMETER_M / depth;
        double perBall = Math.max(1.0, VISIBLE_SHARE * Math.PI / 4.0 * dPx * dPx);
        int count = Math.max(0, Math.min(slots, (int) Math.round(w.flowerYellowPx / perBall)));
        int rel = flowers.relativeIndex(key);
        if (count < slots) {
            flowers.onCheck(rel, count, stampS);
        } else {
            flowers.onCheckAtLeast(rel, slots, stampS);
        }
    }

    /** Asks for the FLOWER in check range whose last check is oldest; leaves {@code out} alone when none is. */
    void request(RobotState state, WebcamOutputs out) {
        double cosH = StrictMath.cos(state.headingRad);
        double sinH = StrictMath.sin(state.headingRad);
        double oldest = Double.POSITIVE_INFINITY;
        for (int key = 0; key < StaticMap.FLOWER_COUNT; key++) {
            double last = flowers.lastCheckS(flowers.relativeIndex(key));
            if (last < oldest && columnBox(key, state.xM, state.yM, cosH, sinH) > 0) {
                oldest = last;
                out.mode = WebcamOutputs.MODE_FLOWER_CHECK;
                out.flowerKey = key;
                out.flowerBoxX = box[0];
                out.flowerBoxY = box[1];
                out.flowerBoxW = box[2];
                out.flowerBoxH = box[3];
            }
        }
    }

    /**
     * Fills {@link #box} with the image box of the bottom slots of FLOWER {@code key}'s staged column that are wholly in
     * view; returns how many (0: none, or out of check range).
     */
    private int columnBox(int key, double rx, double ry, double cosH, double sinH) {
        double fx = StaticMap.flowerX(key);
        double fy = StaticMap.flowerY(key);
        camera.lensCs(rx, ry, cosH, sinH, lens);
        double ex = fx - lens[0];
        double ey = fy - lens[1];
        double range = Math.sqrt(ex * ex + ey * ey);
        if (range < MIN_M || range > MAX_M) {
            return 0;
        }
        double u0 = Double.POSITIVE_INFINITY;
        double u1 = Double.NEGATIVE_INFINITY;
        double v0 = Double.POSITIVE_INFINITY;
        double v1 = Double.NEGATIVE_INFINITY;
        int slots = 0;
        while (slots < StaticMap.FLOWER_SLOTS) {
            double su0 = Double.POSITIVE_INFINITY;
            double su1 = Double.NEGATIVE_INFINITY;
            double sv0 = Double.POSITIVE_INFINITY;
            double sv1 = Double.NEGATIVE_INFINITY;
            boolean ok = true;
            // the corners of the slot: the pipes' width around the axis, its bottom to its top
            for (int c = 0; c < 8 && ok; c++) {
                double px = fx + ((c & 1) == 0 ? -HALF_M : HALF_M);
                double py = fy + ((c & 2) == 0 ? -HALF_M : HALF_M);
                double pz = StaticMap.flowerSlotBottomZ(slots + ((c & 4) == 0 ? 0 : 1));
                ok = camera.floorToPixelCs(px, py, pz, rx, ry, cosH, sinH, uv);
                su0 = Math.min(su0, uv[0]);
                su1 = Math.max(su1, uv[0]);
                sv0 = Math.min(sv0, uv[1]);
                sv1 = Math.max(sv1, uv[1]);
            }
            if (!ok || !CameraModel.inImage(su0, sv0, 1.0) || !CameraModel.inImage(su1, sv1, 1.0)) {
                break;
            }
            u0 = Math.min(u0, su0);
            u1 = Math.max(u1, su1);
            v0 = Math.min(v0, sv0);
            v1 = Math.max(v1, sv1);
            slots++;
        }
        if (slots > 0) {
            box[0] = 0.5 * (u0 + u1);
            box[1] = 0.5 * (v0 + v1);
            box[2] = u1 - u0;
            box[3] = v1 - v0;
        }
        return slots;
    }
}
