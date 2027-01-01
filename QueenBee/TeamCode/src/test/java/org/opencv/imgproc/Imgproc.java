package org.opencv.imgproc;

import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Size;

/**
 * Test stand-in for the OpenCV image calls {@code BallColorProcessor} makes (see {@link Mat}), written from OpenCV's
 * documented formulas. Rounding can differ from the native library by one level.
 */
public class Imgproc {
    public static final int COLOR_RGBA2RGB = 1;
    public static final int COLOR_RGB2YCrCb = 37;
    public static final int MORPH_RECT = 0;
    public static final int MORPH_OPEN = 2;

    public static void cvtColor(Mat src, Mat dst, int code) {
        dst.create(src.rows(), src.cols(), CvType.CV_8UC3);
        int n = src.channels();
        for (int p = 0; p < src.rows() * src.cols(); p++) {
            int r = src.data[p * n] & 0xFF;
            int g = src.data[p * n + 1] & 0xFF;
            int b = src.data[p * n + 2] & 0xFF;
            if (code == COLOR_RGB2YCrCb) {
                double y = 0.299 * r + 0.587 * g + 0.114 * b;
                g = clamp((r - y) * 0.713 + 128.0);
                b = clamp((b - y) * 0.564 + 128.0);
                r = clamp(y);
            }
            dst.data[p * 3] = (byte) r;
            dst.data[p * 3 + 1] = (byte) g;
            dst.data[p * 3 + 2] = (byte) b;
        }
    }

    private static int clamp(double v) {
        return (int) Math.max(0L, Math.min(255L, Math.round(v)));
    }

    /** Only the 3 x 3 rectangle is used. */
    public static Mat getStructuringElement(int shape, Size size) {
        return new Mat();
    }

    public static void morphologyEx(Mat src, Mat dst, int op, Mat kernel) {
        if (op != MORPH_OPEN) {
            throw new UnsupportedOperationException("op " + op);
        }
        byte[] eroded = filter(src.data, src.cols(), src.rows(), false);
        byte[] opened = filter(eroded, src.cols(), src.rows(), true);
        System.arraycopy(opened, 0, dst.data, 0, opened.length);
    }

    /** A 3 x 3 max ({@code grow}) or min of a 0/255 mask; pixels outside the image do not count. */
    private static byte[] filter(byte[] in, int w, int h, boolean grow) {
        byte[] out = new byte[in.length];
        for (int v = 0; v < h; v++) {
            for (int u = 0; u < w; u++) {
                boolean on = !grow;
                for (int y = Math.max(0, v - 1); y <= Math.min(h - 1, v + 1); y++) {
                    for (int x = Math.max(0, u - 1); x <= Math.min(w - 1, u + 1); x++) {
                        boolean set = in[y * w + x] != 0;
                        on = grow ? on | set : on & set;
                    }
                }
                out[v * w + u] = (byte) (on ? 255 : 0);
            }
        }
        return out;
    }

    /** 8-connected labels in raster order; stats rows are left, top, width, height, area (label 0: the background). */
    public static int connectedComponentsWithStats(Mat image, Mat labels, Mat stats, Mat centroids, int connectivity,
                                                   int ltype) {
        int w = image.cols();
        int h = image.rows();
        labels.create(h, w, CvType.CV_32S);
        java.util.Arrays.fill(labels.ints, 0);
        java.util.List<int[]> found = new java.util.ArrayList<>();
        found.add(new int[5]);
        int[] stack = new int[w * h];
        for (int start = 0; start < w * h; start++) {
            if (image.data[start] == 0 || labels.ints[start] != 0) {
                continue;
            }
            int label = found.size();
            int x0 = w;
            int y0 = h;
            int x1 = 0;
            int y1 = 0;
            int area = 0;
            int top = 0;
            stack[top++] = start;
            labels.ints[start] = label;
            while (top > 0) {
                int p = stack[--top];
                int u = p % w;
                int v = p / w;
                area++;
                x0 = Math.min(x0, u);
                x1 = Math.max(x1, u);
                y0 = Math.min(y0, v);
                y1 = Math.max(y1, v);
                for (int y = Math.max(0, v - 1); y <= Math.min(h - 1, v + 1); y++) {
                    for (int x = Math.max(0, u - 1); x <= Math.min(w - 1, u + 1); x++) {
                        int q = y * w + x;
                        if (image.data[q] != 0 && labels.ints[q] == 0) {
                            labels.ints[q] = label;
                            stack[top++] = q;
                        }
                    }
                }
            }
            found.add(new int[] {x0, y0, x1 - x0 + 1, y1 - y0 + 1, area});
        }
        stats.create(found.size(), 5, CvType.CV_32S);
        for (int i = 0; i < found.size(); i++) {
            System.arraycopy(found.get(i), 0, stats.ints, 5 * i, 5);
        }
        return found.size();
    }
}
