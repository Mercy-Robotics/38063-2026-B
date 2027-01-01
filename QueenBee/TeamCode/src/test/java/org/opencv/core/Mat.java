package org.opencv.core;

/**
 * Test stand-in for OpenCV's Mat, which needs an Android native library. It shadows the real class on the unit-test
 * classpath, with only what {@code BallColorProcessor} calls, so the real processor runs on the desktop.
 */
public class Mat {
    public byte[] data;
    public int[] ints;
    private int rows;
    private int cols;
    private int type;

    public Mat() {
    }

    public Mat(int rows, int cols, int type) {
        create(rows, cols, type);
    }

    public void create(int r, int c, int t) {
        if (r == rows && c == cols && t == type && (data != null || ints != null)) {
            return;
        }
        rows = r;
        cols = c;
        type = t;
        if (CvType.depth(t) == CvType.CV_8U) {
            data = new byte[r * c * CvType.channels(t)];
        } else {
            ints = new int[r * c * CvType.channels(t)];
        }
    }

    public int rows() {
        return rows;
    }

    public int cols() {
        return cols;
    }

    public int channels() {
        return CvType.channels(type);
    }

    public int get(int row, int col, byte[] out) {
        System.arraycopy(data, (row * cols + col) * channels(), out, 0, out.length);
        return out.length;
    }

    public int get(int row, int col, int[] out) {
        System.arraycopy(ints, (row * cols + col) * channels(), out, 0, out.length);
        return out.length;
    }

    public void release() {
    }
}
