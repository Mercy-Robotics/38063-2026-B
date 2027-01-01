package org.opencv.core;

/** Test stand-in for OpenCV's Core (see {@link Mat}). */
public class Core {
    public static void inRange(Mat src, Scalar lo, Scalar hi, Mat dst) {
        dst.create(src.rows(), src.cols(), CvType.CV_8UC1);
        int n = src.channels();
        for (int p = 0; p < dst.data.length; p++) {
            boolean in = true;
            for (int c = 0; c < n; c++) {
                int v = src.data[p * n + c] & 0xFF;
                in &= v >= lo.val[c] && v <= hi.val[c];
            }
            dst.data[p] = (byte) (in ? 255 : 0);
        }
    }

    public static void bitwise_or(Mat a, Mat b, Mat dst) {
        dst.create(a.rows(), a.cols(), CvType.CV_8UC1);
        for (int p = 0; p < dst.data.length; p++) {
            dst.data[p] = (byte) (a.data[p] | b.data[p]);
        }
    }

    public static void bitwise_not(Mat src, Mat dst) {
        dst.create(src.rows(), src.cols(), CvType.CV_8UC1);
        for (int p = 0; p < dst.data.length; p++) {
            dst.data[p] = (byte) ~src.data[p];
        }
    }
}
