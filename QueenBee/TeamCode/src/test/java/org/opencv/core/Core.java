package org.opencv.core;

/** Test stand-in for OpenCV's Core (see {@link Mat}). */
public class Core {
    public static final int ROTATE_90_CLOCKWISE = 0;

    public static void rotate(Mat src, Mat dst, int code) {
        dst.create(src.cols(), src.rows(), src.channels() == 4 ? CvType.CV_8UC4 : CvType.CV_8UC3);
        int n = src.channels();
        int w = src.rows();
        for (int y = 0; y < src.rows(); y++) {
            for (int x = 0; x < src.cols(); x++) {
                System.arraycopy(src.data, (y * src.cols() + x) * n, dst.data, (x * w + w - 1 - y) * n, n);
            }
        }
    }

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
