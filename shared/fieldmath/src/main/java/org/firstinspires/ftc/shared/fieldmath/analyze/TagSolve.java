package org.firstinspires.ftc.shared.fieldmath.analyze;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

/**
 * FL-10's tag least-squares solve (M2-PLAN.md 5.1, G9): HIVE-local tag poses from the taped robot poses, the taped
 * camera mount, and the Limelight's camera-space target poses.
 *
 * <p>Frames. The HIVE frame has its origin at the HIVE origin O (on the floor, in the pivot plane, midway between the
 * HIVE frame's side faces) with the field frame F's axes: +x toward the blue alliance wall, +y away from the audience,
 * +z up from the tile top (mm). The robot frame has its origin at the robot reference point on the tile, under the
 * middle of the four wheel centers: +x forward, +y left, +z up; a robot pose is {@code (dx, dy, heading)} in the HIVE
 * frame, heading counterclockwise from +x. The lens frame is the camera's own forward, left, up; the mount places it in
 * the robot frame (forward, left, and up of the lens from the reference point, so "up" is the lens height above the
 * tile; pitch positive looking up; roll about forward; yaw counterclockwise). The Limelight reports a target in camera
 * space with its own axes, {@link #LL_CAMERA_TO_LENS} [VERIFY: the axis convention; the tape check catches a wrong
 * one].
 *
 * <p>The solve. Every view gives one HIVE-frame point of its tag. Per tag (HIVE, state, id), a robust mean over its
 * views. Then a Gauss-Newton refinement of the mount yaw and the forward and left offsets (height and pitch stay taped:
 * with only yaw turns they trade against the tag height, G9) minimizes the spread of each tag's views about its mean.
 * A direction the views cannot see (for example the offsets when every view of a tag has the same heading) keeps its
 * taped value and is reported as not observable: the normal matrix is inverted on its well-conditioned eigenvectors only.
 */
public final class TagSolve {
    private TagSolve() {
    }

    /**
     * Rows map a Limelight camera-space vector (x, y, z) to the lens frame (forward, left, up). Limelight camera space
     * is taken as x right, y down, z out of the lens [VERIFY with FL-10's tape check].
     */
    public static final double[][] LL_CAMERA_TO_LENS = {{0, 0, 1}, {-1, 0, 0}, {0, -1, 0}};

    /**
     * The tag's outward normal in its own camera-space orientation when every angle is 0 (facing the camera) [VERIFY].
     * The tag orientation is {@code Rz(yaw) Ry(pitch) Rx(roll)} in camera-space axes.
     */
    public static final double[] TAG_NORMAL_AT_ZERO = {0, 0, -1};

    /** A view farther than this from its tag's median is left out of the robust mean [est]. */
    public static final double OUTLIER_MIN_MM = 10.0;
    /** ... unless the views spread more: the cutoff is also at least this many median distances. */
    public static final double OUTLIER_MEDIANS = 3.0;
    /** The yaw scale that makes a radian comparable to a millimeter in the normal matrix (a 1 m lever). */
    static final double YAW_SCALE_MM = 1000.0;
    /** Eigenvalues below this fraction of the largest are directions the views cannot see. */
    static final double RANK_TOL = 1e-9;
    static final int MAX_ITERATIONS = 30;

    /** The camera on the robot: lens position (mm) and angles (deg). */
    public static final class Mount {
        public final double forwardMm;
        public final double leftMm;
        public final double upMm;
        public final double pitchDeg;
        public final double rollDeg;
        public final double yawDeg;

        public Mount(double forwardMm, double leftMm, double upMm, double pitchDeg, double rollDeg, double yawDeg) {
            this.forwardMm = forwardMm;
            this.leftMm = leftMm;
            this.upMm = upMm;
            this.pitchDeg = pitchDeg;
            this.rollDeg = rollDeg;
            this.yawDeg = yawDeg;
        }

        Mount withSolved(double yawDeg, double forwardMm, double leftMm) {
            return new Mount(forwardMm, leftMm, upMm, pitchDeg, rollDeg, yawDeg);
        }
    }

    /** One frame's report of one tag, with the taped robot pose it was taken from. */
    public static final class View {
        public final String hive;
        public final String state;
        public final int pose;
        public final int id;
        public final double dxMm;
        public final double dyMm;
        public final double headingDeg;
        /** Camera-space target position (m) and orientation (deg), as the Limelight reports them. */
        public final double camX;
        public final double camY;
        public final double camZ;
        public final double camRoll;
        public final double camPitch;
        public final double camYaw;

        public View(String hive, String state, int pose, int id, double dxMm, double dyMm, double headingDeg,
                double camX, double camY, double camZ, double camRoll, double camPitch, double camYaw) {
            this.hive = hive;
            this.state = state;
            this.pose = pose;
            this.id = id;
            this.dxMm = dxMm;
            this.dyMm = dyMm;
            this.headingDeg = headingDeg;
            this.camX = camX;
            this.camY = camY;
            this.camZ = camZ;
            this.camRoll = camRoll;
            this.camPitch = camPitch;
            this.camYaw = camYaw;
        }

        String key() {
            return tagKey(hive, state, id);
        }
    }

    /** One solved tag: its HIVE-frame center (mm), outward normal pitch, view count, and RMS spread of its views. */
    public static final class Tag {
        public final String hive;
        public final String state;
        public final int id;
        public final double xMm;
        public final double yMm;
        public final double zMm;
        public final double normalPitchDeg;
        public final int views;
        public final int used;
        public final double residualMm;

        Tag(String hive, String state, int id, double[] p, double normalPitchDeg, int views, int used,
                double residualMm) {
            this.hive = hive;
            this.state = state;
            this.id = id;
            this.xMm = p[0];
            this.yMm = p[1];
            this.zMm = p[2];
            this.normalPitchDeg = normalPitchDeg;
            this.views = views;
            this.used = used;
            this.residualMm = residualMm;
        }

        /** The along offset from O (its x). */
        public double alongMm() {
            return xMm;
        }

        /** The distance from the pivot plane toward its own CELL's side (|y|). */
        public double outMm() {
            return Math.abs(yMm);
        }

        /** The CELL the tag is on: {@code aud} (audience side, y below 0) or {@code rear}. */
        public String cell() {
            return yMm < 0 ? "aud" : "rear";
        }
    }

    /** The solve's result: the refined mount, which of yaw, forward, and left the views could see, and the tags. */
    public static final class Result {
        public final Mount mount;
        public final boolean yawSolved;
        public final boolean forwardSolved;
        public final boolean leftSolved;
        public final int iterations;
        /** Tags in key order (hive, state, id). */
        public final List<Tag> tags;

        Result(Mount mount, boolean[] solved, int iterations, List<Tag> tags) {
            this.mount = mount;
            this.yawSolved = solved[0];
            this.forwardSolved = solved[1];
            this.leftSolved = solved[2];
            this.iterations = iterations;
            this.tags = Collections.unmodifiableList(tags);
        }

        public Tag tag(String hive, String state, int id) {
            for (Tag t : tags) {
                if (t.hive.equals(hive) && t.state.equals(state) && t.id == id) {
                    return t;
                }
            }
            return null;
        }
    }

    static String tagKey(String hive, String state, int id) {
        return hive + "/" + state + "/" + String.format(java.util.Locale.ROOT, "%06d", id);
    }

    // ------------------------------------------------------------------------------------------ the forward model

    /** The HIVE-frame point (mm) of a view's tag under a mount. */
    public static double[] tagPoint(View v, Mount m) {
        double[] cam = {v.camX * 1000.0, v.camY * 1000.0, v.camZ * 1000.0};
        double[] lens = mul(LL_CAMERA_TO_LENS, cam);
        double[] robot = mul(mountRotation(m), lens);
        robot[0] += m.forwardMm;
        robot[1] += m.leftMm;
        robot[2] += m.upMm;
        double[] p = mul(rz(Math.toRadians(v.headingDeg)), robot);
        p[0] += v.dxMm;
        p[1] += v.dyMm;
        return p;
    }

    /** The pitch (deg, positive facing up) of a view's tag normal in the HIVE frame. */
    public static double normalPitchDeg(View v, Mount m) {
        double[][] tag = mul(rz(Math.toRadians(v.camYaw)),
                mul(ry(Math.toRadians(v.camPitch)), rx(Math.toRadians(v.camRoll))));
        double[] n = mul(rz(Math.toRadians(v.headingDeg)),
                mul(mountRotation(m), mul(LL_CAMERA_TO_LENS, mul(tag, TAG_NORMAL_AT_ZERO))));
        double len = Math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        return Math.toDegrees(StrictMath.asin(Math.max(-1, Math.min(1, n[2] / len))));
    }

    /**
     * The camera-space position (m) the Limelight would report for a HIVE-frame point seen from a robot pose: the
     * inverse of {@link #tagPoint}, for synthetic views in tests.
     */
    public static double[] cameraSpace(double[] pointMm, double dxMm, double dyMm, double headingDeg, Mount m) {
        double[] rel = {pointMm[0] - dxMm, pointMm[1] - dyMm, pointMm[2]};
        double[] robot = mul(transpose(rz(Math.toRadians(headingDeg))), rel);
        robot[0] -= m.forwardMm;
        robot[1] -= m.leftMm;
        robot[2] -= m.upMm;
        double[] lens = mul(transpose(mountRotation(m)), robot);
        double[] cam = mul(transpose(LL_CAMERA_TO_LENS), lens);
        return new double[]{cam[0] / 1000.0, cam[1] / 1000.0, cam[2] / 1000.0};
    }

    static double[][] mountRotation(Mount m) {
        return mul(rz(Math.toRadians(m.yawDeg)), mul(ry(-Math.toRadians(m.pitchDeg)), rx(Math.toRadians(m.rollDeg))));
    }

    // ------------------------------------------------------------------------------------------ the solve

    /** Solves the tags and refines the mount's yaw, forward, and left from the taped mount. */
    public static Result solve(List<View> views, Mount taped) {
        if (views.isEmpty()) {
            throw new IllegalArgumentException("FL-10: no tag views");
        }
        // Group the views per tag, in key order.
        TreeMap<String, List<View>> byTag = new TreeMap<String, List<View>>();
        for (View v : views) {
            List<View> list = byTag.get(v.key());
            if (list == null) {
                list = new ArrayList<View>();
                byTag.put(v.key(), list);
            }
            list.add(v);
        }
        List<List<View>> groups = new ArrayList<List<View>>(byTag.values());
        // The inlier sets from the taped mount; the refinement keeps them, the final means re-check them.
        List<boolean[]> inliers = new ArrayList<boolean[]>();
        for (List<View> g : groups) {
            inliers.add(robust(points(g, taped)).inliers);
        }
        double[] theta = {Math.toRadians(taped.yawDeg) * YAW_SCALE_MM, taped.forwardMm, taped.leftMm};
        boolean[] solved = new boolean[3];
        int it = 0;
        for (; it < MAX_ITERATIONS; it++) {
            Mount m = at(taped, theta);
            double[] r0 = spread(groups, inliers, m);
            double[][] jac = new double[r0.length][3];
            boolean[] seen = new boolean[3];
            for (int k = 0; k < 3; k++) {
                double h = 1e-3;
                double[] tp = theta.clone();
                double[] tm = theta.clone();
                tp[k] += h;
                tm[k] -= h;
                double[] rp = spread(groups, inliers, at(taped, tp));
                double[] rm = spread(groups, inliers, at(taped, tm));
                for (int i = 0; i < r0.length; i++) {
                    jac[i][k] = (rp[i] - rm[i]) / (2 * h);
                }
            }
            double[][] jtj = new double[3][3];
            double[] jtr = new double[3];
            for (int i = 0; i < r0.length; i++) {
                for (int a = 0; a < 3; a++) {
                    jtr[a] += jac[i][a] * r0[i];
                    for (int b = 0; b < 3; b++) {
                        jtj[a][b] += jac[i][a] * jac[i][b];
                    }
                }
            }
            double[] step = pseudoSolve(jtj, jtr, seen);
            solved = seen;
            double norm = 0;
            for (int k = 0; k < 3; k++) {
                theta[k] -= step[k];
                norm = Math.max(norm, Math.abs(step[k]));
            }
            if (norm < 1e-9) {
                it++;
                break;
            }
        }
        Mount m = at(taped, theta);
        List<Tag> tags = new ArrayList<Tag>();
        for (List<View> g : groups) {
            double[][] pts = points(g, m);
            Robust rb = robust(pts);
            double ss = 0;
            double normal = 0;
            for (int i = 0; i < pts.length; i++) {
                if (rb.inliers[i]) {
                    ss += dist2(pts[i], rb.mean);
                    normal += normalPitchDeg(g.get(i), m);
                }
            }
            View v0 = g.get(0);
            tags.add(new Tag(v0.hive, v0.state, v0.id, rb.mean, normal / rb.used, g.size(), rb.used,
                    Math.sqrt(ss / rb.used)));
        }
        return new Result(m, solved, it, tags);
    }

    private static Mount at(Mount taped, double[] theta) {
        return taped.withSolved(Math.toDegrees(theta[0] / YAW_SCALE_MM), theta[1], theta[2]);
    }

    private static double[][] points(List<View> g, Mount m) {
        double[][] p = new double[g.size()][];
        for (int i = 0; i < p.length; i++) {
            p[i] = tagPoint(g.get(i), m);
        }
        return p;
    }

    /** The residuals: every inlier view's offset from its tag's mean (x, y, z per view). */
    private static double[] spread(List<List<View>> groups, List<boolean[]> inliers, Mount m) {
        int n = 0;
        for (boolean[] in : inliers) {
            for (boolean b : in) {
                n += b ? 3 : 0;
            }
        }
        double[] r = new double[n];
        int k = 0;
        for (int gi = 0; gi < groups.size(); gi++) {
            double[][] pts = points(groups.get(gi), m);
            boolean[] in = inliers.get(gi);
            double[] mean = new double[3];
            int used = 0;
            for (int i = 0; i < pts.length; i++) {
                if (in[i]) {
                    for (int a = 0; a < 3; a++) {
                        mean[a] += pts[i][a];
                    }
                    used++;
                }
            }
            for (int a = 0; a < 3; a++) {
                mean[a] /= used;
            }
            for (int i = 0; i < pts.length; i++) {
                if (in[i]) {
                    for (int a = 0; a < 3; a++) {
                        r[k++] = pts[i][a] - mean[a];
                    }
                }
            }
        }
        return r;
    }

    static final class Robust {
        final double[] mean;
        final boolean[] inliers;
        final int used;

        Robust(double[] mean, boolean[] inliers, int used) {
            this.mean = mean;
            this.inliers = inliers;
            this.used = used;
        }
    }

    /**
     * A robust mean: the per-axis median, then the plain mean of the points within {@code max(OUTLIER_MIN_MM,
     * OUTLIER_MEDIANS x the median distance)} of it.
     */
    static Robust robust(double[][] pts) {
        int n = pts.length;
        double[] med = new double[3];
        double[] col = new double[n];
        for (int a = 0; a < 3; a++) {
            for (int i = 0; i < n; i++) {
                col[i] = pts[i][a];
            }
            med[a] = medianOf(col);
        }
        double[] d = new double[n];
        for (int i = 0; i < n; i++) {
            d[i] = Math.sqrt(dist2(pts[i], med));
        }
        double cut = Math.max(OUTLIER_MIN_MM, OUTLIER_MEDIANS * medianOf(d));
        boolean[] in = new boolean[n];
        double[] mean = new double[3];
        int used = 0;
        for (int i = 0; i < n; i++) {
            if (d[i] <= cut) {
                in[i] = true;
                used++;
                for (int a = 0; a < 3; a++) {
                    mean[a] += pts[i][a];
                }
            }
        }
        for (int a = 0; a < 3; a++) {
            mean[a] /= used;
        }
        return new Robust(mean, in, used);
    }

    /** The middle value (the mean of the two middle values for an even count). */
    static double medianOf(double[] values) {
        double[] s = Arrays.copyOf(values, values.length);
        Arrays.sort(s);
        int n = s.length;
        return n % 2 == 1 ? s[n / 2] : 0.5 * (s[n / 2 - 1] + s[n / 2]);
    }

    /**
     * Solves {@code A x = b} for symmetric 3x3 {@code A} on its eigenvectors with eigenvalue above {@link #RANK_TOL} of
     * the largest; {@code seen[k]} says whether parameter k lies (mostly) in that span.
     */
    static double[] pseudoSolve(double[][] a, double[] b, boolean[] seen) {
        double[][] vec = new double[3][3];
        double[] val = jacobiEigen(a, vec);
        double top = Math.max(Math.abs(val[0]), Math.max(Math.abs(val[1]), Math.abs(val[2])));
        double[] x = new double[3];
        double[] span = new double[3];
        if (top <= 0) {
            return x;
        }
        for (int e = 0; e < 3; e++) {
            if (val[e] > RANK_TOL * top) {
                double proj = 0;
                for (int k = 0; k < 3; k++) {
                    proj += vec[k][e] * b[k];
                }
                for (int k = 0; k < 3; k++) {
                    x[k] += vec[k][e] * proj / val[e];
                    span[k] += vec[k][e] * vec[k][e];
                }
            }
        }
        for (int k = 0; k < 3; k++) {
            seen[k] = span[k] > 0.5;
        }
        return x;
    }

    /** Eigenvalues of a symmetric 3x3 matrix by cyclic Jacobi; eigenvectors in the columns of {@code vec}. */
    static double[] jacobiEigen(double[][] in, double[][] vec) {
        double[][] a = new double[3][3];
        for (int i = 0; i < 3; i++) {
            a[i] = in[i].clone();
            Arrays.fill(vec[i], 0);
            vec[i][i] = 1;
        }
        for (int sweep = 0; sweep < 50; sweep++) {
            double off = Math.abs(a[0][1]) + Math.abs(a[0][2]) + Math.abs(a[1][2]);
            double diag = Math.abs(a[0][0]) + Math.abs(a[1][1]) + Math.abs(a[2][2]);
            if (off <= 1e-15 * diag || off == 0) {
                break;
            }
            for (int p = 0; p < 2; p++) {
                for (int q = p + 1; q < 3; q++) {
                    if (a[p][q] == 0) {
                        continue;
                    }
                    double theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
                    double t = Math.signum(theta) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
                    if (theta == 0) {
                        t = 1;
                    }
                    double c = 1 / Math.sqrt(t * t + 1);
                    double s = t * c;
                    for (int k = 0; k < 3; k++) {
                        double akp = a[k][p];
                        double akq = a[k][q];
                        a[k][p] = c * akp - s * akq;
                        a[k][q] = s * akp + c * akq;
                    }
                    for (int k = 0; k < 3; k++) {
                        double apk = a[p][k];
                        double aqk = a[q][k];
                        a[p][k] = c * apk - s * aqk;
                        a[q][k] = s * apk + c * aqk;
                    }
                    for (int k = 0; k < 3; k++) {
                        double vkp = vec[k][p];
                        double vkq = vec[k][q];
                        vec[k][p] = c * vkp - s * vkq;
                        vec[k][q] = s * vkp + c * vkq;
                    }
                }
            }
        }
        return new double[]{a[0][0], a[1][1], a[2][2]};
    }

    /** Tags grouped by key order, for callers that want a map. */
    public static Map<String, Tag> byKey(Result r) {
        Map<String, Tag> out = new TreeMap<String, Tag>();
        for (Tag t : r.tags) {
            out.put(tagKey(t.hive, t.state, t.id), t);
        }
        return out;
    }

    // ------------------------------------------------------------------------------------------ small linear algebra

    static double dist2(double[] a, double[] b) {
        double dx = a[0] - b[0];
        double dy = a[1] - b[1];
        double dz = a[2] - b[2];
        return dx * dx + dy * dy + dz * dz;
    }

    static double[][] rx(double a) {
        double c = StrictMath.cos(a);
        double s = StrictMath.sin(a);
        return new double[][]{{1, 0, 0}, {0, c, -s}, {0, s, c}};
    }

    static double[][] ry(double a) {
        double c = StrictMath.cos(a);
        double s = StrictMath.sin(a);
        return new double[][]{{c, 0, s}, {0, 1, 0}, {-s, 0, c}};
    }

    static double[][] rz(double a) {
        double c = StrictMath.cos(a);
        double s = StrictMath.sin(a);
        return new double[][]{{c, -s, 0}, {s, c, 0}, {0, 0, 1}};
    }

    static double[] mul(double[][] m, double[] v) {
        return new double[]{
                m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
                m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
                m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2]};
    }

    static double[][] mul(double[][] a, double[][] b) {
        double[][] c = new double[3][3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
            }
        }
        return c;
    }

    static double[][] transpose(double[][] m) {
        return new double[][]{{m[0][0], m[1][0], m[2][0]}, {m[0][1], m[1][1], m[2][1]}, {m[0][2], m[1][2], m[2][2]}};
    }
}
