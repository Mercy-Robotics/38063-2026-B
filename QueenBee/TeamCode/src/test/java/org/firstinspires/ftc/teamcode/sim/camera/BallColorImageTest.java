package org.firstinspires.ftc.teamcode.sim.camera;

import static org.junit.Assert.assertTrue;

import java.lang.reflect.Constructor;
import java.lang.reflect.Method;

import org.junit.Test;
import org.opencv.core.CvType;
import org.opencv.core.Mat;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.io.hardware.BallColorProcessor;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.perception.PixelRules;
import org.firstinspires.ftc.teamcode.perception.StaticMap;
import org.firstinspires.ftc.teamcode.sim.camera.ScenePainter.Light;
import org.firstinspires.ftc.teamcode.world.FlowerBelief;

/**
 * The real {@link BallColorProcessor} on drawn frames ({@link ScenePainter}), with the OpenCV calls replaced by the
 * stand-ins in {@code org/opencv}. Prints what it finds, misses, and invents per case; the limits pin today's numbers.
 * Not covered: the native OpenCV library, and a real camera's colors, exposure, blur, and lens.
 */
public class BallColorImageTest {
    private static final double POLLEN = FieldConfig.PIECE_POLLEN_DIAMETER_M;
    private static final double NECTAR = FieldConfig.PIECE_NECTAR_DIAMETER_M;
    private static final String[] NAMES = {"pollen", "red", "blue"};
    private static final double[] DIAMETERS = {POLLEN, NECTAR, NECTAR};
    private static final double[][] COLORS = {ScenePainter.YELLOW, ScenePainter.RED, ScenePainter.BLUE};
    private static final int[] CLASSES = {PixelRules.classOfMask(0), PixelRules.classOfMask(1),
            PixelRules.classOfMask(2)};
    /** Ranges ahead of the lens along the floor (m). */
    private static final double[] RANGES = {0.4, 0.7, 1.0, 1.4, 1.8};
    private static final double[] SIDES = {-0.15, 0.0, 0.15};
    private static final double[] SPINS = {0.0, 0.4, 1.1};

    private final CameraModel camera = CameraModel.fromConfig();

    /** One drawn frame through a fresh processor. */
    private WebcamInputs see(byte[] rgba, WebcamOutputs ask) {
        BallColorProcessor p = new BallColorProcessor(camera);
        if (ask != null) {
            p.configure(ask.mode, 0, ask.flowerKey, ask.flowerBoxX, ask.flowerBoxY, ask.flowerBoxW, ask.flowerBoxH);
        }
        Mat frame = new Mat(ScenePainter.H, ScenePainter.W, CvType.CV_8UC4);
        System.arraycopy(rgba, 0, frame.data, 0, rgba.length);
        p.processFrame(frame, 1_000_000L);
        WebcamInputs out = new WebcamInputs();
        p.mailbox().poll();
        PixelRules.copyFrame(p.mailbox().read(), out);
        return out;
    }

    /** Found balls, missed balls, and invented detections. */
    private static final class Tally {
        int truth;
        int found;
        int invented;

        void add(Tally t) {
            truth += t.truth;
            found += t.found;
            invented += t.invented;
        }

        @Override
        public String toString() {
            return found + "/" + truth + (invented > 0 ? " +" + invented : "");
        }
    }

    /**
     * Matches detections to the balls at {@code xy} (color, x, y): a detection finds {@code countEst} balls of its color
     * that lie in its box; anything else is invented.
     */
    private Tally score(WebcamInputs in, double[][] balls) {
        Tally t = new Tally();
        t.truth = balls.length;
        boolean[] used = new boolean[balls.length];
        double[] uv = new double[2];
        for (int d = 0; d < in.count; d++) {
            int got = 0;
            for (int b = 0; b < balls.length && got < in.countEst[d]; b++) {
                int c = (int) balls[b][0];
                camera.floorToPixel(balls[b][1], balls[b][2], DIAMETERS[c] / 2.0, 0.0, 0.0, 0.0, uv);
                if (!used[b] && in.detClass[d] == CLASSES[c]
                        && Math.abs(uv[0] - in.detX[d]) <= in.detW[d] / 2.0 + 2.0
                        && Math.abs(uv[1] - in.detY[d]) <= in.detH[d] / 2.0 + 2.0) {
                    used[b] = true;
                    got++;
                }
            }
            t.found += got;
            t.invented += in.countEst[d] - got;
        }
        return t;
    }

    private byte[] paint(double[][] balls, Light light, double spin, long seed) {
        ScenePainter s = new ScenePainter(camera);
        for (double[] b : balls) {
            int c = (int) b[0];
            s.ball(b[1], b[2], DIAMETERS[c] / 2.0, DIAMETERS[c], COLORS[c], spin);
        }
        return s.paint(light, seed);
    }

    private double x(double range) {
        return camera.mountXM() + range;
    }

    /** Paints a gray robot part over the right {@code share} of the ball's disc. */
    private void hide(byte[] rgba, double[] ball, double share) {
        int c = (int) ball[0];
        double[] uv = new double[2];
        camera.floorToPixel(ball[1], ball[2], DIAMETERS[c] / 2.0, 0.0, 0.0, 0.0, uv);
        double d = camera.fxPx() * DIAMETERS[c] / camera.depthCs(ball[1], ball[2], DIAMETERS[c] / 2.0, 0, 0, 1, 0);
        int u0 = (int) Math.round(uv[0] + d * (0.5 - share));
        for (int v = (int) (uv[1] - d); v <= uv[1] + d; v++) {
            for (int u = u0; u <= uv[0] + d; u++) {
                if (u >= 0 && u < ScenePainter.W && v >= 0 && v < ScenePainter.H) {
                    int p = 4 * (v * ScenePainter.W + u);
                    rgba[p] = rgba[p + 1] = rgba[p + 2] = 60;
                }
            }
        }
    }

    @Test
    public void singleBalls() {
        StringBuilder log = new StringBuilder("single ball, found/truth (+invented) by range " + "0.4 0.7 1.0 1.4 1.8 m\n");
        Tally[][] total = new Tally[3][Light.values().length];
        for (int c = 0; c < 3; c++) {
            for (Light light : Light.values()) {
                log.append(String.format("%-7s %-7s", NAMES[c], light));
                Tally all = new Tally();
                for (double range : RANGES) {
                    Tally t = new Tally();
                    long seed = 1;
                    for (double side : SIDES) {
                        for (double spin : SPINS) {
                            double[][] balls = {{c, x(range), side}};
                            t.add(score(see(paint(balls, light, spin, seed++), null), balls));
                        }
                    }
                    log.append(String.format("  %-7s", t));
                    all.add(t);
                }
                total[c][light.ordinal()] = all;
                log.append("  all ").append(all).append('\n');
            }
        }
        System.out.println(log);
        for (int c = 0; c < 3; c++) {
            for (Light light : Light.values()) {
                // DIM finds none, and blue fails in WARM: see the printed table and the level sweep
                if (light != Light.DIM && !(c == 2 && light == Light.WARM)) {
                    Tally t = total[c][light.ordinal()];
                    assertTrue(NAMES[c] + " " + light + " " + t, t.found == t.truth && t.invented == 0);
                }
            }
        }
    }

    /** How dim the frame may get (1.0 = every channel as drawn, before any tint) before a ball at 1 m is lost. */
    @Test
    public void dimSweep() {
        StringBuilder log = new StringBuilder("brightness level, found/truth at 1 m\n");
        for (int c = 0; c < 3; c++) {
            log.append(String.format("%-7s", NAMES[c]));
            for (double level : new double[] {1.0, 0.9, 0.8, 0.7, 0.6, 0.5}) {
                Tally t = new Tally();
                long seed = 1;
                for (double side : SIDES) {
                    for (double spin : SPINS) {
                        double[][] balls = {{c, x(1.0), side}};
                        ScenePainter s = new ScenePainter(camera).ball(balls[0][1], balls[0][2], DIAMETERS[c] / 2.0,
                                DIAMETERS[c], COLORS[c], spin);
                        t.add(score(see(s.paint(Light.BRIGHT, level / 1.2, seed++), null), balls));
                    }
                }
                log.append(String.format("  %.1f: %-5s", level, t));
            }
            log.append('\n');
        }
        System.out.println(log);
    }

    @Test
    public void partlyHidden() {
        StringBuilder log = new StringBuilder("partly hidden, bright, 0.7 1.0 1.4 m\n");
        for (int c = 0; c < 3; c++) {
            for (double share : new double[] {0.25, 0.5, 0.75}) {
                Tally t = new Tally();
                long seed = 1;
                for (double range : new double[] {0.7, 1.0, 1.4}) {
                    for (double spin : SPINS) {
                        double[][] balls = {{c, x(range), 0.0}};
                        byte[] img = paint(balls, Light.BRIGHT, spin, seed++);
                        hide(img, balls[0], share);
                        t.add(score(see(img, null), balls));
                    }
                }
                log.append(String.format("%-7s hidden %.0f%%  %s%n", NAMES[c], 100 * share, t));
                assertTrue(NAMES[c] + " a quarter hidden " + t, share > 0.25 || t.found == t.truth);
            }
        }
        System.out.println(log);
    }

    @Test
    public void touching() {
        StringBuilder log = new StringBuilder("touching, balls found/truth (+invented), 0.7 1.0 1.4 m\n");
        // colors left to right, and the step between centers: sideways or away from the lens
        int[][] rows = {{0, 0}, {1, 1}, {2, 2}, {0, 0, 0}, {0, 0, 0, 0}, {1, 1, 1}, {2, 2, 2}, {0, 1}, {1, 2}, {0, 2}};
        for (boolean deep : new boolean[] {false, true}) {
            for (int[] row : rows) {
                for (Light light : Light.values()) {
                    Tally t = new Tally();
                    int signs = 0;
                    long seed = 1;
                    for (double range : new double[] {0.7, 1.0, 1.4}) {
                        for (double spin : SPINS) {
                            double[][] balls = new double[row.length][];
                            double at = 0.0;
                            for (int i = 0; i < row.length; i++) {
                                at += i == 0 ? 0.0 : (DIAMETERS[row[i - 1]] + DIAMETERS[row[i]]) / 2.0;
                                balls[i] = new double[] {row[i], x(range) + (deep ? at : 0.0), deep ? 0.0 : 0.1 - at};
                            }
                            WebcamInputs in = see(paint(balls, light, spin, seed++), null);
                            signs += in.signCount;
                            t.add(score(in, balls));
                        }
                    }
                    StringBuilder name = new StringBuilder(deep ? "in depth " : "side by side ");
                    for (int c : row) {
                        name.append(NAMES[c]).append(' ');
                    }
                    log.append(String.format("%-36s %-7s %s, signs %d%n", name, light, t, signs));
                }
            }
        }
        System.out.println(log);
    }

    /** Two or more NECTAR of one color side by side are wide and well filled, like a sign, but pinch where they meet. */
    @Test
    public void nectarSideBySideAreBallsNotASign() {
        for (int c = 1; c <= 2; c++) {
            for (int n = 2; n <= 4; n++) {
                Tally t = new Tally();
                int signs = 0;
                long seed = 1;
                for (double range : new double[] {0.7, 1.0, 1.4}) {
                    for (double spin : SPINS) {
                        double[][] balls = new double[n][];
                        for (int i = 0; i < n; i++) {
                            balls[i] = new double[] {c, x(range), ((n - 1) / 2.0 - i) * NECTAR};
                        }
                        WebcamInputs in = see(paint(balls, Light.BRIGHT, spin, seed++), null);
                        signs += in.signCount;
                        t.add(score(in, balls));
                    }
                }
                assertTrue(n + " " + NAMES[c] + ": " + t + ", signs " + signs,
                        signs == 0 && t.found == t.truth && t.invented == 0);
            }
        }
    }

    /** A solid color plate with white digits, at sizes from far to near, is still a sign. */
    @Test
    public void aSignIsStillASign() {
        for (int c = 1; c <= 2; c++) {
            for (int h : new int[] {12, 20, 30, 45}) {
                byte[] img = new ScenePainter(camera).paint(Light.BRIGHT, 1);
                int w = h * 5 / 2;
                for (int v = 0; v < h; v++) {
                    for (int u = 0; u < w; u++) {
                        // five digit blocks across the middle 60 % of the height
                        boolean digit = v >= h / 4 && v < h - h / 4 && (u * 11 / w) % 2 == 1;
                        int p = 4 * ((120 + v) * ScenePainter.W + 100 + u);
                        for (int i = 0; i < 3; i++) {
                            img[p + i] = (byte) (digit ? 255 : COLORS[c][i]);
                        }
                    }
                }
                WebcamInputs in = see(img, null);
                assertTrue(NAMES[c] + " sign " + w + " x " + h + ": signs " + in.signCount + ", balls " + in.count,
                        in.signCount == 1 && in.signColor[0] == CLASSES[c]);
            }
        }
    }

    @Test
    public void bareTiles() {
        int invented = 0;
        for (Light light : Light.values()) {
            for (long seed = 1; seed <= 10; seed++) {
                WebcamInputs in = see(new ScenePainter(camera).paint(light, seed), null);
                invented += in.count + in.signCount;
            }
        }
        System.out.println("bare tiles: " + invented + " invented in 40 frames");
        assertTrue("invented on bare tiles: " + invented, invented == 0);
    }

    /**
     * A FLOWER holding {@code balls} POLLEN, seen from {@code range} m, through the robot's own FLOWER check. The pipe
     * outlines are the official model's: 26.5 mm wide, 43.8 mm to each side of the axis.
     */
    private String flower(int balls, double range, double[] pipe, Light light, Tally floor) throws Exception {
        int key = 0;
        double fx = StaticMap.flowerX(key);
        double fy = StaticMap.flowerY(key);
        RobotState state = new RobotState();
        state.headingRad = Math.PI; // facing the red wall
        state.xM = fx + camera.mountXM() + range;
        state.yM = fy;
        FlowerBelief belief = new FlowerBelief();
        Class<?> type = Class.forName("org.firstinspires.ftc.teamcode.world.FlowerCheck");
        Constructor<?> make = type.getDeclaredConstructor(CameraModel.class, FlowerBelief.class);
        make.setAccessible(true);
        Object check = make.newInstance(camera, belief);
        Method request = type.getDeclaredMethod("request", RobotState.class, WebcamOutputs.class);
        request.setAccessible(true);
        WebcamOutputs ask = new WebcamOutputs();
        request.invoke(check, state, ask);
        assertTrue("no FLOWER check asked at " + range, ask.flowerKey == key);

        Method column = type.getDeclaredMethod("columnBox", int.class, double.class, double.class, double.class,
                double.class);
        column.setAccessible(true);
        int slots = (Integer) column.invoke(check, key, state.xM, state.yM, -1.0, 0.0);
        // the scene is painted for a robot at the origin: the FLOWER is straight ahead
        ScenePainter s = new ScenePainter(camera);
        double ax = x(range);
        for (int k = 0; k < balls; k++) {
            s.ball(ax, 0.0, StaticMap.flowerSlotBottomZ(k) + POLLEN / 2.0, POLLEN, ScenePainter.YELLOW, 0.4 * k);
        }
        for (int k = 0; k < 4; k++) {
            double a = Math.PI / 4.0 + k * Math.PI / 2.0;
            s.pipe(ax + 0.062 * Math.cos(a), 0.062 * Math.sin(a), 0.0265, FieldConfig.FLOWER_TOP_RING_TOP_M, pipe);
        }
        WebcamInputs in = see(s.paint(light, 1 + balls), ask);
        floor.invented += in.count;
        Method read = type.getDeclaredMethod("read", WebcamInputs.class, double.class, double.class, double.class,
                double.class, double.class, double.class);
        read.setAccessible(true);
        read.invoke(check, in, state.xM, state.yM, -1.0, 0.0, 0.0, 1.0);
        double mean = belief.pollenMean(belief.relativeIndex(key));
        if (balls == 4) {
            assertTrue(light + " " + range + " m: a full FLOWER reads " + mean, mean > 2.0);
        }
        return String.format("%s%.1f(%d slots, px %d, pipes %d)", belief.lastCheckS(belief.relativeIndex(key)) > 0.0 ? "" : "unread ",
                mean, slots, in.flowerYellowPx, in.flowerColumnPx - in.flowerYellowPx);
    }

    @Test
    public void flowerPipes() throws Exception {
        StringBuilder log = new StringBuilder("FLOWER: balls->belief after one check from 2.8 (slots looked at, yellow px)\n");
        for (double[] pipe : new double[][] {ScenePainter.GREEN, ScenePainter.YELLOW}) {
            for (Light light : Light.values()) {
                for (double range : new double[] {0.6, 1.0, 1.5}) {
                    Tally floor = new Tally();
                    log.append(String.format("%-6s %-7s %.1f m:", pipe == ScenePainter.GREEN ? "green" : "yellow", light,
                            range));
                    for (int balls = 0; balls <= 4; balls++) {
                        log.append("  ").append(balls).append("->").append(flower(balls, range, pipe, light, floor));
                    }
                    log.append("  ball dets ").append(floor.invented).append('\n');
                }
            }
        }
        System.out.println(log);
    }
}
