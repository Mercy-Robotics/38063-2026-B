package org.firstinspires.ftc.teamcode.sim.ball;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.game.Alliance;

/**
 * The gate by itself: lane wheel speed over time, crank angle over time, and a queue of balls go in; the balls let by,
 * their times, and whether a ball held the finger come out. Runs in milliseconds, without a robot or a match.
 */
public final class GateBench {
    private static final double H = 0.0005;

    /** What a run gave. */
    public static final class Result {
        /** When each ball cleared the finger, and when it reached the wheels (s). */
        public final List<Double> pastFingerS = new ArrayList<>();
        public final List<Double> launchedS = new ArrayList<>();
        /** A ball stopped the crank for this long in all, first at this time and angle (NaN: never). */
        public double heldS;
        public double heldAtS = Double.NaN;
        public double heldAtDeg = Double.NaN;
        /** The crank angle at the end, and how far it then lags the asked angle (deg). */
        public double endDeg;
        public double lagDeg;
        /** Where the balls still inside are (path m, front first). */
        public final List<Double> leftAtS = new ArrayList<>();
    }

    /** Time and value pairs, straight lines between them, the ends held: {@code "0:0, 0.3:360"}. */
    static double[][] profile(String s) {
        String[] part = s.split(",");
        double[][] p = new double[part.length][];
        for (int i = 0; i < part.length; i++) {
            String[] q = part[i].trim().split(":");
            p[i] = q.length == 1 ? new double[] {0.0, Double.parseDouble(q[0])}
                    : new double[] {Double.parseDouble(q[0]), Double.parseDouble(q[1])};
        }
        return p;
    }

    private static double at(double[][] p, double t) {
        for (int i = 1; i < p.length; i++) {
            if (t < p[i][0]) {
                double u = Math.max(0.0, (t - p[i - 1][0]) / (p[i][0] - p[i - 1][0]));
                return p[i - 1][1] + u * (p[i][1] - p[i - 1][1]);
            }
        }
        return p[p.length - 1][1];
    }

    /**
     * @param laneMps the lane wheels' surface speed over time (a lane ball rolls at half of it), or the balls' own speed
     * @param ballAccel NaN: wheels drive the balls; else the balls themselves follow {@code laneMps} at this rate (m/s^2),
     *                  in a straight column, and any touch holds the finger (the Auditor's setup)
     * @param gateDeg the asked crank angle over time (0 closed, 180 open)
     * @param queue the balls, front first: P and N; the first waits under the finger, the rest touch
     * @param turnS the fastest turn the crank can make (s)
     * @param liftM the lift's height (m)
     */
    public static Result run(double[][] laneMps, double ballAccel, double[][] gateDeg, String queue, double turnS,
            double liftM, double endS) {
        Result out = new Result();
        IndexerPath path = new IndexerPath();
        path.pinchS = IndexerPath.pinchS(liftM);
        path.benchAccel = ballAccel;
        boolean straight = !Double.isNaN(ballAccel);
        if (straight) {
            path.straight = true;
            path.slide = 1.0;
        }
        Ball[] all = new Ball[queue.length()];
        for (int i = 0; i < all.length; i++) {
            all[i] = new Ball(i);
            all[i].set(queue.charAt(i) == 'P' ? Ball.POLLEN : Ball.NECTAR, Alliance.RED, Ball.Where.PATH, 0.0, 0.0);
            if (straight && i > 0) {
                path.enter(all[i], all[i - 1].s - all[i - 1].radius() - all[i].radius(), 0L);
            } else {
                path.preload(all[i], 0L);
            }
        }
        GateCrankTruth gate = new GateCrankTruth(1L, false);
        gate.startPhaseDeg(at(gateDeg, 0.0));
        double[] now = {0.0};
        IndexerPath.Sink sink = new IndexerPath.Sink() {
            @Override
            public void launch(Ball b, long nowNs) {
                out.launchedS.add(now[0]);
            }

            @Override
            public void eject(Ball b, long nowNs) {
            }
        };
        double most = 2.0 * StrictMath.PI / turnS;
        int past = 0;
        double ask = 0.0;
        for (int i = 1; i * H <= endS + 1e-9; i++) {
            now[0] = i * H;
            ask = StrictMath.toRadians(at(gateDeg, now[0]));
            double rate = Math.max(-most, Math.min(most, (ask - gate.angleRad) / H));
            gate.turn(rate, H);
            if (rate != 0.0 && gate.rateRadPerS == 0.0) {
                out.heldS += H;
                if (Double.isNaN(out.heldAtS)) {
                    out.heldAtS = now[0];
                    out.heldAtDeg = StrictMath.toDegrees(gate.angleRad);
                }
            }
            double v = at(laneMps, now[0]);
            path.step(H, (long) (now[0] * 1e9), v, v, gate, sink);
            while (past < all.length && all[past].s > IndexerPath.p1(all[past].radius()) + all[past].radius()
                    + IndexerPath.FINGER_THICK_M) {
                out.pastFingerS.add(now[0]);
                past++;
            }
        }
        out.endDeg = StrictMath.toDegrees(gate.angleRad);
        out.lagDeg = StrictMath.toDegrees(ask - gate.angleRad);
        for (int i = 0; i < path.count(); i++) {
            out.leftAtS.add(path.ball(i).s);
        }
        return out;
    }

    /** How long in a turn of {@code turnS} the finger leaves a ball of radius {@code r} its full width (s). */
    public static double fullRoomS(double r, double turnS) {
        GateCrankTruth gate = new GateCrankTruth(1L, false);
        int n = 0;
        for (int i = 0; i < 36_000; i++) {
            gate.angleRad = StrictMath.toRadians(i * 0.01);
            n += IndexerPath.fingerStandoff(r, gate.tipX()) == 0.0 ? 1 : 0;
        }
        return n / 36_000.0 * turnS;
    }

    /**
     * {@code <lane m/s over time> <gate deg over time> <balls> [turn s] [lift m] [run s]}. The lane speed is the wheels';
     * {@code ball@50/0:2} gives the balls' own speed instead, reached at 50 m/s^2, in a straight
     * column where any touch holds the finger.
     */
    public static void main(String[] a) {
        double accel = Double.NaN;
        if (a[0].startsWith("ball@")) {
            accel = Double.parseDouble(a[0].substring(5, a[0].indexOf('/')));
            a[0] = a[0].substring(a[0].indexOf('/') + 1);
        }
        double turnS = a.length > 3 ? Double.parseDouble(a[3]) : 2.0 * StrictMath.PI / GateCrankTruth.FULL_RATE_RAD_PER_S;
        Result r = run(profile(a[0]), accel, profile(a[1]), a[2], turnS, a.length > 4 ? Double.parseDouble(a[4]) : 0.0,
                a.length > 5 ? Double.parseDouble(a[5]) : 1.5);
        System.out.println("past the finger " + r.pastFingerS.size() + " at s " + list(r.pastFingerS)
                + " | at the wheels " + r.launchedS.size() + " at s " + list(r.launchedS)
                + String.format(Locale.US, " | %s | crank ends at %.0f deg, %.0f behind | still inside at path m %s",
                r.heldS == 0.0 ? "finger never held" : String.format(Locale.US, "finger held %.3f s, first at %.3f s and %.0f deg",
                r.heldS, r.heldAtS, r.heldAtDeg), r.endDeg, r.lagDeg, list(r.leftAtS)));
    }

    private static String list(List<Double> v) {
        StringBuilder s = new StringBuilder("[");
        for (double d : v) {
            s.append(s.length() > 1 ? ", " : "").append(String.format(Locale.US, "%.3f", d));
        }
        return s.append("]").toString();
    }
}
