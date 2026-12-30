package org.firstinspires.ftc.teamcode.sim.teleop;

import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.drive.TeleOpDriveMixer;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimChassis;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.IntakeCapture;
import org.firstinspires.ftc.teamcode.sim.ball.MatchTimeline;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * One TeleOp sim match. Each loop the {@link DriverPolicy} looks at the true field and decides, the {@link SimDriver}'s
 * hands catch up after the reaction time, then the robot runs one loop. The referee assesses the field
 * {@link BallWorld#REST_S} after 0:00.
 */
public final class TeleOpRun {
    /** Reports go next to the shot reports. */
    public static final String REPORT_DIR = "build/reports/teleop-sim";

    public final String name;
    public final long seed;
    public final MatchRunner runner;
    public final SimWorld world;
    public final BallWorld balls;
    public final SimDriver driver;
    public final DriverPolicy policy;
    public final Alliance alliance;

    private DriverPolicy override;
    private long startNs = MatchTimeline.UNSET;
    private long initNs = MatchTimeline.UNSET;
    public long loops;
    /** Loops that made an EH call while its link was down. */
    public long probeLoops;
    public long maxNonProbeLoopNs;
    /** Checks run after every loop, in the order added. */
    private final List<Runnable> perLoop = new ArrayList<>();

    public TeleOpRun(String name, long seed, MatchRunner runner, SimDriver driver, DriverPolicy policy) {
        this.name = name;
        this.seed = seed;
        this.runner = runner;
        this.world = runner.world;
        this.balls = runner.world.balls();
        if (balls == null) {
            throw new IllegalArgumentException("a TeleOp run needs the ball world (SimWorld.Options.balls)");
        }
        this.driver = driver;
        this.policy = policy;
        this.alliance = runner.world.options.alliance;
    }

    /** A policy that stands in for {@link #policy} in PLAY until cleared with null (a test takes the pads). */
    public void override(DriverPolicy p) {
        override = p;
    }

    /** Adds a check (or a scripted event) run after every loop. */
    public void perLoop(Runnable r) {
        perLoop.add(r);
    }

    /** INIT for {@code seconds}: the policy's INIT jobs (mode, count, confirm); the ball clock marks the transition. */
    public void init(double seconds) {
        runner.phase(MatchInputs.Phase.INIT);
        driver.initPhase(true);
        if (initNs == MatchTimeline.UNSET) {
            initNs = runner.nextLoopStartNs();
            balls.clock.transition(initNs);
        }
        loopFor(seconds, true);
    }

    /** START: TELEOP runs from the next loop. */
    public void start() {
        driver.releaseAll();
        runner.phase(MatchInputs.Phase.RUNNING);
        driver.initPhase(false);
        startNs = runner.nextLoopStartNs();
        balls.clock.teleop(startNs);
    }

    /** PLAY for {@code seconds}. */
    public void play(double seconds) {
        loopFor(seconds, false);
    }

    /** PLAY to 0:00, then {@link BallWorld#REST_S} more (the robot's own stop), then STOP and the assessment. */
    public void playToEnd() {
        play(Math.max(0.0, leftS()) + BallWorld.REST_S + 0.1);
        runner.phase(MatchInputs.Phase.STOPPED);
        runner.loop();
        if (!balls.referee().assessed) {
            balls.assessNow();
        }
    }

    private void loopFor(double seconds, boolean initPhase) {
        long end = runner.nextLoopStartNs() + (long) (seconds * 1e9);
        while (runner.nextLoopStartNs() < end) {
            loopOnce(initPhase);
        }
    }

    private void loopOnce(boolean initPhase) {
        long t = runner.nextLoopStartNs();
        driver.now(t);
        if (initPhase) {
            policy.init(this);
        } else if (override != null) {
            override.decide(this);
        } else {
            policy.decide(this);
        }
        driver.update(t);
        long down = world.ehDownCalls();
        runner.loop();
        long dt = runner.nextLoopStartNs() - t;
        if (world.ehDownCalls() != down) {
            probeLoops++;
        } else if (dt > maxNonProbeLoopNs) {
            maxNonProbeLoopNs = dt;
        }
        loops++;
        for (Runnable r : perLoop) {
            r.run();
        }
    }

    public long nowNs() {
        return runner.nextLoopStartNs();
    }

    /** Seconds since INIT began. */
    public double sinceInitS() {
        return initNs == MatchTimeline.UNSET ? 0.0 : (nowNs() - initNs) * 1e-9;
    }

    /** Seconds since START (0 before). */
    public double sinceStartS() {
        return startNs == MatchTimeline.UNSET ? 0.0 : (nowNs() - startNs) * 1e-9;
    }

    /** Seconds left in TELEOP (120 before START). */
    public double leftS() {
        return balls.clock.leftS(nowNs());
    }

    /** The superstructure's published state. */
    public SuperState sup() {
        return runner.robot.state().sup;
    }

    public double x() {
        return world.chassis.xM;
    }

    public double y() {
        return world.chassis.yM;
    }

    public double heading() {
        return world.chassis.headingRad;
    }

    public double speed() {
        SimChassis c = world.chassis;
        return Math.hypot(c.vxMps, c.vyMps);
    }

    /** Balls aboard: the path plus the shovel bed. */
    public int held() {
        return balls.controlled();
    }

    /** The nearest floor ball we may take (POLLEN or our NECTAR), clear of the HIVE keep-outs; null if none. */
    public Ball nearestCollectible() {
        Ball best = null;
        double bestD = Double.MAX_VALUE;
        for (int i = 0; i < balls.size(); i++) {
            Ball b = balls.ball(i);
            if (b.where != Ball.Where.FLOOR || b.piece == Ball.NECTAR && b.color != alliance) {
                continue;
            }
            if (Nav.inKeepOut(b.x, b.y, Nav.BALL_PAD_M)) {
                continue;
            }
            double d = Math.hypot(b.x - x(), b.y - y());
            if (d < bestD) {
                bestD = d;
                best = b;
            }
        }
        return best;
    }

    /**
     * Pushes the sticks (robot-centric) toward pose ({@code tx}, {@code ty}, {@code th}), routed around the HIVE
     * keep-outs; returns the distance left (m). {@code maxPush} caps the push (0 to 1).
     */
    public double driveTo(double tx, double ty, double th, double maxPush) {
        return driveTo(tx, ty, th, maxPush, false);
    }

    /** {@link #driveTo} right onto the pose: a driver who sees the robot stand short pushes it on. */
    public double driveOnto(double tx, double ty, double th, double maxPush) {
        return driveTo(tx, ty, th, maxPush, true);
    }

    private double driveTo(double tx, double ty, double th, double maxPush, boolean onto) {
        double[] wp = Nav.waypoint(x(), y(), tx, ty);
        double dx = wp[0] - x();
        double dy = wp[1] - y();
        double c = StrictMath.cos(heading());
        double s = StrictMath.sin(heading());
        double fx = c * dx + s * dy;
        double fy = -s * dx + c * dy;
        double d = Math.hypot(fx, fy);
        boolean stalled = onto && speed() < Nav.STALLED_MPS && Math.abs(world.chassis.omegaRadPerS) < Nav.STALLED_RAD_PER_S;
        // a corner on the way is not a place to slow down for
        double push = Nav.K_POS * (d + Math.hypot(tx - wp[0], ty - wp[1]));
        if (stalled && d > Nav.ARRIVED_M) {
            push = Math.max(push, Nav.MIN_PUSH);
        }
        push = Math.min(maxPush, push);
        double f = d > 1e-6 ? push * fx / d : 0.0;
        double l = d > 1e-6 ? push * fy / d : 0.0;
        double err = wrap(th - heading());
        double turn = Nav.K_HEADING * Math.abs(err);
        if (stalled && Math.abs(err) > Nav.ARRIVED_RAD) {
            turn = Math.max(turn, Nav.MIN_PUSH);
        }
        turn = Math.copySign(Math.min(Nav.MAX_TURN, turn), err);
        driver.sticks(f, l, wp[2] > 0.0 ? 0.0 : turn);
        return Math.hypot(tx - x(), ty - y());
    }

    /**
     * Faces the point (x, y) and drives at it, forward only once facing it; returns the distance (m). With COLLECT held
     * the push makes up for the robot's collect turn scale, which it applies to the squared turn stick.
     */
    public double driveAt(double tx, double ty, double maxPush) {
        double[] wp = Nav.waypoint(x(), y(), tx, ty);
        double bearing = StrictMath.atan2(wp[1] - y(), wp[0] - x());
        double err = wrap(bearing - heading());
        double d = Math.hypot(wp[0] - x(), wp[1] - y());
        double fwd = Math.abs(err) < StrictMath.toRadians(30.0) ? Math.min(maxPush, Nav.K_POS * d + 0.25) : 0.0;
        double turn = Math.max(-Nav.MAX_TURN, Math.min(Nav.MAX_TURN, Nav.K_HEADING * err));
        if (driver.holding("COLLECT")) {
            turn /= StrictMath.sqrt(TeleOpDriveMixer.COLLECT_TURN_SCALE);
        }
        if (wp[2] > 0.0) {
            // out of the keep-out first, without turning
            double push = Math.min(maxPush, Nav.K_POS * d + 0.25);
            driver.sticks(push * StrictMath.cos(err), push * StrictMath.sin(err), 0.0);
        } else {
            driver.sticks(fwd * StrictMath.cos(err), 0.0, turn);
        }
        return Math.hypot(tx - x(), ty - y());
    }

    public static double wrap(double a) {
        double r = a % (2.0 * StrictMath.PI);
        if (r > StrictMath.PI) {
            r -= 2.0 * StrictMath.PI;
        } else if (r < -StrictMath.PI) {
            r += 2.0 * StrictMath.PI;
        }
        return r;
    }

    /** Writes the referee report ({@code <name>-referee.md} under {@link #REPORT_DIR}). */
    public File writeReport() throws IOException {
        return balls.referee().write(new File(REPORT_DIR), name, balls);
    }

    /** The driver's simple field navigation: the HIVE frames are keep-outs (G417), inflated by the robot's reach. */
    public static final class Nav {
        /** Position and heading gains of the driver's hands (push per m, per rad) [est]. */
        public static final double K_POS = 1.2;
        public static final double K_HEADING = 0.6;
        /** The largest turn push the driver uses (a 0.25 s reaction makes a harder turn overshoot) [est]. */
        public static final double MAX_TURN = 0.4;
        /**
         * The smallest push that still moves the robot: the robot squares the stick (0.35 gives about 0.1 power) and the
         * drive does not move under 0.06. A driver who sees the robot stand short pushes this much [est].
         */
        public static final double MIN_PUSH = 0.35;
        /** Slower than this the robot looks stopped to the driver [est]. */
        public static final double STALLED_MPS = 0.03;
        public static final double STALLED_RAD_PER_S = 0.1;
        /** Close enough: no push against a stall (m, rad) [est]. */
        public static final double ARRIVED_M = 0.02;
        public static final double ARRIVED_RAD = StrictMath.toRadians(1.0);
        /** The robot's half diagonal plus a margin: how far the robot's center keeps off a HIVE frame (m) [est]. */
        public static final double ROBOT_PAD_M = IntakeCapture.HALF_LENGTH_M * Math.sqrt(2.0) + 0.08;
        /** Balls this close to a frame are left alone (m). */
        public static final double BALL_PAD_M = IntakeCapture.HALF_LENGTH_M + 0.10;

        private Nav() {
        }

        private static final double MID = FieldConfig.FIELD_SIZE_M / 2.0;
        private static final double[] CX = {FieldConfig.HIVE_RED_CENTER_X_M, FieldConfig.HIVE_BLUE_CENTER_X_M};

        /** True when (x, y) is within {@code pad} of a HIVE frame. */
        public static boolean inKeepOut(double x, double y, double pad) {
            for (double cx : CX) {
                if (Math.abs(x - cx) <= FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 + pad
                        && Math.abs(y - MID) <= FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 + pad) {
                    return true;
                }
            }
            return false;
        }

        /** A corner this close is reached (m). */
        private static final double REACHED_M = 0.10;
        /** A line may graze the keep-out this far (m): from within {@link #REACHED_M} of a corner the next one is seen. */
        private static final double GRAZE_M = 0.06;

        /**
         * The next point to drive at, as (x, y, escape). The two HIVE keep-outs overlap, so together they are one box:
         * the target itself when the straight line misses it, else the corner on the shortest way around. From inside,
         * the nearest point straight out (escape 1: move without turning). A target inside pulls its face in to it.
         */
        static double[] waypoint(double x0, double y0, double x1, double y1) {
            double cx = 0.5 * (CX[0] + CX[1]);
            double hx = 0.5 * (CX[1] - CX[0]) + FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 + ROBOT_PAD_M;
            double hy = FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 + ROBOT_PAD_M;
            double inX = hx - Math.abs(x1 - cx);
            double inY = hy - Math.abs(y1 - MID);
            if (inX > 0.0 && inY > 0.0) {
                if (inX < inY) {
                    hx -= inX;
                } else {
                    hy -= inY;
                }
            }
            double ix = hx - GRAZE_M;
            double iy = hy - GRAZE_M;
            if (!segmentHitsBox(x0, y0, x1, y1, cx, MID, ix, iy)) {
                return new double[]{x1, y1, 0.0};
            }
            double dx = ix - Math.abs(x0 - cx);
            double dy = iy - Math.abs(y0 - MID);
            if (dx > 0.0 && dy > 0.0) {
                return dx < dy ? new double[]{cx + Math.copySign(hx + 0.05, x0 - cx), y0, 1.0}
                        : new double[]{x0, MID + Math.copySign(hy + 0.05, y0 - MID), 1.0};
            }
            // the corners in ring order, and the way from each to the target: straight, or by its neighbors
            double[] px = new double[4];
            double[] py = new double[4];
            double[] rest = new double[4];
            for (int i = 0; i < 4; i++) {
                px[i] = cx + (i == 1 || i == 2 ? hx + 0.05 : -(hx + 0.05));
                py[i] = MID + (i >= 2 ? hy + 0.05 : -(hy + 0.05));
                rest[i] = segmentHitsBox(px[i], py[i], x1, y1, cx, MID, ix, iy) ? Double.POSITIVE_INFINITY
                        : Math.hypot(x1 - px[i], y1 - py[i]);
            }
            for (int pass = 0; pass < 3; pass++) {
                for (int i = 0; i < 4; i++) {
                    for (int j = (i + 1) % 4, k = 0; k < 2; j = (i + 3) % 4, k++) {
                        rest[i] = Math.min(rest[i], Math.hypot(px[j] - px[i], py[j] - py[i]) + rest[j]);
                    }
                }
            }
            double best = Double.MAX_VALUE;
            double[] w = {x1, y1, 0.0};
            for (int i = 0; i < 4; i++) {
                double d = Math.hypot(px[i] - x0, py[i] - y0);
                if (d < REACHED_M || segmentHitsBox(x0, y0, px[i], py[i], cx, MID, ix, iy)) {
                    continue;
                }
                if (d + rest[i] < best) {
                    best = d + rest[i];
                    w = new double[]{px[i], py[i], 0.0};
                }
            }
            return w;
        }

        /** Liang-Barsky: does the segment cross the box (center, half sizes)? */
        static boolean segmentHitsBox(double x0, double y0, double x1, double y1, double cx, double cy, double hx,
                                      double hy) {
            double t0 = 0.0;
            double t1 = 1.0;
            double dx = x1 - x0;
            double dy = y1 - y0;
            double[] p = {-dx, dx, -dy, dy};
            double[] q = {x0 - (cx - hx), (cx + hx) - x0, y0 - (cy - hy), (cy + hy) - y0};
            for (int i = 0; i < 4; i++) {
                if (p[i] == 0.0) {
                    if (q[i] < 0.0) {
                        return false;
                    }
                } else {
                    double r = q[i] / p[i];
                    if (p[i] < 0.0) {
                        t0 = Math.max(t0, r);
                    } else {
                        t1 = Math.min(t1, r);
                    }
                    if (t0 > t1) {
                        return false;
                    }
                }
            }
            return true;
        }
    }
}
