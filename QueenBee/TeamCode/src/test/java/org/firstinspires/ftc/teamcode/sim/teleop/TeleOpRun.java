package org.firstinspires.ftc.teamcode.sim.teleop;

import org.firstinspires.ftc.teamcode.drive.TeleOpDriveMixer;
import org.firstinspires.ftc.teamcode.config.QbTuning;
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

/**
 * One TeleOp sim match (M5-PLAN.md 1.2; TEST-PLAN.md 6.6): a {@link MatchRunner} with the ball world on, a
 * {@link SimDriver} on its gamepads, and a {@link DriverPolicy}. Each loop: the policy looks at the field (truth, as a
 * driver's eyes do) and decides, the driver's hands catch up after the reaction time, then the robot runs one loop. The
 * ball world's match clock follows the run: the TeleOp INIT is the transition (nothing may move, G403), START starts the
 * 2:00, and the referee assesses the field {@link BallWorld#REST_S} after 0:00.
 *
 * <p>The run also keeps what the gated tests check: loops, EH probe loops (a loop that made an EH call while the link
 * was down), and the longest non-probe loop.
 */
public final class TeleOpRun {
    /** Reports go next to the M4 shot reports. */
    public static final String REPORT_DIR = "build/reports/teleop-sim";

    public final String name;
    public final long seed;
    public final MatchRunner runner;
    public final SimWorld world;
    public final BallWorld balls;
    public final SimDriver driver;
    public final DriverPolicy policy;
    public final SuperProbe probe;
    public final Alliance alliance;

    private long startNs = MatchTimeline.UNSET;
    private long initNs = MatchTimeline.UNSET;
    /** Loops run, EH probe loops, and the longest non-probe loop (ns). */
    public long loops;
    public long probeLoops;
    public long maxNonProbeLoopNs;
    /** Checks run after every loop, in the order added. */
    private final java.util.List<Runnable> perLoop = new java.util.ArrayList<>();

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
        this.probe = new SuperProbe(runner.robot);
        this.alliance = runner.world.options.alliance;
    }

    private DriverPolicy override;

    /** A policy that stands in for {@link #policy} in PLAY until cleared with null (a test takes the pads). */
    public void override(DriverPolicy p) {
        override = p;
    }

    /** Adds a check (or a scripted event) run after every loop. */
    public void perLoop(Runnable r) {
        perLoop.add(r);
    }

    // ---------------------------------------------------------------- phases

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
        for (int i = 0; i < perLoop.size(); i++) {
            perLoop.get(i).run();
        }
    }

    // ---------------------------------------------------------------- clock

    /** Sim time now (ns). */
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

    // ---------------------------------------------------------------- what the driver sees (truth)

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

    // ---------------------------------------------------------------- the driver's hands on the sticks

    /**
     * Pushes the sticks (robot-centric) toward pose ({@code tx}, {@code ty}, {@code th}), routed around the HIVE
     * keep-outs; returns the distance left (m). {@code maxPush} caps the push (0 to 1).
     */
    public double driveTo(double tx, double ty, double th, double maxPush) {
        double[] wp = Nav.waypoint(x(), y(), tx, ty);
        double dx = wp[0] - x();
        double dy = wp[1] - y();
        double c = StrictMath.cos(heading());
        double s = StrictMath.sin(heading());
        double fx = c * dx + s * dy;
        double fy = -s * dx + c * dy;
        double d = Math.hypot(fx, fy);
        double push = Math.min(maxPush, Nav.K_POS * d);
        double f = d > 1e-6 ? push * fx / d : 0.0;
        double l = d > 1e-6 ? push * fy / d : 0.0;
        double turn = Math.max(-Nav.MAX_TURN, Math.min(Nav.MAX_TURN, Nav.K_HEADING * wrap(th - heading())));
        driver.sticks(f, l, turn);
        return Math.hypot(tx - x(), ty - y());
    }

    /**
     * Faces the point (x, y) and drives at it, forward only once facing it; returns the distance (m). With COLLECT held
     * the driver pushes the turn harder by the square root of the robot's collect turn factor ({@code TeleOpDriveMixer}
     * squares the turn stick and scales it by {@code TeleOp.COLLECT_TURN_FACTOR} while COLLECT is held), so the robot
     * turns as it does with COLLECT let go (without it, a 0.4 push turns the robot about 3 deg/s through the drive's
     * dead zone).
     */
    public double driveAt(double tx, double ty, double maxPush) {
        double[] wp = Nav.waypoint(x(), y(), tx, ty);
        double bearing = StrictMath.atan2(wp[1] - y(), wp[0] - x());
        double err = wrap(bearing - heading());
        double d = Math.hypot(wp[0] - x(), wp[1] - y());
        double fwd = Math.abs(err) < StrictMath.toRadians(30.0) ? Math.min(maxPush, Nav.K_POS * d + 0.25) : 0.0;
        double turn = Math.max(-Nav.MAX_TURN, Math.min(Nav.MAX_TURN, Nav.K_HEADING * err));
        double collectTurn = TeleOpDriveMixer.COLLECT_TURN_SCALE;
        if (driver.holding("COLLECT") && collectTurn > 0.0 && collectTurn < 1.0) {
            turn /= StrictMath.sqrt(collectTurn);
        }
        driver.sticks(fwd * StrictMath.cos(err), 0.0, turn);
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

    // ---------------------------------------------------------------- report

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

        /** The next point to drive at: the target, or a keep-out corner when the straight line crosses a frame. */
        static double[] waypoint(double x0, double y0, double x1, double y1) {
            for (double cx : CX) {
                double hx = FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 + ROBOT_PAD_M;
                double hy = FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 + ROBOT_PAD_M;
                if (!segmentHitsBox(x0, y0, x1, y1, cx, MID, hx - 0.02, hy - 0.02)) {
                    continue;
                }
                double best = Double.MAX_VALUE;
                double bx = x1;
                double by = y1;
                for (int sx = -1; sx <= 1; sx += 2) {
                    for (int sy = -1; sy <= 1; sy += 2) {
                        double px = cx + sx * (hx + 0.05);
                        double py = MID + sy * (hy + 0.05);
                        if (segmentHitsBox(x0, y0, px, py, cx, MID, hx - 0.02, hy - 0.02)) {
                            continue;
                        }
                        double c = Math.hypot(px - x0, py - y0) + Math.hypot(x1 - px, y1 - py);
                        if (c < best) {
                            best = c;
                            bx = px;
                            by = py;
                        }
                    }
                }
                return new double[]{bx, by};
            }
            return new double[]{x1, y1};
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
