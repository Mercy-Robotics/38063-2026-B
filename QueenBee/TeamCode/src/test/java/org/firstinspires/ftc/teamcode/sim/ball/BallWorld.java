package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;

import java.util.SplittableRandom;

/**
 * All balls in the match sim, stepped by {@code SimWorld}; truth only. Order each step: gate, floor balls, capture,
 * path, flights, FLOWER drain, human players, roller loads, referee. Fixed random streams, preallocated to {@link
 * #CAPACITY}.
 */
public final class BallWorld {
    /** Ball slots (40 POLLEN, 16 NECTAR, spares for spills). */
    public static final int CAPACITY = 72;
    /** Floor rolling deceleration (m/s^2) [est]. */
    public static final double ROLL_DECEL = 0.6;
    /** Wall and robot bounce restitution [est]. */
    public static final double WALL_COR = 0.4;
    /** How far a tipped CELL's balls land from the HIVE's side, up to (m): 40 in [est]. */
    public static final double SPILL_REACH_M = 40.0 * 0.0254;
    /** The end-of-match assessment waits this long after 0:00 for the field to come to rest (s) [est]. */
    public static final double REST_S = 1.0;
    /** Ejected balls leave the mouth at this speed (m/s) [est]. */
    public static final double EJECT_MPS = 0.6;

    // physical mode (off by default)
    /** Rolling resistance on the tiles, share of g [est, MEASURE]. */
    public static final double ROLL_CRR = 0.05;
    /** Speed-proportional rolling loss (1/s) [est]: the tile foam's damping. */
    public static final double ROLL_VISCOUS_PER_S = 0.15;
    /** A ball's restitution off a robot's side [est]. */
    public static final double ROBOT_COR = 0.3;
    /** Share of a ball's speed along a wall kept after a wall bounce [est]. */
    public static final double WALL_TANGENT_KEEP = 0.9;
    static final double G = 9.80665;

    /**
     * Physical mode (set by the arena): floor balls lose speed by rolling resistance and speed loss, and the
     * robot's sides bounce them.
     */
    public boolean physical;

    private final Ball[] balls = new Ball[CAPACITY];
    private final RobotTruth robot;
    private final Hives hives;
    public final Alliance ours;
    public final MatchTimeline clock = new MatchTimeline();
    private final IndexerPath path = new IndexerPath();
    private final GateCrankTruth gate;
    private final S1Model s1;
    private final IntakeCapture capture;
    private final FlowerDrain drain;
    private final BallLaunch launcher;
    private final HumanPlayer human = new HumanPlayer();
    private final Referee referee;
    private final SplittableRandom spillRng;
    private long nowNs;

    /** Column top to the wheels' first contact with the lift down (m) [CAD layout]. */
    private static final double FEED_RISE_M = 0.113;
    /** Balls thrown too slowly to reach the wheels: they fell back onto the column. */
    public int shortFeeds;
    /** The last ball's speed out of the column (m/s). */
    public double lastThrowMps;
    private static final double CLIMB_LIMIT_S = 0.3;
    /** Between the column and the wheels; null: none. */
    private Ball climbing;
    private long climbEndNs;
    private double climbFeedMps;

    private final IndexerPath.Sink sink = new IndexerPath.Sink() {
        @Override
        public void launch(Ball b, long t) {
            // thrown at the column top, a ball slows while it climbs to the wheels
            reachWheels(t);
            double v = Math.max(0.0, robot.indexerSurfaceMps());
            double rise = FEED_RISE_M + robot.liftM();
            climbing = b;
            lastThrowMps = v;
            climbFeedMps = Math.sqrt(Math.max(0.0, v * v - 2.0 * G * rise));
            if (climbFeedMps == 0.0) {
                shortFeeds++;
            }
            double climbS = Math.min(CLIMB_LIMIT_S, 2.0 * rise / Math.max(1e-6, v + climbFeedMps));
            if (climbFeedMps == 0.0) {
                climbS = 2.0 * v / G;
            }
            climbEndNs = t + (long) (climbS * 1e9);
        }

        @Override
        public void eject(Ball b, long t) {
            double c = StrictMath.cos(robot.headingRad());
            double s = StrictMath.sin(robot.headingRad());
            double ahead = IntakeCapture.HALF_LENGTH_M + b.radius() + 0.005;
            b.where = Ball.Where.FLOOR;
            b.x = robot.xM() + ahead * c;
            b.y = robot.yM() + ahead * s;
            b.vx = robot.vxMps() + EJECT_MPS * c;
            b.vy = robot.vyMps() + EJECT_MPS * s;
            b.missedCapture = true;
            keepInField(b);
        }
    };

    private final Hives.Spill spill = new Hives.Spill() {
        @Override
        public void spill(int hive, boolean audienceSide, int pollen, int redNectar, int blueNectar, long t) {
            for (int i = 0; i < pollen; i++) {
                spillOne(hive, audienceSide, Ball.POLLEN, Alliance.RED);
            }
            for (int i = 0; i < redNectar; i++) {
                spillOne(hive, audienceSide, Ball.NECTAR, Alliance.RED);
            }
            for (int i = 0; i < blueNectar; i++) {
                spillOne(hive, audienceSide, Ball.NECTAR, Alliance.BLUE);
            }
        }
    };

    private final FlowerDrain.Feed feed = new FlowerDrain.Feed() {
        @Override
        public boolean room() {
            return path.canEnter(0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M);
        }

        @Override
        public void feed(long t) {
            Ball b = free();
            if (b != null) {
                b.set(Ball.POLLEN, Alliance.RED, Ball.Where.NONE, robot.xM(), robot.yM());
                path.enter(b, 0.0, t);
            }
        }
    };

    private final HumanPlayer.Place place = new HumanPlayer.Place() {
        @Override
        public boolean place(Alliance a, double x, double y, long t) {
            return spawn(Ball.NECTAR, a, x, y) != null;
        }
    };

    /**
     * @param seed   the ball world's root seed @param robot  the robot's truth @param hives  the HIVEs @param ours
     * our alliance (the referee's side) @param kind   the shot truth world (NOMINAL or DRAWN) @param spread
     * per-seed spreads on
     */
    public BallWorld(long seed, RobotTruth robot, Hives hives, Alliance ours, ShotTruthWorld.Kind kind, boolean spread) {
        this.robot = robot;
        this.hives = hives;
        this.ours = ours;
        SplittableRandom root = new SplittableRandom(seed);
        capture = new IntakeCapture(root.nextLong());
        s1 = new S1Model(root.nextLong());
        gate = new GateCrankTruth(root.nextLong(), spread);
        drain = new FlowerDrain(root.nextLong(), spread);
        launcher = new BallLaunch(kind, root.nextLong());
        spillRng = new SplittableRandom(root.nextLong());
        referee = new Referee(ours);
        for (int i = 0; i < CAPACITY; i++) {
            balls[i] = new Ball(i);
        }
    }

    // ---- set-up

    /** A free slot (NONE, CELL, or OUT), or null. */
    private Ball free() {
        for (Ball b : balls) {
            if (b.where == Ball.Where.NONE || b.where == Ball.Where.CELL || b.where == Ball.Where.OUT) {
                return b;
            }
        }
        return null;
    }

    /** Puts a ball on the floor at rest; null when the slots are full. */
    public Ball spawn(int piece, Alliance color, double x, double y) {
        Ball b = free();
        if (b == null) {
            return null;
        }
        b.set(piece, color, Ball.Where.FLOOR, x, y);
        return b;
    }

    /** Puts a ball in our robot's path behind the others (a preload). */
    public Ball preload(int piece, Alliance color) {
        Ball b = free();
        if (b == null) {
            return null;
        }
        b.set(piece, color, Ball.Where.NONE, robot.xM(), robot.yM());
        path.preload(b, nowNs);
        return b;
    }

    private void spillOne(int hive, boolean audienceSide, int piece, Alliance color) {
        double cx = hive == Hives.RED ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M;
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        double side = audienceSide ? -1.0 : 1.0;
        double x = cx + (spillRng.nextDouble() - 0.5) * FieldConfig.HIVE_FRAME_WIDTH_M;
        double y = mid + side * (FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 + spillRng.nextDouble() * SPILL_REACH_M);
        Ball b = spawn(piece, color, x, y);
        if (b != null) {
            keepInField(b);
        }
    }

    /** The climbing ball, if any, reaches the wheels, or falls back to the column top. */
    private void reachWheels(long t) {
        if (climbing != null) {
            Ball b = climbing;
            climbing = null;
            if (climbFeedMps == 0.0) {
                path.launched--;
                path.enter(b, IndexerPath.LAUNCH_S - 1e-3, t);
                return;
            }
            robot.flywheelAfterLaunch(launcher.launch(b, robot, hives, t, climbFeedMps));
        }
    }

    // ---- step

    /** One physics step of {@code h} seconds ending at {@code endNs}. */
    public void step(double h, long endNs) {
        nowNs = endNs;
        gate.step(robot.gatePower(), h);
        stepFloor(h);
        path.step(h, endNs, robot.intakeSurfaceMps(), robot.indexerSurfaceMps(), gate, sink);
        if (endNs >= climbEndNs) {
            reachWheels(endNs);
        }
        for (Ball b : balls) {
            if (b.where == Ball.Where.FLIGHT && endNs >= b.landNs) {
                land(b);
            }
        }
        drain.step(h, endNs, robot, path, feed);
        human.step(endNs, clock, hives, place);
        robot.rollerLoads(Math.min(1.0, path.intakeLoad), false, Math.min(1.0, path.indexerLoad), path.indexerJam);
        referee.step(endNs, clock, robot, controlled(), opponentNectar());
        long end = clock.endNs();
        if (end != MatchTimeline.UNSET && !referee.assessed && endNs >= end + (long) (REST_S * 1e9)) {
            referee.assessEnd(this, endNs);
        }
    }

    private void land(Ball b) {
        if (b.landsInCell) {
            b.where = Ball.Where.CELL;
            hives.addToUpCell(b.landHive, b.piece, b.color, b.landNs, spill);
        } else {
            b.where = Ball.Where.FLOOR;
            b.missedCapture = false;
            keepInField(b);
        }
    }

    private void stepFloor(double h) {
        double c = StrictMath.cos(robot.headingRad());
        double s = StrictMath.sin(robot.headingRad());
        double half = IntakeCapture.HALF_LENGTH_M;
        for (Ball b : balls) {
            if (b.where != Ball.Where.FLOOR) {
                continue;
            }
            // roll
            double v = Math.hypot(b.vx, b.vy);
            if (v > 0.0) {
                double decel = physical ? ROLL_CRR * G + ROLL_VISCOUS_PER_S * v : ROLL_DECEL;
                double nv = Math.max(0.0, v - decel * h);
                b.vx *= nv / v;
                b.vy *= nv / v;
                b.x += b.vx * h;
                b.y += b.vy * h;
            }
            if (physical) {
                keepInFieldPhysical(b);
            } else {
                keepInField(b);
            }
            // the intake mouth
            boolean inZone = IntakeCapture.inZone(b, robot);
            if (inZone) {
                if (capture.tryCapture(b, robot, path, nowNs)) {
                    continue;
                }
            } else {
                b.missedCapture = false;
            }
            // the robot's footprint pushes the ball out
            double dx = b.x - robot.xM();
            double dy = b.y - robot.yM();
            double fx = c * dx + s * dy;
            double fy = -s * dx + c * dy;
            double lim = half + b.radius();
            if (Math.abs(fx) < lim && Math.abs(fy) < lim) {
                double px = lim - Math.abs(fx);
                double py = lim - Math.abs(fy);
                double nlx = 0.0;
                double nly = 0.0;
                if (px < py) {
                    nlx = Math.signum(fx == 0.0 ? 1.0 : fx);
                    fx = nlx * lim;
                } else {
                    nly = Math.signum(fy == 0.0 ? 1.0 : fy);
                    fy = nly * lim;
                }
                b.x = robot.xM() + c * fx - s * fy;
                b.y = robot.yM() + s * fx + c * fy;
                double rx = b.x - robot.xM();
                double ry = b.y - robot.yM();
                double sx = robot.vxMps() - robot.omegaRadPerS() * ry;
                double sy = robot.vyMps() + robot.omegaRadPerS() * rx;
                if (physical) {
                    // the ball leaves at the surface speed plus ROBOT_COR of the approach
                    bounce(b, c * nlx - s * nly, s * nlx + c * nly, sx, sy, ROBOT_COR);
                    keepInFieldPhysical(b);
                } else {
                    // the ball takes the robot's surface velocity at the contact
                    b.vx = sx;
                    b.vy = sy;
                    keepInField(b);
                }
            }
        }
    }

    /**
     * Bounce off a moving surface (normal n, velocity s): reverse the approach part with restitution {@code cor},
     * keep the slide.
     */
    public static void bounce(Ball b, double nx, double ny, double sx, double sy, double cor) {
        double rvx = b.vx - sx;
        double rvy = b.vy - sy;
        double vn = rvx * nx + rvy * ny;
        if (vn < 0.0) {
            b.vx -= (1.0 + cor) * vn * nx;
            b.vy -= (1.0 + cor) * vn * ny;
        }
    }

    /** The physical mode's wall bounce: {@link #WALL_COR} across the wall, {@link #WALL_TANGENT_KEEP} along it. */
    public static void keepInFieldPhysical(Ball b) {
        double r = b.radius();
        double lo = FieldConfig.FIELD_RAIL_INSET_M + r;
        double hi = FieldConfig.FIELD_SIZE_M - lo;
        if (b.x < lo) {
            b.x = lo;
            if (b.vx < 0.0) {
                b.vx = -b.vx * WALL_COR;
                b.vy *= WALL_TANGENT_KEEP;
            }
        } else if (b.x > hi) {
            b.x = hi;
            if (b.vx > 0.0) {
                b.vx = -b.vx * WALL_COR;
                b.vy *= WALL_TANGENT_KEEP;
            }
        }
        if (b.y < lo) {
            b.y = lo;
            if (b.vy < 0.0) {
                b.vy = -b.vy * WALL_COR;
                b.vx *= WALL_TANGENT_KEEP;
            }
        } else if (b.y > hi) {
            b.y = hi;
            if (b.vy > 0.0) {
                b.vy = -b.vy * WALL_COR;
                b.vx *= WALL_TANGENT_KEEP;
            }
        }
    }

    // ---- agents

    /** An arena agent's intake took {@code b}; false when it was not on the floor. */
    public boolean agentCapture(Ball b) {
        if (b.where != Ball.Where.FLOOR) {
            return false;
        }
        b.where = Ball.Where.NONE;
        b.vx = 0.0;
        b.vy = 0.0;
        return true;
    }

    /** An agent's shot landed in {@code hive}'s up CELL; returns true when it tips. */
    public boolean agentShotInCell(int hive, int piece, Alliance color, long tNs) {
        return hives.addToUpCell(hive, piece, color, tNs, spill);
    }

    private static void keepInField(Ball b) {
        double r = b.radius();
        double lo = FieldConfig.FIELD_RAIL_INSET_M + r;
        double hi = FieldConfig.FIELD_SIZE_M - lo;
        if (b.x < lo) {
            b.x = lo;
            b.vx = Math.abs(b.vx) * WALL_COR;
        } else if (b.x > hi) {
            b.x = hi;
            b.vx = -Math.abs(b.vx) * WALL_COR;
        }
        if (b.y < lo) {
            b.y = lo;
            b.vy = Math.abs(b.vy) * WALL_COR;
        } else if (b.y > hi) {
            b.y = hi;
            b.vy = -Math.abs(b.vy) * WALL_COR;
        }
    }

    // ---- reads

    /** Balls CONTROLLED by our robot: the path plus the shovel bed (G407). */
    public int controlled() {
        return path.count + drain.bedBalls;
    }

    /** Opponent NECTAR in our path (G408). */
    public int opponentNectar() {
        Alliance opp = ours == Alliance.RED ? Alliance.BLUE : Alliance.RED;
        return path.countOf(Ball.NECTAR, opp);
    }

    /** S1 read at {@code tNs} (fills {@link #s1()}). */
    public S1Model readS1(long tNs) {
        s1.read(path, tNs);
        return s1;
    }

    /** S2 reads blocked whatever the lane holds (a dirty or unplugged beam). */
    public boolean s2StuckBlocked;

    /** S2 at {@code tNs} (exact to the physics step). */
    public boolean s2BlockedAt(long tNs) {
        return s2StuckBlocked || path.s2BlockedAt(tNs);
    }

    /** Floor balls now. */
    public int floorCount() {
        int n = 0;
        for (Ball b : balls) {
            if (b.where == Ball.Where.FLOOR) {
                n++;
            }
        }
        return n;
    }

    /** The end-of-match assessment now (a scenario that stops early). */
    public void assessNow() {
        referee.assessEnd(this, nowNs);
    }

    /** A hash of the ball state (for {@code SimWorld.stateHash} with balls on). */
    public long hash() {
        long h = 1125899906842597L;
        for (Ball b : balls) {
            if (b.where == Ball.Where.NONE) {
                continue;
            }
            h = 31 * h + b.where.ordinal();
            h = 31 * h + Double.doubleToLongBits(b.where == Ball.Where.PATH ? b.s : b.x);
            h = 31 * h + Double.doubleToLongBits(b.y);
        }
        h = 31 * h + Double.doubleToLongBits(gate.angleRad);
        return h;
    }

    public long nowNs() {
        return nowNs;
    }

    public int size() {
        return CAPACITY;
    }

    public Ball ball(int i) {
        return balls[i];
    }

    public RobotTruth robot() {
        return robot;
    }

    public Hives hives() {
        return hives;
    }

    public IndexerPath path() {
        return path;
    }

    public GateCrankTruth gate() {
        return gate;
    }

    public S1Model s1() {
        return s1;
    }

    public IntakeCapture capture() {
        return capture;
    }

    public FlowerDrain drain() {
        return drain;
    }

    public BallLaunch launcher() {
        return launcher;
    }

    public HumanPlayer human() {
        return human;
    }

    public Referee referee() {
        return referee;
    }
}
