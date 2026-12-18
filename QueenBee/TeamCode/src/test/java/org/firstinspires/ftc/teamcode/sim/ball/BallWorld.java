package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;

import java.util.SplittableRandom;

/**
 * The match sim's balls (TEST-PLAN.md 6.3 to 6.5; M5-PLAN.md 8): every POLLEN and NECTAR on the floor, in our robot's
 * path, on the shovel bed, in flight, and in the HIVE CELLs, stepped with the physics step by {@code SimWorld} when its
 * ball-world option is on. Truth only: robot code sees the balls through S1, S2, the roller currents, and the wheel
 * dip.
 *
 * <p>Each step, in order: the gate crank turns; floor balls roll, bounce off the walls, meet the intake mouth
 * ({@link IntakeCapture}), and are pushed by the robot; the path moves ({@link IndexerPath}) and hands launches to
 * {@link BallLaunch} and ejections to the floor; flights land (a CELL arrival goes to the HIVE, which may tip and spill);
 * the FLOWER drain feeds the path ({@link FlowerDrain}); the human players enter NECTAR ({@link HumanPlayer}); the
 * roller loads go back to the plants; the referee checks the step ({@link Referee}).
 *
 * <p>Seeded: one root seed splits into fixed streams for capture, S1, the gate, the drain, the shot truth, and the spill.
 * Preallocated: {@link #CAPACITY} balls, no allocation per step.
 */
public final class BallWorld {
    /** Ball slots (40 POLLEN, 16 NECTAR, spares for spills). */
    public static final int CAPACITY = 72;
    /** Floor rolling deceleration (m/s^2) [est]. */
    public static final double ROLL_DECEL = 0.6;
    /** Wall and robot bounce restitution [est]. */
    public static final double WALL_COR = 0.4;
    /** How far a tipped CELL's balls land from the HIVE's side, up to (m): 40 in [est, TEST-PLAN.md 6.5]. */
    public static final double SPILL_REACH_M = 40.0 * 0.0254;
    /** The end-of-match assessment waits this long after 0:00 for the field to come to rest (s) [est]. */
    public static final double REST_S = 1.0;
    /** Ejected balls leave the mouth at this speed (m/s) [est]. */
    public static final double EJECT_MPS = 0.6;

    // AUTONOMY.md 11.1 physical mode (lane D; off by default, so every older run is unchanged)
    /** Rolling resistance coefficient on the tiles (a share of g) [est, MEASURE: roll-out on foam tiles]. */
    public static final double ROLL_CRR = 0.05;
    /** Speed-proportional rolling loss (1/s) [est]: the tile foam's damping. */
    public static final double ROLL_VISCOUS_PER_S = 0.15;
    /** A ball's restitution off a robot's side [est]. */
    public static final double ROBOT_COR = 0.3;
    /** Share of a ball's speed along a wall kept after a wall bounce [est]. */
    public static final double WALL_TANGENT_KEEP = 0.9;
    static final double G = 9.80665;

    /**
     * The physical mode (AUTONOMY.md 11.1, set by the sim arena): floor balls lose speed by rolling resistance plus a
     * speed-proportional loss instead of the fixed slide, and our robot's sides bounce them with {@link #ROBOT_COR}
     * instead of carrying them at the surface speed. Capture, the path, launches, the drain, the human players, and the
     * referee are the same in both modes. The arena adds ball-ball, ball-agent, and ball-HIVE contact on top.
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
    /** Balls that left the field. */
    public int outOfField;

    private final IndexerPath.Sink sink = new IndexerPath.Sink() {
        @Override
        public void launch(Ball b, long t) {
            double after = launcher.launch(b, robot, hives, t, Math.max(0.0, robot.indexerSurfaceMps()));
            robot.flywheelAfterLaunch(after);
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
     * @param seed   the ball world's root seed (split after every other sim stream)
     * @param robot  the robot's truth
     * @param hives  the HIVEs (the {@code HivePlant})
     * @param ours   our alliance (the referee's side)
     * @param kind   the shot truth world (NOMINAL or DRAWN)
     * @param spread per-seed spreads on (gate rate, release angle, drain slope and interval)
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

    // ---------------------------------------------------------------- set-up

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

    // ---------------------------------------------------------------- step

    /** One physics step of {@code h} seconds ending at {@code endNs}. */
    public void step(double h, long endNs) {
        nowNs = endNs;
        gate.step(robot.gatePower(), h);
        stepFloor(h);
        path.step(h, endNs, robot.intakeSurfaceMps(), robot.indexerSurfaceMps(), gate, sink);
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
                    // a bounce off the robot's side: the ball leaves at the surface speed plus ROBOT_COR of the approach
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
     * A ball bouncing off a moving surface with outward unit normal (nx, ny) and surface velocity (sx, sy): the
     * approach part of the relative velocity is reversed with restitution {@code cor}; the slide along it is kept.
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
        double size = FieldConfig.FIELD_SIZE_M;
        if (b.x < r) {
            b.x = r;
            if (b.vx < 0.0) {
                b.vx = -b.vx * WALL_COR;
                b.vy *= WALL_TANGENT_KEEP;
            }
        } else if (b.x > size - r) {
            b.x = size - r;
            if (b.vx > 0.0) {
                b.vx = -b.vx * WALL_COR;
                b.vy *= WALL_TANGENT_KEEP;
            }
        }
        if (b.y < r) {
            b.y = r;
            if (b.vy < 0.0) {
                b.vy = -b.vy * WALL_COR;
                b.vx *= WALL_TANGENT_KEEP;
            }
        } else if (b.y > size - r) {
            b.y = size - r;
            if (b.vy > 0.0) {
                b.vy = -b.vy * WALL_COR;
                b.vx *= WALL_TANGENT_KEEP;
            }
        }
    }

    // ---------------------------------------------------------------- agents (AUTONOMY.md 11.1, the sim arena)

    /** An arena agent took {@code b} off the floor (its intake): the slot is freed. Returns false when not on the floor. */
    public boolean agentCapture(Ball b) {
        if (b.where != Ball.Where.FLOOR) {
            return false;
        }
        b.where = Ball.Where.NONE;
        b.vx = 0.0;
        b.vy = 0.0;
        return true;
    }

    /**
     * An arena agent's shot landed in {@code hive}'s up CELL at {@code tNs}: the HIVE counts it and may tip (a tip spills
     * the old up CELL the same way our shots do). Returns true when it tipped.
     */
    public boolean agentShotInCell(int hive, int piece, Alliance color, long tNs) {
        return hives.addToUpCell(hive, piece, color, tNs, spill);
    }

    private static void keepInField(Ball b) {
        double r = b.radius();
        double size = FieldConfig.FIELD_SIZE_M;
        if (b.x < r) {
            b.x = r;
            b.vx = Math.abs(b.vx) * WALL_COR;
        } else if (b.x > size - r) {
            b.x = size - r;
            b.vx = -Math.abs(b.vx) * WALL_COR;
        }
        if (b.y < r) {
            b.y = r;
            b.vy = Math.abs(b.vy) * WALL_COR;
        } else if (b.y > size - r) {
            b.y = size - r;
            b.vy = -Math.abs(b.vy) * WALL_COR;
        }
    }

    // ---------------------------------------------------------------- reads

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

    /** S2 at {@code tNs} (exact to the physics step). */
    public boolean s2BlockedAt(long tNs) {
        return path.s2BlockedAt(tNs);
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
