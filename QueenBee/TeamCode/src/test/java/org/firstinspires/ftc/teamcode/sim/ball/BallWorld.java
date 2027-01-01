package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimTruth;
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
    /** A tipped CELL's balls leave the HIVE's side at this speed (m/s), least and most [est]. */
    public static final double SPILL_MIN_MPS = 0.3;
    public static final double SPILL_MAX_MPS = 1.0;
    /** A ball's restitution off a robot's side [est]. */
    public static final double ROBOT_COR = 0.3;
    /** A plain ball meeting a wall faster than this (m/s) bounces in 3D, spin and all. */
    private static final double WALL_LIVE_MPS = 0.1;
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
            if (!Double.isNaN(b.riseMps)) { // the column already worked out its climb
                robot.flywheelAfterLaunch(launcher.launch(b, robot, hives, t, Math.max(0.0, b.riseMps)));
                return;
            }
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
            double ahead = IntakeCapture.HALF_LENGTH_M + b.radius() + 0.005 + Math.max(0.0, b.offX);
            b.where = Ball.Where.FLOOR;
            b.lively = false;
            b.x = robot.xM() + ahead * c - b.offY * s;
            b.y = robot.yM() + ahead * s + b.offY * c;
            b.z = b.radius();
            b.ux = 0.0;
            b.uy = 0.0;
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
            if (air == null) {
                return spawn(Ball.NECTAR, a, x, y) != null;
            }
            Ball b = taken(x, y) ? null : free();
            if (b == null) {
                return false;
            }
            b.set(Ball.NECTAR, a, Ball.Where.FLIGHT, x, y);
            handDown(b);
            return true;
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
        path.kickShare = launcher.truth.kickShare;
        path.rubMps2 = launcher.truth.climbRub * G;
        path.airPerM[0] = launcher.dragPerM(Ball.POLLEN);
        path.airPerM[1] = launcher.dragPerM(Ball.NECTAR);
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
            if (b.where == Ball.Where.NONE || b.where == Ball.Where.CELL) {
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
        double y = mid + side * (FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 + spillRng.nextDouble() * (physical ? 0.2 : SPILL_REACH_M));
        Ball b = spawn(piece, color, x, y);
        if (b != null) {
            if (physical) {
                b.vy = side * (SPILL_MIN_MPS + spillRng.nextDouble() * (SPILL_MAX_MPS - SPILL_MIN_MPS));
                b.vx = (spillRng.nextDouble() - 0.5) * 0.6;
            }
            keepInField(b);
        }
    }

    // ---- other robots and people

    private final RobotTruth.Simple[] others = {new RobotTruth.Simple(), new RobotTruth.Simple(),
            new RobotTruth.Simple(), new RobotTruth.Simple()};
    private final double[] otherHalf = new double[4];
    private int otherCount;

    /** Another robot's place and motion now: a solid box to every ball. */
    public void other(int i, double x, double y, double headingRad, double vx, double vy, double omega, double halfM) {
        RobotTruth.Simple o = others[i];
        o.x = x;
        o.y = y;
        o.heading = headingRad;
        o.vx = vx;
        o.vy = vy;
        o.omega = omega;
        otherHalf[i] = halfM;
        otherCount = Math.max(otherCount, i + 1);
    }

    private boolean robotOver(double x, double y) {
        double r = 0.5 * FieldConfig.PIECE_NECTAR_DIAMETER_M + 0.01;
        boolean over = AirPhysics.inside(robot, x, y, IntakeCapture.HALF_LENGTH_M + r);
        for (int i = 0; i < otherCount; i++) {
            over |= AirPhysics.inside(others[i], x, y, otherHalf[i] + r);
        }
        return over;
    }

    /** True with a robot or another ball in the way of a hand over (x, y). */
    private boolean taken(double x, double y) {
        for (Ball b : balls) {
            if ((b.where == Ball.Where.FLOOR || b.where == Ball.Where.FLIGHT)
                    && Math.hypot(b.x - x, b.y - y) < b.radius() + 0.5 * FieldConfig.PIECE_NECTAR_DIAMETER_M) {
                return true;
            }
        }
        return robotOver(x, y);
    }

    /** A person lets {@code b} go just above the tiles at its x and y. */
    private void handDown(Ball b) {
        b.where = Ball.Where.FLIGHT;
        rise(b);
        b.fly.launch(b.x, b.y, b.radius() + SimTruth.HAND_M, 0, 0, 0, 0, 0, 0);
        b.fly.tS = 1.0;
        b.z = b.fly.s[2];
    }

    /** Balls that left the field: NECTAR goes back to its human player, POLLEN is put down where it left by field staff. */
    private void bringBack() {
        double[] w = SimTruth.wall;
        for (Ball b : balls) {
            if (b.where != Ball.Where.OUT) {
                continue;
            }
            if (b.piece == Ball.NECTAR) {
                b.where = Ball.Where.NONE;
                human.returned[b.color == Alliance.RED ? 0 : 1]++;
                continue;
            }
            double in = b.radius() + 0.01;
            double x = Math.max(w[0] + in, Math.min(w[1] - in, b.x));
            double y = Math.max(w[2] + in, Math.min(w[3] - in, b.y));
            if (!taken(x, y)) {
                b.set(b.piece, b.color, Ball.Where.FLIGHT, x, y);
                handDown(b);
            }
        }
    }

    /** Gives {@code b} a live body where it is, with its floor motion. */
    private void rise(Ball b) {
        if (b.bodyPiece != b.piece) {
            launcher.body(b);
            b.bodyPiece = b.piece;
        }
        double r = b.radius();
        b.fly.launch(b.x, b.y, r, b.vx, b.vy, 0.0, -b.uy / r, b.ux / r, 0.0);
        b.fly.tS = 1.0;
        b.z = r;
        b.asleep = false;
    }

    /** The balls' true values in this match. */
    public ShotTruthWorld truth() {
        return launcher.truth;
    }

    static boolean meetsWall(Ball b, double h) {
        double r = b.radius() + 2.0 * h * Math.hypot(b.vx, b.vy);
        double[] w = SimTruth.wall;
        return b.vx < -WALL_LIVE_MPS && b.x < w[0] + r || b.vx > WALL_LIVE_MPS && b.x > w[1] - r
                || b.vy < -WALL_LIVE_MPS && b.y < w[2] + r || b.vy > WALL_LIVE_MPS && b.y > w[3] - r;
    }

    /** Floor balls about to hit a wall, a ball, a FLOWER, or the HIVE frame become live bodies, so every hit is in 3D. */
    private void stirFloor(double h) {
        for (Ball b : balls) {
            if (b.where != Ball.Where.FLOOR || b.lively) {
                continue;
            }
            if (air.stirred(b, 0.02, h, robot) || meetsWall(b, h)) {
                rise(b);
                b.lively = true;
            }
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
        gate.command(robot.gateDeg());
        gate.step(robot.gatePower(), h);
        open();
        stepFloor(h);
        if (air != null) {
            stirFloor(h);
            path.pinchS = IndexerPath.pinchS(robot.liftM());
        }
        path.padsClamped = robot.padsClamped();
        path.step(h, endNs, robot.intakeSurfaceMps(), robot.indexerSurfaceMps(), gate, sink);
        if (endNs >= climbEndNs) {
            reachWheels(endNs);
        }
        s1.sample(path, endNs);
        for (Ball b : balls) {
            if (air == null && b.where == Ball.Where.FLIGHT && endNs >= b.landNs) {
                land(b);
            }
        }
        if (air != null) {
            air.step(h, endNs, robot);
            bringBack();
            launcher.made = air.made;
            drain.count(balls, robot, path, endNs);
        } else {
            drain.step(h, endNs, robot, path, feed);
        }
        human.step(endNs, clock, hives, place);
        robot.rollerLoads(Math.min(1.0, path.intakeLoad), false, Math.min(1.0, path.indexerLoad), path.indexerJam);
        referee.step(endNs, clock, robot, controlled(), opponentNectar());
        if (air != null) {
            referee.balls(endNs, clock, air);
        }
        long end = clock.endNs();
        if (end != MatchTimeline.UNSET && !referee.assessed && endNs >= end + (long) (REST_S * 1e9)) {
            referee.assessEnd(this, endNs);
        }
    }

    private AirPhysics air;

    /** The live 3D bodies, or null outside the physical mode. */
    public AirPhysics air() {
        return air;
    }

    /** Gives a test ball its live body. */
    void body(Ball b) {
        launcher.body(b);
        b.bodyPiece = b.piece;
        b.asleep = false;
    }

    /** Sets the staged balls in place before the first step or the first look, whichever comes first. */
    public void open() {
        if (physical && air == null) {
            startAir(nowNs);
        }
    }

    /** How deep a ball in play is in a solid (m), for the checks; only in the physical mode. */
    public double depth(Ball b) {
        return air.depth(b, robot);
    }

    private void startAir(long tNs) {
        air = new AirPhysics(balls, hives, tNs, launcher.truth);
        air.others = others;
        air.otherHalf = otherHalf;
        launcher.live = true;
        int[] in = new int[3];
        for (int h = 0; h < 2; h++) {
            hives.cellContents(h, hives.audUpAt(h, tNs), tNs, in);
            int all = in[0] + in[1] + in[2];
            for (int i = 0; i < all; i++) {
                Ball b = free();
                b.set(i < in[0] ? Ball.POLLEN : Ball.NECTAR, i < in[0] + in[1] ? Alliance.RED : Alliance.BLUE,
                        Ball.Where.HIVE, 0.0, 0.0);
                body(b);
                air.stage(b, h, (h == Hives.RED ? 1.0 : -1.0) * (SimTruth.STAGE_X0 + i % 5 * SimTruth.STAGE_PITCH),
                        i / 5 * SimTruth.STAGE_PITCH);
            }
        }
        for (int f = 0; f < FlowerDrain.FLOWERS; f++) {
            for (int i = 0; i < drain.pollen[f]; i++) {
                Ball b = free();
                b.set(Ball.POLLEN, Alliance.RED, Ball.Where.FLOWER, 0.0, 0.0);
                body(b);
                air.stack(b, f, i);
            }
        }
        air.settle(tNs);
        hives.attach(air);
    }

    private void land(Ball b) {
        if (b.landsInCell) {
            b.where = Ball.Where.CELL;
            hives.addToUpCell(b.landHive, b.piece, b.color, b.landNs, spill);
        } else {
            b.where = Ball.Where.FLOOR;
            b.missedCapture = false;
            if (physical) {
                b.vx = b.landVx;
                b.vy = b.landVy;
            }
            keepInField(b);
        }
    }

    /** Floor friction on a sliding ball: it slows the slide and spins the ball up until it rolls. */
    private void slide(Ball b, double h) {
        double k = SimTruth.BALL_K[b.piece];
        double sx = b.vx - b.ux;
        double sy = b.vy - b.uy;
        double slip = Math.hypot(sx, sy);
        double dv = launcher.truth.muTile * G * h;
        if (slip <= dv * (1.0 + 1.0 / k)) {
            b.vx = (b.vx + k * b.ux) / (1.0 + k);
            b.vy = (b.vy + k * b.uy) / (1.0 + k);
            b.ux = b.vx;
            b.uy = b.vy;
        } else {
            b.vx -= dv * sx / slip;
            b.vy -= dv * sy / slip;
            b.ux += dv / k * sx / slip;
            b.uy += dv / k * sy / slip;
        }
    }

    private void stepFloor(double h) {
        for (Ball b : balls) {
            if (b.where != Ball.Where.FLOOR) {
                continue;
            }
            if (b.lively) {
                if (IntakeCapture.clear(b, robot)) {
                    b.missedCapture = false;
                } else if (IntakeCapture.inZone(b, robot) && b.z < b.radius() + 0.03) {
                    capture.tryCapture(b, robot, path, nowNs);
                }
                continue;
            }
            // roll
            if (physical) {
                slide(b, h);
            }
            double v = Math.hypot(b.vx, b.vy);
            if (v > 0.0) {
                double decel = physical ? launcher.truth.crrTile * G + launcher.dragPerM(b.piece) / (1.0 + SimTruth.BALL_K[b.piece]) * v * v : ROLL_DECEL;
                double nv = Math.max(0.0, v - decel * h);
                b.vx *= nv / v;
                b.vy *= nv / v;
                b.ux *= nv / v;
                b.uy *= nv / v;
                b.x += b.vx * h;
                b.y += b.vy * h;
            }
            if (physical) {
                keepInFieldPhysical(b);
            } else {
                keepInField(b);
            }
            // the intake mouth
            if (IntakeCapture.inZone(b, robot)) {
                if (capture.tryCapture(b, robot, path, nowNs)) {
                    continue;
                }
            } else if (IntakeCapture.clear(b, robot)) {
                b.missedCapture = false;
            }
            robotOnBall(b);
        }
    }

    // ---- the robots against the balls

    private final double[] out = new double[3];

    /** Out of a robot's square of half side {@code half} for a ball at (fx, fy) in its frame: the direction and the depth. */
    public static boolean outOfBox(double fx, double fy, double half, double r, double[] out) {
        double ex = fx - Math.max(-half, Math.min(half, fx));
        double ey = fy - Math.max(-half, Math.min(half, fy));
        double e = Math.sqrt(ex * ex + ey * ey);
        if (e >= r) {
            return false;
        }
        if (e > 1e-9) {
            out[0] = ex / e;
            out[1] = ey / e;
            out[2] = r - e;
        } else {
            boolean x = half - Math.abs(fx) < half - Math.abs(fy);
            out[0] = !x ? 0.0 : fx < 0.0 ? -1.0 : 1.0;
            out[1] = x ? 0.0 : fy < 0.0 ? -1.0 : 1.0;
            out[2] = r + half - Math.abs(x ? fx : fy);
        }
        return true;
    }

    /** The same for our robot, whose open mouth lets a ball in to the roller; field-frame direction. */
    private boolean outOfUs(Ball b) {
        double c = StrictMath.cos(robot.headingRad());
        double s = StrictMath.sin(robot.headingRad());
        double dx = b.x - robot.xM();
        double dy = b.y - robot.yM();
        double fx = c * dx + s * dy;
        double fy = -s * dx + c * dy;
        double r = b.radius();
        double lim = IntakeCapture.HALF_LENGTH_M + r;
        if (Math.abs(fx) >= lim || Math.abs(fy) >= lim) {
            return false;
        }
        double touch = IntakeCapture.touchX(r);
        boolean mouth = IntakeCapture.openTo(b, robot) && fx > touch - r;
        if (mouth) {
            boolean skirt = IntakeCapture.outOfSkirt(fx, fy, r, out);
            if (Math.abs(fy) <= IntakeCapture.MOUTH_HALF_WIDTH_M && (!skirt || touch - fx > out[2])) {
                out[0] = 1.0;                            // in the open mouth a ball goes in to the roller
                out[1] = 0.0;
                out[2] = touch - fx;
            } else if (!skirt) {
                return false;
            }
        } else if (!outOfBox(fx, fy, IntakeCapture.HALF_LENGTH_M, r, out)) {
            return false;
        }
        double nx = c * out[0] - s * out[1];
        out[1] = s * out[0] + c * out[1];
        out[0] = nx;
        return out[2] > 0.0;
    }

    /** Our robot pushes plain floor ball {@code b} out of its footprint. */
    public void robotOnBall(Ball b) {
        if (!outOfUs(b)) {
            return;
        }
        b.driven = true;
        b.x += out[2] * out[0];
        b.y += out[2] * out[1];
        double sx = robot.vxMps() - robot.omegaRadPerS() * (b.y - robot.yM());
        double sy = robot.vyMps() + robot.omegaRadPerS() * (b.x - robot.xM());
        if (physical) {
            // the ball leaves at the surface speed plus ROBOT_COR of the approach
            bounce(b, out[0], out[1], sx, sy, ROBOT_COR);
            keepInFieldPhysical(b);
        } else {
            b.vx = sx;                                   // the ball takes the robot's surface velocity at the contact
            b.vy = sy;
            keepInField(b);
        }
    }

    /** Balls held against something: each presses on a robot with its squash. */
    public int presses;
    /** The robot each presses on: 0 ours, 1 and up the agents. */
    public final int[] pressOn = new int[8 * CAPACITY];
    /** Direction it pushes the robot, the point, and the squash (m), five per press. */
    public final double[] press = new double[5 * 8 * CAPACITY];

    /** Records a press. */
    public void press(int on, double nx, double ny, double px, double py, double depth) {
        if (depth < 1e-5 || presses >= pressOn.length) {
            return;
        }
        pressOn[presses] = on;
        int k = 5 * presses++;
        press[k] = nx;
        press[k + 1] = ny;
        press[k + 2] = px;
        press[k + 3] = py;
        press[k + 4] = depth;
    }

    /** What floor ball {@code b} could not be moved out of our robot presses back on it. */
    public void pressUs(Ball b) {
        if (b.z < SimTruth.BASE_TOP_M && outOfUs(b)) {
            press(0, -out[0], -out[1], b.x - b.radius() * out[0], b.y - b.radius() * out[1], out[2]);
        }
        if (air != null && air.bedPress(b, robot, out)) {
            press(0, -out[0], -out[1], b.x - b.radius() * out[0], b.y - b.radius() * out[1], out[2]);
        }
    }

    /** The balls in our mouth within reach of one outside: they move with the robot, and push what they touch. */
    public void mouthBalls(boolean press) {
        double c = StrictMath.cos(robot.headingRad());
        double s = StrictMath.sin(robot.headingRad());
        double[] w = SimTruth.wall;
        for (int i = path.count - 1; i >= 0; i--) {
            Ball p = path.balls[i];
            double r = p.radius();
            double off = 1.0 - Math.max(0.0, Math.min(1.0, p.s / IndexerPath.MOUTH_DRIVE_END_S));
            double fx = IndexerPath.xAt(p.s) + off * p.offX;
            if (fx + 3.0 * r <= IntakeCapture.HALF_LENGTH_M) {
                break;
            }
            double x = robot.xM() + c * fx - s * off * p.offY;
            double y = robot.yM() + s * fx + c * off * p.offY;
            if (press) {
                press(0, 1.0, 0.0, x - r, y, w[0] + r - x);
                press(0, -1.0, 0.0, x + r, y, x + r - w[1]);
                press(0, 0.0, 1.0, x, y - r, w[2] + r - y);
                press(0, 0.0, -1.0, x, y + r, y + r - w[3]);
            }
            for (Ball b : balls) {
                if (b.where != Ball.Where.FLOOR) {
                    continue;
                }
                double dx = b.x - x;
                double dy = b.y - y;
                double dz = b.z - r;
                double rr = r + b.radius();
                double flat = Math.sqrt(dx * dx + dy * dy);
                double in = Math.sqrt(Math.max(0.0, rr * rr - dz * dz)) - flat;
                if (in <= 0.0 || flat < 1e-9) {
                    continue;
                }
                double nx = dx / flat;
                double ny = dy / flat;
                if (press) {
                    press(0, -nx, -ny, x + r * nx, y + r * ny, in);
                    continue;
                }
                b.driven = true;
                b.x += in * nx;
                b.y += in * ny;
                if (b.lively) {
                    b.fly.s[0] = b.x;
                    b.fly.s[1] = b.y;
                    b.vx = b.fly.s[3];
                    b.vy = b.fly.s[4];
                }
                bounce(b, nx, ny, robot.vxMps() - robot.omegaRadPerS() * (y - robot.yM()),
                        robot.vyMps() + robot.omegaRadPerS() * (x - robot.xM()), launcher.truth.corPlastic);
                if (b.lively) {
                    b.fly.s[3] = b.vx;
                    b.fly.s[4] = b.vy;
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

    /** The physical mode's wall: a bounce with friction along it. With live balls a fast one never gets here ({@link #meetsWall}). */
    public static void keepInFieldPhysical(Ball b) {
        double r = b.radius();
        double[] w = SimTruth.wall;
        if (b.x < w[0] + r || b.x > w[1] - r) {
            boolean in = b.x < w[0] + r ? b.vx < 0.0 : b.vx > 0.0;
            b.x = b.x < w[0] + r ? w[0] + r : w[1] - r;
            if (in) {
                b.vy = alongWall(b, b.vx, b.vy);
                b.vx = offWall(b.vx);
            }
        }
        if (b.y < w[2] + r || b.y > w[3] - r) {
            boolean in = b.y < w[2] + r ? b.vy < 0.0 : b.vy > 0.0;
            b.y = b.y < w[2] + r ? w[2] + r : w[3] - r;
            if (in) {
                b.vx = alongWall(b, b.vy, b.vx);
                b.vy = offWall(b.vy);
            }
        }
    }

    private static double offWall(double v) {
        return Math.abs(v) > WALL_LIVE_MPS ? -SimTruth.PLASTIC_COR[1] * v : 0.0;
    }

    /** The speed along a wall after a hit at {@code across}: friction slows it, at most until it rolls on the wall. */
    private static double alongWall(Ball b, double across, double along) {
        double k = SimTruth.BALL_K[b.piece];
        double grip = SimTruth.WALL_MU[1] * Math.abs(across - offWall(across));
        return along - Math.signum(along) * Math.min(grip, Math.abs(along) * k / (1.0 + k));
    }

    // ---- agents

    /** An arena agent's intake took {@code b}; false when it was not on the floor. */
    public boolean agentCapture(Ball b) {
        if (b.where != Ball.Where.FLOOR) {
            return false;
        }
        b.where = Ball.Where.NONE;
        b.lively = false;
        b.vx = 0.0;
        b.vy = 0.0;
        return true;
    }

    /** An agent's shot into {@code hive}'s up CELL: a real ball with live physics, else counted; true when the count tips it. */
    public boolean agentShotInCell(int hive, int piece, Alliance color, long tNs) {
        if (air == null) {
            return hives.addToUpCell(hive, piece, color, tNs, spill);
        }
        Ball b = spawn(piece, color, 0.0, 0.0);
        if (b != null) {
            body(b);
            air.drop(b, hive);
        }
        return false;
    }

    private static void keepInField(Ball b) {
        double r = b.radius();
        double[] w = SimTruth.wall;
        if (b.x < w[0] + r) {
            b.x = w[0] + r;
            b.vx = Math.abs(b.vx) * WALL_COR;
        } else if (b.x > w[1] - r) {
            b.x = w[1] - r;
            b.vx = -Math.abs(b.vx) * WALL_COR;
        }
        if (b.y < w[2] + r) {
            b.y = w[2] + r;
            b.vy = Math.abs(b.vy) * WALL_COR;
        } else if (b.y > w[3] - r) {
            b.y = w[3] - r;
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

    /** S1's last finished measurement. */
    public S1Model readS1() {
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
