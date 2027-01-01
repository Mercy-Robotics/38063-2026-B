package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The ball path as one dimension from the robot's front to the wheels: the wheels drive a ball only where they touch it,
 * touching balls push each other, and the gate's finger stops them. It follows the CAD: the level lane, the elbow's arc,
 * and the column. S2 edges are exact to the step.
 */
public final class IndexerPath {
    /** The elbow's outer wall: its center (x, z) and radius (m; CAD). A POLLEN's center rolls along it at this radius less its own. */
    private static final double WALL_X_M = -0.015;
    private static final double WALL_Z_M = 0.1425;
    private static final double WALL_R_M = 0.1305;
    static final double ELBOW_R_M = WALL_R_M
            - 0.5 * org.firstinspires.ftc.teamcode.config.generated.FieldConfig.PIECE_POLLEN_DIAMETER_M;
    /** Where the lane meets the elbow, and the elbow the column. */
    static final double ELBOW_START_S = IntakeCapture.HALF_LENGTH_M - WALL_X_M;
    static final double ELBOW_END_S = ELBOW_START_S + 0.5 * Math.PI * ELBOW_R_M;
    /** Path position of a ball in the column: this plus its height above {@code COLUMN_SHAFT_Z_M}. */
    public static final double LANE_END_S = ELBOW_END_S - (WALL_Z_M - QbConfig.Indexer.COLUMN_SHAFT_Z_M);
    /** The intake motor drives a ball below this (m): halfway from its vectoring wheels to the lane shaft (CAD). */
    public static final double MOUTH_DRIVE_END_S = IntakeCapture.HALF_LENGTH_M
            - 0.5 * (QbConfig.Intake.S3_CENTER_X_M + QbConfig.Indexer.LANE_SHAFT_X_M);
    /** S1's window center (m; CAD x 40.5 mm) and half width (a 30 mm window,  [est]). */
    public static final double S1_S = IntakeCapture.HALF_LENGTH_M - 0.0495;
    public static final double S1_HALF_WINDOW_M = 0.015;
    /** S2's beam on the path (the CAD beam height up the column). */
    public static final double S2_S = LANE_END_S + (QbConfig.Indexer.S2_BEAM_Z_M - QbConfig.Indexer.COLUMN_SHAFT_Z_M);
    /** The wheels' pinch: a ball reaching this is launched (the column top). */
    public static final double LAUNCH_S = LANE_END_S + (QbConfig.Indexer.COLUMN_TOP_Z_M
            - QbConfig.Indexer.COLUMN_SHAFT_Z_M);
    /** The kicker's two 48 mm wheels: their axles' distance from the column's center line (CAD). */
    static final double KICKER_HALF_GAP_M = 0.0545;
    static final double KICKER_R_M = 0.024;

    /** Where the kicker lets a ball of radius {@code r} go: above it the ball flies free up the guides to the wheels. */
    static double kickS(double r) {
        double d = KICKER_R_M + r;
        return LANE_END_S + QbConfig.Indexer.KICKER_Z_M - QbConfig.Indexer.COLUMN_SHAFT_Z_M
                + Math.sqrt(d * d - KICKER_HALF_GAP_M * KICKER_HALF_GAP_M);
    }

    /** How far under the main shaft the top roller first touches a ball of radius {@code r} and pulls it in (m). */
    static double rollerReach(double r) {
        double d = 0.5 * QbConfig.Shooter.ROLLER_DIAMETER_M + r;
        double x = QbConfig.Shooter.ROLLER_REST_X_M;
        return Math.sqrt(d * d - x * x) - (QbConfig.Shooter.ROLLER_REST_Z_M - QbConfig.Shooter.MAIN_SHAFT_Z_M);
    }

    /** The climb above the kicker, set from the match's truth: its grip, the guides' rub (m/s^2), and the air (1/m). */
    double kickShare = 1.0;
    double rubMps2;
    final double[] airPerM = new double[2];

    /** Where the wheels take a ball now: {@link #LAUNCH_S}, or the real height with the lift in the physical mode. */
    double pinchS = LAUNCH_S;

    /** The wheels' height above the column with the lift at {@code liftM}, on the path. */
    static double pinchS(double liftM) {
        return LANE_END_S + QbConfig.Shooter.MAIN_SHAFT_Z_M + liftM - QbConfig.Indexer.COLUMN_SHAFT_Z_M;
    }

    /** A path position's robot-frame x (m). */
    public static double xAt(double s) {
        if (s <= ELBOW_START_S) {
            return IntakeCapture.HALF_LENGTH_M - s;
        }
        return WALL_X_M - ELBOW_R_M * (s >= ELBOW_END_S ? 1.0 : StrictMath.sin((s - ELBOW_START_S) / ELBOW_R_M));
    }

    /** A path position's height above the lane's center line (m). */
    public static double upAt(double s) {
        return s <= ELBOW_START_S ? 0.0 : s >= ELBOW_END_S ? s - ELBOW_END_S + ELBOW_R_M
                : ELBOW_R_M * (1.0 - StrictMath.cos((s - ELBOW_START_S) / ELBOW_R_M));
    }

    /** The nearest place to {@code s} for a ball behind (dir -1) or ahead (+1), centers {@code gap} apart in a straight line. */
    static double next(double s, double gap, int dir) {
        double near = s + dir * gap;
        if (Math.min(s, near) >= ELBOW_END_S || Math.max(s, near) <= ELBOW_START_S) {
            return near;
        }
        double x = xAt(s);
        double up = upAt(s);
        double far = s + 1.5 * dir * gap;                // the arc is never this much shorter across
        for (int i = 0; i < 20; i++) {
            double mid = 0.5 * (near + far);
            double dx = xAt(mid) - x;
            double dz = upAt(mid) - up;
            if (dx * dx + dz * dz < gap * gap) {
                near = mid;
            } else {
                far = mid;
            }
        }
        return far;
    }

    private double near(double s, double gap, int dir) {
        return straight ? s + dir * gap : next(s, gap, dir);
    }

    /** Most balls the path can hold. */
    public static final int MAX = 8;
    /** Edges kept for {@link #s2BlockedAt}. */
    static final int EDGE_RING = 64;
    /** Roller load per ball in its drive, as a share of free speed [est]. */
    public static final double LOAD_PER_BALL = 0.04;
    /** Extra load while a driven ball is held (at the gate or a wedge), share of free speed [est]. */
    public static final double LOAD_HELD = 0.10;

    /** The P1 rest position of a ball of radius {@code r} (top of the ball under the finger). */
    public static double p1(double r) {
        return LANE_END_S + (QbConfig.Indexer.GATE_FINGER_Z_LOW_M - r - QbConfig.Indexer.COLUMN_SHAFT_Z_M);
    }

    /**
     * The wheels on one side of the lane and elbow (x, z of their axles at rest, and how far off the middle the nearest
     * wheel's edge is, m) and the pinch wheels (|y|, z); CAD.
     */
    private static final double[][] LANE_WHEELS = {{0.07062, 0.09869, 0.0}, {0.01259, 0.10040, 0.0115}, {-0.04972, 0.11723, 0.009}};
    private static final double PINCH_Y_M = 0.0555;
    private static final double PINCH_Z_M = 0.160;
    private static final double WHEEL_R_M = 0.024;
    /** The lane's floor (m; CAD). */
    private static final double FLOOR_Z_M = 0.012;
    /** One wheel's pull on a ball before it slips (N): a 6 N float spring (3 to 10) times friction 0.6 (0.4 to 0.9) [est]. */
    static final double GRIP_N = Double.parseDouble(System.getProperty("ball.grip", "3.6"));
    /** A ball no wheel touches rolls on the smooth lane and slows by this (g) [est, 0.02 rolling free to 0.3 rubbing]. */
    static final double LANE_RUB_G = Double.parseDouble(System.getProperty("ball.laneRub", "0.05"));

    /** How many of a ball's sides a wheel drives at {@code s}: 1 in the lane and elbow, 2 in the column's wheels, or 0. */
    static int drivenSides(double s, double r) {
        double reach = WHEEL_R_M + r;
        if (s >= ELBOW_END_S - 0.02) {
            double z = s - LANE_END_S + QbConfig.Indexer.COLUMN_SHAFT_Z_M;
            if (Math.abs(z - PINCH_Z_M) < Math.sqrt(reach * reach - PINCH_Y_M * PINCH_Y_M)
                    || Math.abs(z - QbConfig.Indexer.KICKER_Z_M)
                    < Math.sqrt(reach * reach - KICKER_HALF_GAP_M * KICKER_HALF_GAP_M)) {
                return 2;
            }
        }
        double x = IntakeCapture.HALF_LENGTH_M - s;
        double z = FLOOR_Z_M + r;
        if (s > ELBOW_START_S) {
            double a = Math.min(1.0, (s - ELBOW_START_S) / (ELBOW_END_S - ELBOW_START_S)) * 0.5 * Math.PI;
            x = WALL_X_M - (WALL_R_M - r) * StrictMath.sin(a);
            z = WALL_Z_M - (WALL_R_M - r) * StrictMath.cos(a) + Math.max(0.0, s - ELBOW_END_S);
        }
        for (double[] w : LANE_WHEELS) {
            double dx = x - w[0];
            double dz = z - w[1];
            double touch = WHEEL_R_M + Math.sqrt(r * r - w[2] * w[2]);
            if (dx * dx + dz * dz < touch * touch) {
                return 1;
            }
        }
        return 0;
    }

    /** The path's slope at {@code s}: the sine of its climb. */
    private static double slope(double s) {
        return s <= ELBOW_START_S ? 0.0 : s >= ELBOW_END_S ? 1.0 : StrictMath.sin((s - ELBOW_START_S) / ELBOW_R_M);
    }

    /** A ball's path speed after {@code h}: a wheel on one side rolls it along the wall at half the wheel's speed. */
    private static double driven(Ball b, double wheelMps, int sides, double h) {
        double v = b.pathMps;
        if (sides > 0) {
            double most = sides * GRIP_N / b.massKg() * h;
            return v + Math.max(-most, Math.min(most, 0.5 * sides * wheelMps - v));
        }
        v -= BallWorld.G * slope(b.s) * h;
        double rub = LANE_RUB_G * BallWorld.G * h;
        return v > rub ? v - rub : v < -rub ? v + rub : 0.0;
    }

    /** The column's rear wall, which the balls ride (robot x, m; CAD). */
    static final double REAR_WALL_X_M = -0.147;
    static final double FINGER_THICK_M = QbConfig.Indexer.GATE_FINGER_Z_HIGH_M - QbConfig.Indexer.GATE_FINGER_Z_LOW_M;
    /**
     * The closing finger pushes a ball off when it meets it this high up (sine of the contact's slope), else it stalls:
     * sin(atan(2 mu)) for the finger's and the wall's friction. mu 0.3 [est, 0.2 to 0.5: 0.37 to 0.71].
     */
    static final double FINGER_SLIDE = Double.parseDouble(System.getProperty("ball.slide", "0.51"));
    /** The part of the elbow where the clamped pads squeeze a NECTAR 0 to 3.7 mm (CAD); they miss a POLLEN by 15 mm. */
    static final double PADS_FROM_S = ELBOW_START_S + 0.278 * (ELBOW_END_S - ELBOW_START_S);
    static final double PADS_TO_S = ELBOW_START_S + 0.794 * (ELBOW_END_S - ELBOW_START_S);

    /** How far from the finger's face a ball's center must stay with the tip at {@code tipX}: 0 when the ball clears it. */
    static double fingerStandoff(double r, double tipX) {
        double a = tipX - REAR_WALL_X_M - r;
        return a >= r ? 0.0 : a <= 0.0 ? r : Math.sqrt(r * r - a * a);
    }

    /** The finger's force (N) that pushes off a ball whose wheels hold it with {@code gripN}, touched {@code d} up its side. */
    static double pushOffN(double r, double d, double slide, double gripN) {
        double q = d / r;
        double c = Math.sqrt(Math.max(0.0, 1.0 - q * q));
        double mu = Math.tan(0.5 * Math.asin(Math.min(1.0, slide)));
        double along = q * (1.0 - mu * mu) - 2.0 * mu * c;       // the share of the force left after friction on both sides
        return along <= 0.0 ? Double.POSITIVE_INFINITY : gripN * (c + mu * q) / along;
    }

    /** The tip position a ball at {@code s} leaves free, or -infinity when the finger passes it or can push it off. */
    static double fingerStop(double r, double s, double slide, double gripN, double fingerN) {
        double up = s - p1(r) - r;                       // the center above the finger's underside
        double d = Math.max(0.0, Math.max(-up, up - FINGER_THICK_M));
        return d >= r || d >= slide * r && fingerN >= pushOffN(r, d, slide, gripN) ? Double.NEGATIVE_INFINITY : REAR_WALL_X_M + r + Math.sqrt(r * r - d * d);
    }

    /** Balls on the path, front (nearest the wheels) first. */
    final Ball[] balls = new Ball[MAX];
    int count;
    /** Gate turns that let 0, 1, 2, and 3 or more balls past the finger. */
    public final int[] feeds = new int[4];
    private int feedTurn;
    private int fedThisTurn;
    /** Comparison only: pads that hold every ball behind the one the finger let by. The robot has none. */
    boolean idealPads = "ideal".equals(System.getProperty("ball.pads"));
    /** Bench only: every ball follows the asked speed at this acceleration (m/s^2), wheels or not; NaN: the wheels drive. */
    double benchAccel = Double.NaN;
    /** {@link #FINGER_SLIDE}; the bench also runs 1: any touch holds the finger. */
    double slide = FINGER_SLIDE;
    /** Bench only: the balls touch in a straight column, not around the elbow, and nothing kicks them: they keep their speed. */
    boolean straight;
    /** {@link RobotTruth#padsClamped}. */
    boolean padsClamped;

    // S2 history
    private final long[] edgeNs = new long[EDGE_RING];
    private final boolean[] edgeState = new boolean[EDGE_RING];
    private int edgeHead = -1;
    private int edgeCount;
    boolean s2;
    /** S2 edges so far (both directions). */
    public int s2Edges;
    /** Balls launched, and balls ejected out of the mouth. */
    public int launched;
    public int ejected;

    // A wedged ball: the ball at index 0 of the back half stops, and the indexer is held.
    /** A wedge is in the lane: the rearmost ball in the indexer's drive cannot move forward. */
    public boolean wedged;
    /** The wedge holds the indexer backward too. */
    public boolean wedgedBothWays;
    /** Reverse bursts that free the wedge (0 = never). */
    public int wedgeFreesAfter;
    private int wedgeReverses;
    private double reverseRunS;

    /** Sum of loads this step (read by {@link BallWorld}). */
    double intakeLoad;
    double indexerLoad;
    boolean indexerJam;

    public int count() {
        return count;
    }

    public Ball ball(int i) {
        return balls[i];
    }

    /** True if a ball of radius {@code r} can enter at the mouth now (no ball within its reach). */
    public boolean canEnter(double r) {
        return canEnter(r, 0.0);
    }

    /** The same at {@code s}. */
    boolean canEnter(double r, double s) {
        if (count >= MAX) {
            return false;
        }
        Ball back = count == 0 ? null : balls[count - 1];
        return back == null || back.s - back.radius() - r >= s;     // the new ball fits behind it
    }

    /** Adds a ball at the mouth ({@code s = 0}), or at {@code s} when the path has room. */
    public void enter(Ball b, double s, long nowNs) {
        b.where = Ball.Where.PATH;
        b.s = s;
        b.riseMps = Double.NaN;
        b.lively = false;
        BallHoles.turn(b, nowNs);
        b.s1EnterNs = Long.MIN_VALUE;
        b.s1ExitNs = Long.MIN_VALUE;
        // insert keeping the order (front first)
        int i = count;
        while (i > 0 && balls[i - 1].s < s) {
            balls[i] = balls[i - 1];
            i--;
        }
        balls[i] = b;
        count++;
        updateS1(b, b.s, b.s, nowNs, 0L);
    }

    /** Puts {@code n} balls in the path at their rest positions behind P1 (a preloaded robot). */
    public void preload(Ball b, long nowNs) {
        double s = count == 0 ? p1(b.radius()) : next(balls[count - 1].s, balls[count - 1].radius() + b.radius(), -1);
        enter(b, s, nowNs);
    }

    /** The robot path holds {@code count()} balls; this many are opponent NECTAR. */
    public int countOf(int piece, org.firstinspires.ftc.teamcode.game.Alliance color) {
        int n = 0;
        for (int i = 0; i < count; i++) {
            if (balls[i].piece == piece && (piece == Ball.POLLEN || balls[i].color == color)) {
                n++;
            }
        }
        return n;
    }

    /** A free ball's climb speed after {@code h}: weight, the air, and the guides' rub. */
    double rise(double up, int piece, double h) {
        double slow = airPerM[piece] * Math.abs(up) + rubMps2 / Math.max(Math.abs(up), 0.05);
        return up - (BallWorld.G + slow * up) * h;
    }

    /**
     * One physics step ending at {@code nowNs}: move the balls, apply the gate and the contacts, record S1 and S2, and
     * hand launches and ejections to {@code sink}.
     */
    void step(double h, long nowNs, double intakeMps, double indexerMps, GateCrankTruth gate, Sink sink) {
        // the wedge: reverse bursts may free it
        if (wedged) {
            if (indexerMps < -0.5) {
                reverseRunS += h;
            } else if (reverseRunS > 0.08) {
                wedgeReverses++;
                reverseRunS = 0.0;
                if (wedgeFreesAfter > 0 && wedgeReverses >= wedgeFreesAfter) {
                    wedged = false;
                }
            } else {
                reverseRunS = 0.0;
            }
        }
        intakeLoad = 0.0;
        indexerLoad = 0.0;
        indexerJam = wedged && indexerMps > 0.05 && count > 0 || wedgedBothWays && Math.abs(indexerMps) > 0.05;
        long stepNs = (long) (h * 1e9);
        // 1. desired positions
        for (int i = 0; i < count; i++) {
            Ball b = balls[i];
            boolean mouth = b.s < MOUTH_DRIVE_END_S;
            int sides = mouth ? 1 : drivenSides(b.s, b.radius());
            double v = Double.isNaN(benchAccel) ? driven(b, mouth ? intakeMps : indexerMps, sides, h)
                    : b.pathMps + Math.max(-benchAccel * h, Math.min(benchAccel * h, indexerMps - b.pathMps));
            if (!straight && pinchS > LAUNCH_S && b.s >= kickS(b.radius())) {
                b.riseMps = rise(Double.isNaN(b.riseMps) ? kickShare * v : b.riseMps, b.piece, h);
                v = b.riseMps;                           // too slow a kick falls back onto the kicker
            } else if (mouth) {
                intakeLoad += LOAD_PER_BALL;
            } else if (sides > 0) {
                indexerLoad += LOAD_PER_BALL;
            }
            if (wedged && b.s >= MOUTH_DRIVE_END_S && b.s < LANE_END_S + 0.05 && v > 0.0) {
                v = 0.0;                                 // the wedge holds every ball from the lane up
            }
            if (b.s < kickS(b.radius())) {
                b.riseMps = Double.NaN;
            }
            b.vx = v;                                    // reuse vx as the path speed this step
        }
        // a faster ball behind a touching one pushes it: they go on together
        for (int i = count - 1; i > 0; i--) {
            Ball b = balls[i];
            Ball a = balls[i - 1];
            if (b.vx > a.vx && a.s <= near(b.s, a.radius() + b.radius(), 1) + 1e-4) {
                double v = (a.massKg() * a.vx + b.massKg() * b.vx) / (a.massKg() + b.massKg());
                a.vx = v;
                b.vx = v;
                if (!Double.isNaN(a.riseMps)) {
                    a.riseMps = v;
                }
            }
        }
        // 2. forward pass, front to back: the gate, then contact with the ball ahead
        for (int i = 0; i < count; i++) {
            Ball b = balls[i];
            double r = b.radius();
            double old = b.s;
            double want = old + b.vx * h;
            if (idealPads && fedThisTurn > 0 && old < p1(r) + r && want > Math.max(old, p1(r) - 2.0 * r)) {
                want = Math.max(old, p1(r) - 2.0 * r);
                indexerLoad += LOAD_HELD;
            }
            if (padsClamped && b.piece == Ball.NECTAR && want > old && old > PADS_FROM_S && old < PADS_TO_S) {
                want = old;
                indexerLoad += LOAD_HELD;
            }
            if (i > 0) {
                Ball a = balls[i - 1];
                double lim = want <= a.s - 1.5 * (a.radius() + r) ? want : near(a.s, a.radius() + r, -1);
                if (want > lim) {
                    if (b.vx > 0.0) {
                        indexerLoad += 0.5 * LOAD_HELD;
                    }
                    want = Math.max(Math.min(want, lim), Math.min(old, lim));
                }
            }
            if (gate.noPower && b.vx > 0.0) {
                gate.pushedOpenBy(r, want - p1(r) - r, slide);
            }
            double off = fingerStandoff(r, gate.tipX());
            if (off > 0.0) {                             // the finger reaches over the ball's path
                double face = p1(r) + r;
                double top = face - off;
                if (old <= Math.max(top, face - slide * r) + 1e-9) {
                    if (want > top && b.vx > 0.0) {
                        indexerLoad += LOAD_HELD;
                    }
                    want = Math.min(want, top);          // it stops under the finger, or the closing finger pushes it back
                } else if (old >= face + FINGER_THICK_M + slide * r) {
                    want = Math.max(want, face + FINGER_THICK_M + off);      // it rides on top
                } else if (old < face) {
                    want = Math.min(want, Math.max(old, top));          // the finger presses on its side
                } else {
                    want = Math.max(want, Math.min(old, face + FINGER_THICK_M + off));
                }
            }
            double past = p1(r) + r + FINGER_THICK_M;
            fedThisTurn += want > past && old <= past ? 1 : want <= past && old > past ? -1 : 0;
            b.s = want;
            b.pathMps = Math.abs(want - old - b.vx * h) < 1e-9 ? b.vx : (want - old) / h;
        }
        if (gate.turns != feedTurn) {
            feeds[Math.max(0, Math.min(3, fedThisTurn))]++;
            feedTurn = gate.turns;
            fedThisTurn = 0;
        }
        // 3. backward pass, back to front: a ball pushed back cannot pass the one behind it
        for (int i = count - 2; i >= 0; i--) {
            Ball b = balls[i];
            Ball c = balls[i + 1];
            double lim = b.s >= c.s + 1.5 * (c.radius() + b.radius()) ? b.s : near(c.s, c.radius() + b.radius(), 1);
            if (b.s < lim) {
                b.s = lim;
            }
        }
        gate.ballAtX = Double.NEGATIVE_INFINITY;
        double behindN = 0.0;
        for (int i = count - 1; i >= 0; i--) {
            Ball b = balls[i];
            double r = b.radius();
            if (i < count - 1 && b.s > near(balls[i + 1].s, r + balls[i + 1].radius(), 1) + 1e-3) {
                behindN = 0.0;                           // nothing behind touches it
            }
            behindN += GRIP_N * (b.s < MOUTH_DRIVE_END_S ? 1 : drivenSides(b.s, r));
            gate.ballAtX = Math.max(gate.ballAtX, fingerStop(r, b.s, slide, b.s > p1(r) + r ? 0.0 : behindN, gate.fingerN()));
        }
        // 4. S1 window, launches and ejections
        for (int i = 0; i < count; i++) {
            Ball b = balls[i];
            updateS1(b, b.s - b.vx * h, b.s, nowNs, stepNs);
        }
        while (count > 0 && balls[0].s >= (pinchS > LAUNCH_S ? pinchS - rollerReach(balls[0].radius()) : LAUNCH_S)) {
            Ball b = balls[0];
            removeAt(0);
            launched++;
            sink.launch(b, nowNs);
        }
        while (count > 0 && balls[count - 1].s < -balls[count - 1].radius()) {
            Ball b = balls[count - 1];
            count--;
            balls[count] = null;
            ejected++;
            sink.eject(b, nowNs);
        }
        // 5. S2 state and its edges
        boolean blocked = false;
        for (int i = 0; i < count; i++) {
            if (BallHoles.blocks(balls[i], S2_S - balls[i].s)) {
                blocked = true;
                break;
            }
        }
        if (blocked != s2) {
            s2 = blocked;
            s2Edges++;
            edgeHead = (edgeHead + 1) % EDGE_RING;
            edgeNs[edgeHead] = nowNs;
            edgeState[edgeHead] = blocked;
            if (edgeCount < EDGE_RING) {
                edgeCount++;
            }
        }
        for (int i = 0; i < count; i++) {
            balls[i].vx = 0.0;
        }
    }

    private void removeAt(int k) {
        for (int i = k; i < count - 1; i++) {
            balls[i] = balls[i + 1];
        }
        count--;
        balls[count] = null;
    }

    /** Removes {@code b} from the path (a ball handed to the bed or the field by a test). */
    void remove(Ball b) {
        for (int i = 0; i < count; i++) {
            if (balls[i] == b) {
                removeAt(i);
                return;
            }
        }
    }

    /** Keeps each ball's last S1 window entry and exit, interpolated inside the step. */
    private static void updateS1(Ball b, double s0, double s1, long endNs, long stepNs) {
        double lo = S1_S - S1_HALF_WINDOW_M;
        double hi = S1_S + S1_HALF_WINDOW_M;
        boolean was = s0 >= lo && s0 <= hi && b.s1ExitNs == Long.MAX_VALUE;
        boolean now = s1 >= lo && s1 <= hi;
        if (now && !was) {
            double edge = s0 < lo ? lo : s0 > hi ? hi : s0;
            long t = cross(s0, s1, edge, endNs, stepNs);
            b.s1EnterNs = t;
            b.s1ExitNs = Long.MAX_VALUE;
        } else if (!now && b.s1ExitNs == Long.MAX_VALUE) {
            double edge = s1 > hi ? hi : lo;
            b.s1ExitNs = cross(s0, s1, edge, endNs, stepNs);
        }
    }

    private static long cross(double s0, double s1, double edge, long endNs, long stepNs) {
        if (s1 == s0 || stepNs == 0L) {
            return endNs;
        }
        double u = (edge - s0) / (s1 - s0);
        u = Math.max(0.0, Math.min(1.0, u));
        return endNs - stepNs + (long) StrictMath.rint(u * stepNs);
    }

    /** S2 now. */
    public boolean s2() {
        return s2;
    }

    /** S2 at {@code tNs} from the kept edges (the state before the oldest kept edge if older). */
    public boolean s2BlockedAt(long tNs) {
        if (edgeCount == 0) {
            return s2;
        }
        for (int k = 0; k < edgeCount; k++) {
            int i = (edgeHead - k + EDGE_RING) % EDGE_RING;
            if (edgeNs[i] <= tNs) {
                return edgeState[i];
            }
        }
        int oldest = (edgeHead - edgeCount + 1 + EDGE_RING) % EDGE_RING;
        return !edgeState[oldest];
    }

    /** The time of the newest S2 edge (ns), or {@link Long#MIN_VALUE}. */
    public long lastEdgeNs() {
        return edgeCount == 0 ? Long.MIN_VALUE : edgeNs[edgeHead];
    }

    /** Receives launches and ejections. */
    interface Sink {
        void launch(Ball b, long nowNs);

        void eject(Ball b, long nowNs);
    }
}
