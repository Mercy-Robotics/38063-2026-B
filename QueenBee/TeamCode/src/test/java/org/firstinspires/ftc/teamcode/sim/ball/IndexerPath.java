package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The robot's ball path as one dimension (TEST-PLAN.md 6.3 indexer-and-gate row): each ball is a position {@code s}
 * (m from the mouth) along mouth, lane, elbow, column, P1 under the gate, kicker, and wheels. Balls move at the driven
 * surface speed while driven (the intake roller under the mouth, the indexer's lane, elbow, pinch, and kicker after
 * it), never overlap (centers at least the sum of their radii apart), and stop at the gate finger unless the crank has it
 * clear. The escapement lets one ball by per opening: once a ball is through, the pads hold the balls behind it one
 * ball pitch under P1 ({@link #escapementHold}) until the finger closes, so S2 clears between two balls fed back to
 * back. The pads have their own servo now (the code clamps them before each gate turn and releases them after it); this
 * path models their effect from the gate's opening, not from the escapement servo's command. A ball reaching the wheels is launched; a ball pushed back out past the mouth is ejected to
 * the tiles.
 *
 * <p>Geometry: the lane length and the S1 station are [est]; the column heights are the CAD's ({@code QbConfig.Indexer}:
 * column shaft, gate finger, S2 beam, column top), unverified until the CAD approval. A ball rests at P1 with its top
 * under the gate finger, so S2 (blocked while a ball center is within one radius of the beam, 6.3) sees every staged
 * ball, POLLEN or NECTAR.
 *
 * <p>S2 edges are exact to the physics step: the state is updated each step and every change is kept with its step's
 * end time ({@link #s2BlockedAt}), so a read at any time gets the state then.
 */
public final class IndexerPath {
    /** Lane length from the mouth to the elbow (m) [est]. */
    public static final double LANE_END_S = 0.20;
    /** The intake roller drives a ball below this (m) [est]. */
    public static final double MOUTH_DRIVE_END_S = 0.06;
    /** S1's window center (m) and half width (a 30 mm window, TEST-PLAN.md 6.3 [est]). */
    public static final double S1_S = 0.05;
    public static final double S1_HALF_WINDOW_M = 0.015;
    /** S2's beam on the path (the CAD beam height up the column). */
    public static final double S2_S = LANE_END_S + (QbConfig.Indexer.S2_BEAM_Z_M - QbConfig.Indexer.COLUMN_SHAFT_Z_M);
    /** The wheels' pinch: a ball reaching this is launched (the column top). */
    public static final double LAUNCH_S = LANE_END_S + (QbConfig.Indexer.COLUMN_TOP_Z_M
            - QbConfig.Indexer.COLUMN_SHAFT_Z_M);
    /** Indexer surface speed at full command (m/s, CAD). */
    public static final double INDEXER_FULL_MPS = QbConfig.Indexer.BALL_SPEED_MPS;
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
     * Where the escapement holds a ball of radius {@code r} behind the one it let through, while the finger is open: one
     * ball pitch under P1 (the rest position behind a staged ball).
     */
    public static double escapementHold(double r) {
        return p1(r) - 2.0 * r;
    }

    /** Balls on the path, front (nearest the wheels) first. */
    final Ball[] balls = new Ball[MAX];
    int count;
    /** Ball the current gate opening already let by (-1: none yet this opening). */
    private int passedThisOpening = -1;
    private boolean lastOpen;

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

    // A wedged ball (TEST-PLAN.md 6.7 jam): the ball at index 0 of the back half stops, and the indexer is held.
    /** A wedge is in the lane: the rearmost ball in the indexer's drive cannot move forward. */
    public boolean wedged;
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
        if (count >= MAX) {
            return false;
        }
        Ball back = count == 0 ? null : balls[count - 1];
        return back == null || back.s - back.radius() - r >= 0.0;   // the new ball's center at 0 fits behind it
    }

    /** Adds a ball at the mouth ({@code s = 0}), or at {@code s} when the path has room. */
    public void enter(Ball b, double s, long nowNs) {
        b.where = Ball.Where.PATH;
        b.s = s;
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
        double s = count == 0 ? p1(b.radius()) : balls[count - 1].s - balls[count - 1].radius() - b.radius();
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

    /**
     * One physics step ending at {@code nowNs}: move the balls, apply the gate and the contacts, record S1 and S2, and
     * hand launches and ejections to {@code sink}.
     */
    void step(double h, long nowNs, double intakeMps, double indexerMps, GateCrankTruth gate, Sink sink) {
        boolean open = gate.open();
        if (open && !lastOpen) {
            passedThisOpening = -1;
        }
        lastOpen = open;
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
        indexerJam = wedged && indexerMps > 0.05 && count > 0;
        long stepNs = (long) (h * 1e9);
        // 1. desired positions
        for (int i = 0; i < count; i++) {
            Ball b = balls[i];
            double v = b.s < MOUTH_DRIVE_END_S ? intakeMps : indexerMps;
            if (b.s < MOUTH_DRIVE_END_S) {
                intakeLoad += LOAD_PER_BALL;
            } else {
                indexerLoad += LOAD_PER_BALL;
            }
            if (wedged && b.s >= MOUTH_DRIVE_END_S && b.s < LANE_END_S + 0.05 && v > 0.0) {
                v = 0.0;                                 // the wedge holds every ball from the lane up
            }
            b.vx = v;                                    // reuse vx as the path speed this step
        }
        // 2. forward pass, front to back: the gate, then contact with the ball ahead
        for (int i = 0; i < count; i++) {
            Ball b = balls[i];
            double r = b.radius();
            double old = b.s;
            double want = old + b.vx * h;
            double p1 = p1(r);
            double hold = escapementHold(r);
            if (open && passedThisOpening >= 0 && passedThisOpening != b.id && want > Math.max(hold, old)) {
                if (b.vx > 0.0) {
                    indexerLoad += LOAD_HELD;
                }
                want = Math.max(hold, old);              // the escapement holds the next ball while the finger is open
            }
            if (want > p1 && old <= p1 + 1e-9) {
                boolean free = open && passedThisOpening < 0;
                if (!free) {
                    if (b.vx > 0.0 && want > p1) {
                        indexerLoad += LOAD_HELD;
                    }
                    want = Math.min(want, p1);
                } else {
                    passedThisOpening = b.id;
                }
            }
            if (i > 0) {
                Ball a = balls[i - 1];
                double lim = a.s - a.radius() - r;
                if (want > lim) {
                    if (b.vx > 0.0) {
                        indexerLoad += 0.5 * LOAD_HELD;
                    }
                    want = Math.max(Math.min(want, lim), Math.min(old, lim));
                }
            }
            b.s = want;
        }
        // 3. backward pass, back to front: a ball pushed back cannot pass the one behind it
        for (int i = count - 2; i >= 0; i--) {
            Ball b = balls[i];
            Ball c = balls[i + 1];
            double lim = c.s + c.radius() + b.radius();
            if (b.s < lim) {
                b.s = lim;
            }
        }
        // 4. S1 window, launches and ejections
        for (int i = 0; i < count; i++) {
            Ball b = balls[i];
            updateS1(b, b.s - b.vx * h, b.s, nowNs, stepNs);
        }
        while (count > 0 && balls[0].s >= LAUNCH_S) {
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
            if (Math.abs(balls[i].s - S2_S) < balls[i].radius()) {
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
