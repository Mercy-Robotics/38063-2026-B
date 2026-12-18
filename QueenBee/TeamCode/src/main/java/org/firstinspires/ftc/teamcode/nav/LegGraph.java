package org.firstinspires.ftc.teamcode.nav;

import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.Detour;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;

/**
 * The leg graph (AUTO-PLANNER.md 10.2; AUTONOMY.md 7): the {@link LegLibrary}'s nodes and stored legs as a graph, with
 * a time-dependent Dijkstra over the {@link BlockMap}'s blocks and soft windows ({@link #route}), and the planner's
 * {@link LegTimes}: the drive time from any pose to any pose is the {@link Detour} route around the HIVE frame timed by
 * the {@link Profile} (the same profile {@code drive/DriveToPose} drives, so the times match the drive sim within 15 %,
 * {@code LegGraphTest}). Fixed arrays, no allocation per query (O(N^2) with N = 16 nodes). One instance per user.
 */
public final class LegGraph implements LegTimes {
    /** No route. */
    public static final int NO_ROUTE = -1;

    /**
     * The drive-time model of {@code DriveToPose}: a trapezoid on the route length (accelerate at the cap, cruise at the
     * full-power speed times the assist scale, brake at the cap), a fixed cost per HIVE corner (the re-aim), the final
     * fade and settle, the turn's share of the drive power, and the turn alone at {@link #TURN_RAD_PER_S} as the floor.
     */
    public static final class Profile {
        /** Settle window plus the last fade (s) [fit to the drive sim, LegGraphTest; TUNE on the robot]. */
        public static final double FINISH_S = 0.64;
        /** Per HIVE corner (s) [TUNE against the drive sim]. */
        public static final double CORNER_S = 0.12;
        /**
         * The turn's cost while driving (s per rad of heading change): the mecanum mix shares power between the turn and
         * the translation [fit to the drive sim, LegGraphTest; TUNE on the robot].
         */
        public static final double TURN_DRIVE_S_PER_RAD = 0.13;
        /** The heading controller's turn rate at its largest power (rad/s) [est]. */
        public static final double TURN_RAD_PER_S = 2.4;
        private static final double G = 9.80665;

        private final TuningView view;
        private final int slotFull;
        private final int slotDown;
        private final int slotUp;
        private double powerScale = 0.8;

        /** {@code view}: the tuning view (null: the defaults). */
        public Profile(TuningView view) {
            this.view = view;
            slotFull = view == null ? -1 : view.slotOf("DriveAccel.FULL_POWER_SPEED_MPS", 0);
            slotDown = view == null ? -1 : view.slotOf("DriveAccel.CAP_LIFT_DOWN_G", 0);
            slotUp = view == null ? -1 : view.slotOf("DriveAccel.CAP_LIFT_UP_G", 0);
        }

        /** The translation power the drive runs at (the assist cap, 0 to 1). */
        public Profile powerScale(double s) {
            powerScale = Math.max(0.05, Math.min(1.0, s));
            return this;
        }

        public double powerScale() {
            return powerScale;
        }

        private double tuned(int s, double fallback) {
            return s >= 0 ? view.getDouble(s) : fallback;
        }

        /** Cruise speed (m/s). */
        public double cruiseMps() {
            return powerScale * tuned(slotFull, 1.7);
        }

        /** The acceleration cap (m/s^2). */
        public double accel(boolean liftUp) {
            return (liftUp ? tuned(slotUp, 0.284) : tuned(slotDown, 0.328)) * G;
        }

        /** Drive time (s) over a route of {@code lengthM} with {@code corners} HIVE corners and a turn of {@code dh}. */
        public double timeS(double lengthM, int corners, double dhRad, boolean liftUp) {
            if (!(lengthM > 0.0)) {
                return Math.abs(dhRad) / TURN_RAD_PER_S;
            }
            double v = cruiseMps();
            double a = accel(liftUp);
            double dRamp = v * v / a;
            double tDrive = lengthM < dRamp ? 2.0 * StrictMath.sqrt(lengthM / a) : lengthM / v + v / a;
            tDrive += corners * CORNER_S + FINISH_S + TURN_DRIVE_S_PER_RAD * Math.abs(dhRad);
            return Math.max(tDrive, Math.abs(dhRad) / TURN_RAD_PER_S + FINISH_S);
        }
    }

    private final LegLibrary lib;
    private final BlockMap blocks;
    private final Profile profile;
    private final Detour detour = new Detour();
    private final int n = LegLibrary.NODES;
    private final double[] arrive = new double[LegLibrary.NODES];
    private final int[] parent = new int[LegLibrary.NODES];
    private final boolean[] done = new boolean[LegLibrary.NODES];
    private final int[] path = new int[LegLibrary.NODES];
    private int pathLength;
    private double routeS;

    public LegGraph(LegLibrary lib, BlockMap blocks, Profile profile) {
        this.lib = lib;
        this.blocks = blocks;
        this.profile = profile;
    }

    public LegLibrary library() {
        return lib;
    }

    public BlockMap blocks() {
        return blocks;
    }

    public Profile profile() {
        return profile;
    }

    @Override
    public double legTimeS(double fromXM, double fromYM, double fromHeadingRad, double toXM, double toYM,
                           double toHeadingRad, boolean liftUp) {
        if (!finite(fromXM) || !finite(fromYM) || !finite(toXM) || !finite(toYM)) {
            return Double.POSITIVE_INFINITY;
        }
        detour.plan(fromXM, fromYM, toXM, toYM, lib.hiveGrow());
        double dh = finite(fromHeadingRad) && finite(toHeadingRad)
                ? Math.abs(FieldFrames.wrapRad(toHeadingRad - fromHeadingRad)) : 0.0;
        return profile.timeS(detour.length(), detour.corners(), dh, liftUp);
    }

    /**
     * The fastest route from node {@code from} to node {@code to} departing at {@code departS}: a label-setting
     * Dijkstra on arrival time, edge cost = the stored leg time + the soft window cost in the edge's window; blocked
     * edges are skipped. Returns the arrival time (match s), or +infinity with {@link #pathLength()} 0 when no route.
     */
    public double route(int from, int to, double departS, boolean liftUp) {
        pathLength = 0;
        routeS = Double.POSITIVE_INFINITY;
        if (from < 0 || from >= n || to < 0 || to >= n) {
            return routeS;
        }
        for (int i = 0; i < n; i++) {
            arrive[i] = Double.POSITIVE_INFINITY;
            parent[i] = NO_ROUTE;
            done[i] = false;
        }
        arrive[from] = departS;
        for (int iter = 0; iter < n; iter++) {
            int u = NO_ROUTE;
            double best = Double.POSITIVE_INFINITY;
            for (int i = 0; i < n; i++) {
                if (!done[i] && arrive[i] < best) {
                    best = arrive[i];
                    u = i;
                }
            }
            if (u == NO_ROUTE) {
                break;
            }
            done[u] = true;
            if (u == to) {
                break;
            }
            for (int v = 0; v < n; v++) {
                if (v == u || done[v] || blocks != null && blocks.blocked(u, v, arrive[u])) {
                    continue;
                }
                double leg = lib.timeS(u, v, liftUp);
                double t = arrive[u] + leg;
                if (blocks != null) {
                    t += blocks.windowCostS(u, v, arrive[u], t);
                }
                if (t < arrive[v]) {
                    arrive[v] = t;
                    parent[v] = u;
                }
            }
        }
        if (!(arrive[to] < Double.POSITIVE_INFINITY)) {
            return routeS;
        }
        int len = 0;
        for (int c = to; c != NO_ROUTE && len < n; c = parent[c]) {
            path[len++] = c;
        }
        // reverse in place: path[0] = from
        for (int i = 0, j = len - 1; i < j; i++, j--) {
            int tmp = path[i];
            path[i] = path[j];
            path[j] = tmp;
        }
        pathLength = len;
        routeS = arrive[to];
        return routeS;
    }

    /** Nodes of the last route, from the start node to the goal node. */
    public int pathLength() {
        return pathLength;
    }

    public int pathNode(int i) {
        return path[i];
    }

    /** Arrival time of the last route (match s). */
    public double routeArrivalS() {
        return routeS;
    }

    /** The HIVE grow the legs were built with (m). */
    public double hiveGrow() {
        return lib.hiveGrow();
    }

    /** The default HIVE grow: half diagonal plus the default margin. */
    public static double defaultGrow() {
        return StaticKeepOuts.hiveGrowM(StaticKeepOuts.DEFAULT_HIVE_MARGIN_M);
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
