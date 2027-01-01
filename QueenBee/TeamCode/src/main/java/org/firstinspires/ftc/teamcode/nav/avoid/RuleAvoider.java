package org.firstinspires.ftc.teamcode.nav.avoid;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The avoidance rules, in order (the strongest gives the {@link AvoidResult#reason}): a back-off in progress; the lost-
 * trust speed cap; per robot track the turn scale, the push limit, the pin back-off (G421), the reach band (only the
 * move straight away), slow and stop by distance, stop by time to contact, the parked defender, and the wait before a
 * new path; last the slide along the HIVE frame.
 * A hold and the partner never start a pin back-off: a noisy track must not move a robot that is holding still. An
 * UNKNOWN track counts as an opponent with {@link #UNKNOWN_PAD_M} added, except in the contact rules. A gap of {@link
 * #STALE_GAP_S} between calls clears every timer, so an old back-off never resumes in a stale direction.
 * Bounded, allocation-free; one instance per robot (it keeps timers). Edges are the track's radius plus our footprint's
 * reach toward it at our heading.
 */
public final class RuleAvoider implements LocalAvoider {
    /** Start slowing this far from a robot. */
    static final double SLOW_DIST_M = 0.9;
    /** Speed reaches 0 this far from a robot. */
    static final double STOP_DIST_M = 0.15;
    /** Stop if contact is closer than this in time. */
    static final double TTC_STOP_S = 0.4;
    /** Longest push into a robot before backing off. */
    static final double PUSH_MAX_S = 1.0;
    /** Raised by the tests that must reach the pin rule. */
    double pushMaxS = PUSH_MAX_S;
    /** Back off after this long in still contact (G421 allows 3 s). */
    static final double PIN_BACKOFF_S = 1.5;
    /** Longest wait for the partner before a re-path. */
    static final double YIELD_WAIT_S = 1.5;
    /** Longest wait for an opponent before a re-path. */
    static final double OPPONENT_WAIT_S = 1.0;
    /** Speed cap while the pose is not trusted. */
    static final double LOST_TRUST_SPEED = 0.3;
    /** A robot still this long becomes a hard keep-out. */
    static final double STATIONARY_S = 3.0;
    /** Extra keep-out around a robot not yet known as partner or opponent. */
    static final double UNKNOWN_PAD_M = 0.10;

    /** Tracks below this confidence are ignored. */
    public static final double MIN_TRACK_CONF = 0.3;
    /** Edge-to-edge distance that counts as contact (m). */
    public static final double CONTACT_M = 0.04;
    /** Back-off distance and speed. */
    public static final double BACKOFF_M = 0.1016;
    public static final double BACKOFF_MPS = 0.3;
    /** Our robot counts as still below this speed (m/s). */
    public static final double STILL_MPS = 0.05;
    /** A longer gap between calls means the filter was not in use (s). */
    public static final double STALE_GAP_S = 0.15;
    /** Commanding into a track: the command's speed toward it over this (m/s). */
    public static final double INTO_MPS = 0.05;
    /** The HIVE slide looks this far ahead (s). */
    public static final double HIVE_LOOKAHEAD_S = 0.3;
    /** Inside the grown frame: the push back out (m/s per meter of depth) and its cap (m/s). */
    public static final double HIVE_PUSH_OUT_GAIN = 2.0;
    public static final double HIVE_PUSH_OUT_MAX_MPS = 0.25;
    /** Distance from the frame or a robot for a full turn, and for none: a turning corner sweeps the half diagonal. */
    public static final double TURN_FREE_M = StaticKeepOuts.HALF_DIAGONAL_M + 0.06;
    public static final double TURN_STOP_M = StaticKeepOuts.HALF_DIAGONAL_M;
    /** The reach band's pad (m). */
    public static final double REACH_PAD_M = 0.02;
    /** In the reach band of a parked robot the command past it is kept up to this speed (m/s). */
    static final double REACH_PAST_MPS = 0.25;
    /** Under the frame, our center keeps this far from a leg's center (m). */
    public static final double LEG_KEEP_M = StaticKeepOuts.HALF_DIAGONAL_M + StaticKeepOuts.LEG_HALF_M + 0.03;

    private final double[] waitS = new double[WorldView.MAX_ROBOTS];
    private final double[] pushS = new double[WorldView.MAX_ROBOTS];
    private final double[] pinS = new double[WorldView.MAX_ROBOTS];
    private final double[] n = new double[2];
    private double lastNowS = Double.NaN;
    private double backoffLeftS;
    private double backoffX;
    private double backoffY;
    private int backoffReason = AvoidResult.CLEAR;
    private int backoffTrack = -1;
    private long backoffs;
    public void reset() {
        for (int i = 0; i < WorldView.MAX_ROBOTS; i++) {
            waitS[i] = 0.0;
            pushS[i] = 0.0;
            pinS[i] = 0.0;
        }
        lastNowS = Double.NaN;
        backoffLeftS = 0.0;
        backoffReason = AvoidResult.CLEAR;
        backoffTrack = -1;
    }

    @Override
    public void filter(RobotState state, WorldView world, double nowS, double vxMps, double vyMps,
                       double omegaRadPerS, AvoidResult out) {
        out.clear();
        if (!Double.isNaN(lastNowS) && finite(nowS) && nowS - lastNowS > STALE_GAP_S) {
            reset();
        }
        double dt = Double.isNaN(lastNowS) || !finite(nowS) ? 0.0 : Math.max(0.0, Math.min(0.1, nowS - lastNowS));
        lastNowS = nowS;
        double vx = finite(vxMps) ? vxMps : 0.0;
        double vy = finite(vyMps) ? vyMps : 0.0;
        double vxCmd = vx;
        double vyCmd = vy;
        double w = finite(omegaRadPerS) ? omegaRadPerS : 0.0;
        double x = state.xM;
        double y = state.yM;
        double h = state.headingRad;
        double hiveGrow = StaticKeepOuts.hiveGrowM(StaticKeepOuts.HIVE_MARGIN_M);
        double speedIn = StrictMath.hypot(vx, vy);

        if (backoffLeftS > 0.0) {
            backoffLeftS -= dt;
            vx = backoffX * BACKOFF_MPS;
            vy = backoffY * BACKOFF_MPS;
            w = 0.0;
            out.reason = backoffReason;
            out.track = backoffTrack;
            out.repath = true;
            slideHive(x, y, hiveGrow, vx, vy, out);
            out.omegaRadPerS = 0.0;
            out.scale = speedIn > 1e-9 ? Math.min(1.0, StrictMath.hypot(out.vxMps, out.vyMps) / speedIn) : 1.0;
            return;
        }
        if (!finite(x) || !finite(y)) {
            out.vxMps = 0.0;
            out.vyMps = 0.0;
            out.omegaRadPerS = 0.0;
            out.scale = 0.0;
            out.reason = AvoidResult.LOST_TRUST;
            return;
        }
        double scale = 1.0;
        int reason = AvoidResult.CLEAR;

        if (!state.poseValid || state.loc.trust == Trust.LOST) {
            scale = LOST_TRUST_SPEED;
            reason = AvoidResult.LOST_TRUST;
        }

        boolean still = !(StrictMath.hypot(state.vxMPerS, state.vyMPerS) >= STILL_MPS);
        int count = Math.min(world.robotCount(), WorldView.MAX_ROBOTS);
        int bestTrack = -1;
        double bestTtc = Double.POSITIVE_INFINITY;
        boolean repath = false;
        double turn = 1.0;
        for (int i = 0; i < WorldView.MAX_ROBOTS; i++) {
            if (i >= count || !(world.robotConf(i) >= MIN_TRACK_CONF)) {
                waitS[i] = 0.0;
                pushS[i] = 0.0;
                pinS[i] = 0.0;
                continue;
            }
            double dx = world.robotXM(i) - x;
            double dy = world.robotYM(i) - y;
            double dist = StrictMath.hypot(dx, dy);
            if (!(dist > 1e-6)) {
                continue;
            }
            double ux = dx / dist;
            double uy = dy / dist;
            // A square's reach: the half side face on, the half diagonal corner on.
            double rel = StrictMath.atan2(uy, ux) - h;
            double ourExt = Math.min(StaticKeepOuts.HALF_DIAGONAL_M,
                    StaticKeepOuts.HALF_SIDE_M * (Math.abs(StrictMath.cos(rel)) + Math.abs(StrictMath.sin(rel))));
            TrackKind kind = world.robotKind(i);
            boolean partner = kind == TrackKind.PARTNER;
            double waitMaxS = partner ? YIELD_WAIT_S : OPPONENT_WAIT_S;
            double radius = world.robotRadiusM(i) + (kind == TrackKind.UNKNOWN ? UNKNOWN_PAD_M : 0.0);
            double contactEdge = dist - world.robotRadiusM(i) - ourExt;
            double edge = dist - radius - ourExt;
            turn = Math.min(turn, clamp01((dist - radius - TURN_STOP_M) / (TURN_FREE_M - TURN_STOP_M)));
            double into = vx * ux + vy * uy;
            // Push limit and pin, on the true radius.
            if (contactEdge <= CONTACT_M) {
                pushS[i] = into > INTO_MPS ? pushS[i] + dt : 0.0;
                pinS[i] = still && !partner && vxCmd * ux + vyCmd * uy > INTO_MPS ? pinS[i] + dt : 0.0;
                if (pushS[i] >= pushMaxS || pinS[i] >= PIN_BACKOFF_S) {
                    int why = pinS[i] >= PIN_BACKOFF_S ? AvoidResult.PIN_BACKOFF : AvoidResult.PUSH_LIMIT;
                    startBackoff(-ux, -uy, why, i);
                    pushS[i] = 0.0;
                    pinS[i] = 0.0;
                    out.vxMps = backoffX * BACKOFF_MPS;
                    out.vyMps = backoffY * BACKOFF_MPS;
                    out.omegaRadPerS = 0.0;
                    out.reason = why;
                    out.track = i;
                    out.repath = true;
                    out.timeToContactS = 0.0;
                    out.scale = speedIn > 1e-9 ? Math.min(1.0, BACKOFF_MPS / speedIn) : 1.0;
                    return;
                }
            } else {
                pushS[i] = 0.0;
                pinS[i] = 0.0;
            }
            // Within reach, only a move straight away is safe: a slide past could close the gap. A parked robot is
            // passed slowly, or it and the HIVE would hold us between them for good.
            boolean held = false;
            if (edge < REACH_PAD_M) {
                double away = Math.min(0.0, vx * ux + vy * uy);
                if (StrictMath.hypot(vx - away * ux, vy - away * uy) > 1e-9 && reason == AvoidResult.CLEAR) {
                    reason = AvoidResult.SLOW_NEAR_ROBOT;
                }
                held = into > INTO_MPS;
                double past = world.robotStationaryS(i) >= STATIONARY_S
                        ? Math.max(-REACH_PAST_MPS, Math.min(REACH_PAST_MPS, vy * ux - vx * uy)) : 0.0;
                vx = away * ux - past * uy;
                vy = away * uy + past * ux;
                into = away;
            }
            // Only tracks ahead count; one that holds us in the reach band times its wait.
            if (!(speedIn > 1e-6) || into <= 0.0) {
                if (held) {
                    waitS[i] += dt;
                    if (waitS[i] >= waitMaxS) {
                        repath = true;
                    }
                } else {
                    waitS[i] = 0.0;
                }
                continue;
            }
            double s = clamp01((edge - STOP_DIST_M) / (SLOW_DIST_M - STOP_DIST_M));
            int why = s < 1.0 ? AvoidResult.SLOW_NEAR_ROBOT : AvoidResult.CLEAR;
            double closing = (vx - world.robotVxMps(i)) * ux + (vy - world.robotVyMps(i)) * uy;
            double ttc = closing > 1e-6 ? Math.max(0.0, edge) / closing : Double.POSITIVE_INFINITY;
            if (ttc < TTC_STOP_S) {
                s = 0.0;
                why = AvoidResult.STOP_TIME_TO_CONTACT;
            }
            if (!partner && world.robotStationaryS(i) >= STATIONARY_S && edge < SLOW_DIST_M) {
                // A parked defender: keep the part of the command past it, ask a new path.
                vx -= into * ux;
                vy -= into * uy;
                repath = true;
                if (reason == AvoidResult.CLEAR) {
                    reason = AvoidResult.SLOW_NEAR_ROBOT;
                }
                if (ttc < bestTtc) {
                    bestTtc = ttc;
                    bestTrack = i;
                }
                waitS[i] = 0.0;
                continue;
            }
            if (s <= 0.0) {
                waitS[i] += dt;
                if (partner) {
                    why = AvoidResult.YIELD;
                }
                if (waitS[i] >= waitMaxS) {
                    repath = true;
                }
            } else {
                waitS[i] = 0.0;
            }
            if (s < scale || s == scale && why != AvoidResult.CLEAR && bestTrack < 0) {
                scale = s;
                reason = why;
                bestTrack = i;
                bestTtc = ttc;
            } else if (ttc < bestTtc && bestTrack < 0) {
                bestTtc = ttc;
            }
        }
        vx *= scale;
        vy *= scale;
        out.track = bestTrack;
        out.timeToContactS = bestTtc;
        out.repath = repath;
        out.reason = reason;

        slideHive(x, y, hiveGrow, vx, vy, out);
        out.omegaRadPerS = w * Math.min(turn, hiveTurnScale(x, y));
        double speedOut = StrictMath.hypot(out.vxMps, out.vyMps);
        out.scale = speedIn > 1e-9 ? Math.min(1.0, speedOut / speedIn) : scale;
    }

    /** 1 from {@link #TURN_FREE_M} out, 0 at {@link #TURN_STOP_M}; under the frame only the legs count. */
    static double hiveTurnScale(double x, double y) {
        if (StaticKeepOuts.insideHive(x, y, 0.0)) {
            double scale = 1.0;
            for (int i = 0; i < 4; i++) {
                double d = StrictMath.hypot(x - StaticKeepOuts.legX(i), y - StaticKeepOuts.legY(i))
                        - StaticKeepOuts.LEG_HALF_M;
                scale = Math.min(scale, clamp01((d - TURN_STOP_M) / (TURN_FREE_M - TURN_STOP_M)));
            }
            return scale;
        }
        double d = StaticKeepOuts.hiveDistance(x, y, 0.0);
        return clamp01((d - TURN_STOP_M) / (TURN_FREE_M - TURN_STOP_M));
    }

    /**
     * Removes the part of the command that would enter the grown HIVE frame within the look-ahead; inside it, pushes
     * back out.
     */
    private void slideHive(double x, double y, double grow, double vx, double vy, AvoidResult out) {
        out.vxMps = vx;
        out.vyMps = vy;
        double fx = x + vx * HIVE_LOOKAHEAD_S;
        double fy = y + vy * HIVE_LOOKAHEAD_S;
        boolean inside = StaticKeepOuts.insideHive(x, y, grow);
        if (!StaticKeepOuts.insideHive(fx, fy, grow) && !inside) {
            return;
        }
        // up to the edge is fine: dropping the whole approach froze the robot beside a goal just outside it
        double room = Math.max(0.0, StaticKeepOuts.hiveDistance(x, y, grow)) / HIVE_LOOKAHEAD_S;
        for (int k = 0; k < 2; k++) {
            double px = k == 0 ? x : x + out.vxMps * HIVE_LOOKAHEAD_S;
            double py = k == 0 ? y : y + out.vyMps * HIVE_LOOKAHEAD_S;
            StaticKeepOuts.hiveNormal(px, py, grow, n);
            double vn = out.vxMps * n[0] + out.vyMps * n[1];
            if (vn < -room) {
                out.vxMps -= (vn + room) * n[0];
                out.vyMps -= (vn + room) * n[1];
                if (out.reason == AvoidResult.CLEAR || out.reason == AvoidResult.LOST_TRUST) {
                    out.reason = AvoidResult.HIVE_SLIDE;
                }
            }
        }
        if (StaticKeepOuts.insideHive(x, y, 0.0)) {
            // A driver took us under the frame: the legs are what we can hit.
            legs(x, y, out);
        }
        if (inside) {
            double depth = grow - StaticKeepOuts.hiveDistance(x, y, 0.0);
            double push = Math.min(HIVE_PUSH_OUT_MAX_MPS, HIVE_PUSH_OUT_GAIN * Math.max(0.0, depth));
            StaticKeepOuts.hiveNormal(x, y, grow, n);
            out.vxMps += push * n[0];
            out.vyMps += push * n[1];
            if (push > 0.0 && (out.reason == AvoidResult.CLEAR || out.reason == AvoidResult.LOST_TRUST)) {
                out.reason = AvoidResult.HIVE_SLIDE;
            }
        }
    }

    /** Removes the part of the command toward a leg closer than {@link #LEG_KEEP_M}, and pushes off it. */
    private void legs(double x, double y, AvoidResult out) {
        for (int i = 0; i < 4; i++) {
            double dx = x - StaticKeepOuts.legX(i);
            double dy = y - StaticKeepOuts.legY(i);
            double d = StrictMath.hypot(dx, dy);
            if (d >= LEG_KEEP_M || d < 1e-9) {
                continue;
            }
            double ux = dx / d;
            double uy = dy / d;
            double vn = out.vxMps * ux + out.vyMps * uy;
            if (vn < 0.0) {
                out.vxMps -= vn * ux;
                out.vyMps -= vn * uy;
            }
            double push = Math.min(HIVE_PUSH_OUT_MAX_MPS, HIVE_PUSH_OUT_GAIN * (LEG_KEEP_M - d));
            out.vxMps += push * ux;
            out.vyMps += push * uy;
            if (out.reason == AvoidResult.CLEAR || out.reason == AvoidResult.LOST_TRUST) {
                out.reason = AvoidResult.HIVE_SLIDE;
            }
        }
    }

    private void startBackoff(double ux, double uy, int why, int track) {
        backoffX = ux;
        backoffY = uy;
        backoffLeftS = BACKOFF_M / BACKOFF_MPS;
        backoffReason = why;
        backoffTrack = track;
        backoffs++;
    }

    private static double clamp01(double v) {
        return v < 0.0 ? 0.0 : v > 1.0 ? 1.0 : v;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    /** A back-off is driving. */
    public boolean backingOff() {
        return backoffLeftS > 0.0;
    }

    /** Back-offs started since construction. */
    public long backoffs() {
        return backoffs;
    }
}
