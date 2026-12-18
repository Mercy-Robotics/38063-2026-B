package org.firstinspires.ftc.teamcode.nav.avoid;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The avoidance rule table of AUTONOMY.md 8 as a {@link LocalAvoider}: each loop, after the drive step computed its
 * field velocity command, the rules below act in this order and the strongest wins the {@link AvoidResult#reason}:
 * <ol>
 *   <li><b>Back-off in progress</b> (after a push limit or a pin): drive straight away from the track at
 *   {@link #BACKOFF_MPS} for {@link #BACKOFF_M}, no turn;</li>
 *   <li><b>Lost pose trust</b> (no seeded pose, or trust LOST): speed capped at {@code Avoid.LOST_TRUST_SPEED} of the
 *   command;</li>
 *   <li><b>Speed near tracks</b> (only tracks ahead in the travel direction; behind is the wall beams' job): full speed
 *   at {@code Avoid.SLOW_DIST_M} edge to edge, linear to 0 at {@code Avoid.STOP_DIST_M};</li>
 *   <li><b>Time to contact</b> (relative velocity) under {@code Avoid.TTC_STOP_S}: stop;</li>
 *   <li><b>Yield</b>: stopped by the partner for {@code Avoid.YIELD_WAIT_S}, or by an opponent or an UNKNOWN track for
 *   {@code Avoid.OPPONENT_WAIT_S}: ask a re-path (keep waiting);</li>
 *   <li><b>Stationary defender</b>: a non-partner track still for {@code World.STATIONARY_S} is a hard keep-out: the
 *   command's part toward it is removed (slide past it) and a re-path is asked;</li>
 *   <li><b>Push limit</b>: in contact while commanding into the track for {@code Avoid.PUSH_MAX_S}: back off, re-path;</li>
 *   <li><b>Pin (G421)</b>: in contact with an OPPONENT or UNKNOWN track while our robot is still and the command pushes
 *   into it, for {@code Avoid.PIN_BACKOFF_S} (far inside the 3 s limit): back off at once, re-path. A hold (a zero
 *   command) and the partner never start a pin back-off: a partner parked against us is not a G421 pin, and a noisy
 *   track must not move a robot that is holding still. An UNKNOWN track may be an opponent, so it counts as one
 *   (AUTONOMY-LANE-C.md 9, the G421 note);</li>
 *   <li><b>HIVE frame</b>: a command whose next {@link #HIVE_LOOKAHEAD_S} would enter the frame grown by our half
 *   diagonal plus {@code Avoid.HIVE_MARGIN_M} loses its part into the frame (slides along it); inside it, a push back
 *   out; under the frame (a driver took us there), each leg is kept {@link #LEG_KEEP_M} off.</li>
 *   <li><b>Reach</b>: within {@link #REACH_PAD_M} of a robot's radius plus our footprint's reach toward it at our
 *   heading, only the part of the command straight away from it is kept;</li>
 *   <li><b>Turns</b>: scaled from full at {@link #TURN_FREE_M} to none at {@link #TURN_STOP_M} from the HIVE frame (or
 *   a leg) and from each robot's radius: a turning square sweeps its half diagonal, so no turn swings a corner into
 *   the frame or a robot.</li>
 * </ol>
 * <b>UNKNOWN tracks</b> (not yet classified by a sign) are opponents here, with {@code Avoid.UNKNOWN_PAD_M} added to their
 * radius for the slow, stop, reach, and turn rules (a wider keep-out until classified); the contact rules (push limit,
 * pin) use the true radius, so the pad never starts a contact timer early.
 * G420 (no wedge moves): the slow and stop rules keep our footprint off any robot ahead, so avoidance never drives a
 * corner into a robot's side. Edge to edge is the track's radius plus our footprint's reach toward it at our heading;
 * contact is that edge at most {@link #CONTACT_M}. A gap of more than {@link #STALE_GAP_S} since the last call (the
 * drive step did not filter: the sticks drove, or no machine command ran) clears every timer and any back-off in
 * progress, so an old back-off never resumes later in a stale direction. Pure, bounded (3 tracks plus one box), zero
 * allocation; one instance per robot (it keeps timers).
 */
public final class RuleAvoider implements LocalAvoider {
    /** Tracks below this confidence are ignored. */
    public static final double MIN_TRACK_CONF = 0.3;
    /** Edge-to-edge distance that counts as contact (m) [TUNE]. */
    public static final double CONTACT_M = 0.04;
    /** Back-off distance (4 in, AUTONOMY.md 8) and speed. */
    public static final double BACKOFF_M = 0.1016;
    public static final double BACKOFF_MPS = 0.3;
    /** Our robot counts as still below this speed (m/s). */
    public static final double STILL_MPS = 0.05;
    /** A gap between calls longer than this (s) means the filter was not in use: timers and back-off are cleared. */
    public static final double STALE_GAP_S = 0.15;
    /** Commanding into a track: the command's speed toward it over this (m/s). */
    public static final double INTO_MPS = 0.05;
    /** The HIVE look-ahead (s, AUTONOMY.md 8: the next 0.3 s). */
    public static final double HIVE_LOOKAHEAD_S = 0.3;
    /** Inside the grown frame: the push back out, m/s per meter of depth, and its cap (m/s). */
    public static final double HIVE_PUSH_OUT_GAIN = 2.0;
    public static final double HIVE_PUSH_OUT_MAX_MPS = 0.25;
    /**
     * Turning is allowed in full this far from the frame (or beyond a robot's radius), and none at {@link #TURN_STOP_M}:
     * our half diagonal, the reach of a turning corner.
     */
    public static final double TURN_FREE_M = StaticKeepOuts.HALF_DIAGONAL_M + 0.06;
    public static final double TURN_STOP_M = StaticKeepOuts.HALF_DIAGONAL_M;
    /** The reach band's pad beyond their radius plus our footprint's reach toward them (m). */
    public static final double REACH_PAD_M = 0.02;
    /** Under the frame, our center keeps this far from a leg's center (m). */
    public static final double LEG_KEEP_M = StaticKeepOuts.HALF_DIAGONAL_M + StaticKeepOuts.LEG_HALF_M + 0.03;
    /** Defaults when the view lacks a tunable (the {@code QbTuning} defaults). */
    static final double D_SLOW = 0.9;
    static final double D_STOP = 0.15;
    static final double D_TTC = 0.4;
    static final double D_PUSH = 1.0;
    static final double D_PIN = 1.5;
    static final double D_YIELD = 1.5;
    static final double D_OPP = 1.0;
    static final double D_LOST = 0.3;
    static final double D_STATIONARY = 3.0;
    static final double D_UNKNOWN_PAD = 0.10;

    private final TuningView view;
    private final int slotSlow;
    private final int slotStop;
    private final int slotTtc;
    private final int slotPush;
    private final int slotPin;
    private final int slotYield;
    private final int slotOpp;
    private final int slotHive;
    private final int slotLost;
    private final int slotStationary;
    private final int slotUnknownPad;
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
    private long repathAsks;

    /** {@code view}: the tuning view the robot diffs at step 3 (null: the defaults). Setup only. */
    public RuleAvoider(TuningView view) {
        this.view = view;
        slotSlow = slot(view, "Avoid.SLOW_DIST_M");
        slotStop = slot(view, "Avoid.STOP_DIST_M");
        slotTtc = slot(view, "Avoid.TTC_STOP_S");
        slotPush = slot(view, "Avoid.PUSH_MAX_S");
        slotPin = slot(view, "Avoid.PIN_BACKOFF_S");
        slotYield = slot(view, "Avoid.YIELD_WAIT_S");
        slotOpp = slot(view, "Avoid.OPPONENT_WAIT_S");
        slotHive = slot(view, "Avoid.HIVE_MARGIN_M");
        slotLost = slot(view, "Avoid.LOST_TRUST_SPEED");
        slotStationary = slot(view, "World.STATIONARY_S");
        slotUnknownPad = slot(view, "Avoid.UNKNOWN_PAD_M");
    }

    private static int slot(TuningView v, String name) {
        return v == null ? -1 : v.slotOf(name, 0);
    }

    private double tuned(int s, double fallback) {
        return s >= 0 ? view.getDouble(s) : fallback;
    }

    /** A new OpMode: every timer and the back-off cleared. */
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
            reset(); // not called for a while: nothing it timed still holds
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
        double hiveGrow = StaticKeepOuts.hiveGrowM(tuned(slotHive, StaticKeepOuts.DEFAULT_HIVE_MARGIN_M));
        double speedIn = StrictMath.hypot(vx, vy);

        // 1. a back-off in progress owns the command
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

        // 2. lost pose trust
        if (!state.poseValid || state.loc.trust == Trust.LOST) {
            double cap = tuned(slotLost, D_LOST);
            if (cap < scale) {
                scale = cap;
                reason = AvoidResult.LOST_TRUST;
            }
        }

        // 3 to 8. the robot tracks
        double slow = tuned(slotSlow, D_SLOW);
        double stop = Math.min(tuned(slotStop, D_STOP), slow - 1e-3);
        double ttcStop = tuned(slotTtc, D_TTC);
        double stationaryS = tuned(slotStationary, D_STATIONARY);
        double unknownPad = Math.max(0.0, tuned(slotUnknownPad, D_UNKNOWN_PAD));
        double ourSpeed = StrictMath.hypot(state.vxMPerS, state.vyMPerS);
        boolean still = !(ourSpeed >= STILL_MPS);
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
            double tx = world.robotXM(i);
            double ty = world.robotYM(i);
            double dx = tx - x;
            double dy = ty - y;
            double dist = StrictMath.hypot(dx, dy);
            if (!(dist > 1e-6)) {
                continue;
            }
            double ux = dx / dist;
            double uy = dy / dist;
            // our footprint's reach toward the track at our heading (a square: the half side face on, the half
            // diagonal corner on); the track is a circle of its radius
            double rel = StrictMath.atan2(uy, ux) - h;
            double ourExt = Math.min(StaticKeepOuts.HALF_DIAGONAL_M,
                    StaticKeepOuts.HALF_SIDE_M * (Math.abs(StrictMath.cos(rel)) + Math.abs(StrictMath.sin(rel))));
            TrackKind kind = world.robotKind(i);
            boolean partner = kind == TrackKind.PARTNER;
            // an unknown robot may be an opponent: a wider keep-out until a sign classifies it
            double radius = world.robotRadiusM(i) + (kind == TrackKind.UNKNOWN ? unknownPad : 0.0);
            double contactEdge = dist - world.robotRadiusM(i) - ourExt;
            double edge = dist - radius - ourExt;
            // a turn swings our corners out to the half diagonal: none that would reach the other robot
            turn = Math.min(turn, clamp01((dist - radius - TURN_STOP_M) / (TURN_FREE_M - TURN_STOP_M)));
            double into = vx * ux + vy * uy;
            // contact rules: push limit and pin (on the true radius)
            if (contactEdge <= CONTACT_M) {
                if (into > INTO_MPS) {
                    pushS[i] += dt;
                } else {
                    pushS[i] = 0.0;
                }
                // G421 is about pinning an opponent: an opponent or an unknown robot, only while our command pushes
                // into it
                if (still && !partner && vxCmd * ux + vyCmd * uy > INTO_MPS) {
                    pinS[i] += dt;
                } else {
                    pinS[i] = 0.0;
                }
                double pushMax = tuned(slotPush, D_PUSH);
                double pinMax = tuned(slotPin, D_PIN);
                if (pushS[i] >= pushMax || pinS[i] >= pinMax) {
                    int why = pinS[i] >= pinMax ? AvoidResult.PIN_BACKOFF : AvoidResult.PUSH_LIMIT;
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
            // within reach (their radius plus our reach at this heading, turns held off by the turn scale): only a
            // move straight away from them is safe (it never closes the gap between two convex footprints); a slide
            // past could
            boolean held = false;
            if (edge < REACH_PAD_M) {
                double away = Math.min(0.0, vx * ux + vy * uy);
                if (StrictMath.hypot(vx - away * ux, vy - away * uy) > 1e-9 && reason == AvoidResult.CLEAR) {
                    reason = AvoidResult.SLOW_NEAR_ROBOT;
                }
                held = into > INTO_MPS;
                vx = away * ux;
                vy = away * uy;
                into = away;
            }
            // only tracks ahead in the travel direction count; one that holds us in the reach band times its wait
            if (!(speedIn > 1e-6) || into <= 0.0) {
                if (held) {
                    waitS[i] += dt;
                    if (waitS[i] >= (partner ? tuned(slotYield, D_YIELD) : tuned(slotOpp, D_OPP))) {
                        repath = true;
                    }
                } else {
                    waitS[i] = 0.0;
                }
                continue;
            }
            double s = clamp01((edge - stop) / (slow - stop));
            int why = s < 1.0 ? AvoidResult.SLOW_NEAR_ROBOT : AvoidResult.CLEAR;
            double closing = (vx - world.robotVxMps(i)) * ux + (vy - world.robotVyMps(i)) * uy;
            double ttc = closing > 1e-6 ? Math.max(0.0, edge) / closing : Double.POSITIVE_INFINITY;
            if (ttc < ttcStop) {
                s = 0.0;
                why = AvoidResult.STOP_TIME_TO_CONTACT;
            }
            boolean stationary = !partner && world.robotStationaryS(i) >= stationaryS;
            if (stationary && edge < slow) {
                // a parked defender: a hard keep-out; keep the part of the command past it, ask a re-path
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
                double limit = partner ? tuned(slotYield, D_YIELD) : tuned(slotOpp, D_OPP);
                if (partner) {
                    why = AvoidResult.YIELD;
                }
                if (waitS[i] >= limit) {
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
        if (repath) {
            repathAsks++;
        }
        out.reason = reason;

        // 9. the HIVE frame: slide along it, out of it, and no turn that swings a corner into a leg
        slideHive(x, y, hiveGrow, vx, vy, out);
        out.omegaRadPerS = w * Math.min(turn, hiveTurnScale(x, y));
        double speedOut = StrictMath.hypot(out.vxMps, out.vyMps);
        out.scale = speedIn > 1e-9 ? Math.min(1.0, speedOut / speedIn) : scale;
    }

    /**
     * The turn scale near the frame: 1 from {@link #TURN_FREE_M} out, 0 at {@link #TURN_STOP_M} (a square turned 45
     * degrees reaches its half diagonal: closer than that, a turn swings a corner into the frame).
     */
    static double hiveTurnScale(double x, double y) {
        if (StaticKeepOuts.insideHive(x, y, 0.0)) {
            // under the frame: only the legs bound the turn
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
     * Removes the part of (vx, vy) that would carry us into the grown HIVE frame within the look-ahead; inside it, adds
     * a push back out ({@link #HIVE_PUSH_OUT_GAIN} per meter of depth, at most {@link #HIVE_PUSH_OUT_MAX_MPS}).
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
        for (int k = 0; k < 2; k++) {
            double px = k == 0 ? x : x + out.vxMps * HIVE_LOOKAHEAD_S;
            double py = k == 0 ? y : y + out.vyMps * HIVE_LOOKAHEAD_S;
            StaticKeepOuts.hiveNormal(px, py, grow, n);
            double vn = out.vxMps * n[0] + out.vyMps * n[1];
            if (vn < 0.0) {
                out.vxMps -= vn * n[0];
                out.vyMps -= vn * n[1];
                if (out.reason == AvoidResult.CLEAR || out.reason == AvoidResult.LOST_TRUST) {
                    out.reason = AvoidResult.HIVE_SLIDE;
                }
            }
        }
        if (StaticKeepOuts.insideHive(x, y, 0.0)) {
            // under the frame (a driver took us there): the legs are what we can hit; keep off each by our half
            // diagonal, and leave through the open sides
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

    /** Under the frame: removes the part of the command toward a leg closer than {@link #LEG_KEEP_M}, and pushes off it. */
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
        repathAsks++;
    }

    private static double clamp01(double v) {
        return v < 0.0 ? 0.0 : v > 1.0 ? 1.0 : v;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    /** A back-off (push limit or pin) is driving. */
    public boolean backingOff() {
        return backoffLeftS > 0.0;
    }

    /** Back-offs started since construction (logs, tests). */
    public long backoffs() {
        return backoffs;
    }

    /** Loops that asked a re-path since construction (logs, tests). */
    public long repathAsks() {
        return repathAsks;
    }
}
