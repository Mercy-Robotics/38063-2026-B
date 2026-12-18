package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.Detour;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;

/**
 * Drive to a field pose (PORT-MAP.md 8.2 "DriveToPose", the five-team recipe, championship D3; LOCALIZATION.md 11.4),
 * used by the TeleOp assists, the dock's LINE_UP, and the park. {@code GoToPose} stays for the AUTO skeleton (M6).
 * <ol>
 *   <li>Distance profile: speed = min(v_max, sqrt(2 a d)) on the remaining distance d, a from the {@link AccelCaps}
 *   box along the direction of travel.</li>
 *   <li>Seed: the profile starts from the measured speed toward the goal, so a moving hand-off has no jerk.</li>
 *   <li>Fading feedforward: the profile speed fades to 0 over the last {@link #FADE_M}; a P term on the error takes
 *   over.</li>
 *   <li>Friction floor: at least {@link #KS_POWER} while outside the position tolerance.</li>
 *   <li>Settle window: done when inside the tolerances for {@link #SETTLE_S}, not on the first touch.</li>
 *   <li>Timeout per goal.</li>
 * </ol>
 * Plus the approach: with an approach heading, the robot first goes to an entry point {@code straightInRadius} behind
 * the goal on that heading's line, then straight in (the dock and the park spot). Field frame F, SI units; outputs are
 * robot-frame powers ({@link #forward()}, {@link #left()}, {@link #turn()}) before the caps. Pure, allocation-free.
 * <p>
 * AUTONOMY.md 7: with {@link #useDetour} on, the point it drives at is the first waypoint of a {@link Detour} around the
 * HIVE frame grown by our half diagonal plus {@code Avoid.HIVE_MARGIN_M} (the straight assist drives crossed a HIVE
 * leg, G417); the profile then runs on the whole route's length. Off (the default) it drives straight, as before.
 */
public final class DriveToPose {
    /** The feedforward fades over this last distance (3 in) [TUNE]. */
    public static final double FADE_M = 0.0762;
    /** Position P gain (m/s per m) [TUNE]. */
    public static final double KP_POS = 3.0;
    /** Heading P gain (power per rad) [TUNE]. */
    public static final double KP_HEADING = 1.2;
    /** Largest turn power [TUNE]. */
    public static final double MAX_TURN = 0.6;
    /** Friction floor (power) outside the tolerance [TUNE, the same kS as the sim and Pedro]. */
    public static final double KS_POWER = 0.06;
    /** Settle window (s) [TUNE]. */
    public static final double SETTLE_S = 0.15;
    /** Off the approach line by more than this fraction of the distance behind the goal: go to the entry point first. */
    public static final double LINE_SLOPE = 0.25;

    private final AccelCaps caps;
    private final TuningView view;
    private final int slotFullSpeed;
    private final int slotHiveMargin;
    private final Detour detour = new Detour();
    private boolean detourOn;
    private boolean detouring;

    // goal
    private double gx;
    private double gy;
    private double gh;
    private double approach = Double.NaN;
    private double radius;
    private double tolPos;
    private double tolHead;
    private double timeoutS;
    private double maxPower = 1.0;
    private boolean active;

    // run state
    private double elapsedS;
    private double insideS;
    private double vCmd;
    private boolean seeded;
    private boolean done;
    private boolean timedOut;
    private boolean straightIn;
    private double fwd;
    private double left;
    private double turn;
    private double distance = Double.NaN;

    public DriveToPose(AccelCaps caps, TuningView view) {
        this.caps = caps;
        this.view = view;
        int s = view.slotOf("DriveAccel.FULL_POWER_SPEED_MPS", 0);
        if (s < 0) {
            throw new IllegalStateException("DriveToPose: DriveAccel.FULL_POWER_SPEED_MPS is missing from the view");
        }
        slotFullSpeed = s;
        slotHiveMargin = view.slotOf("Avoid.HIVE_MARGIN_M", 0);
    }

    /** Routes every goal around the HIVE frame (AUTONOMY.md 7); false (the default) drives straight. Setup only. */
    public DriveToPose useDetour(boolean on) {
        detourOn = on;
        return this;
    }

    /** The HIVE detour is on. */
    public boolean detourOn() {
        return detourOn;
    }

    /** The last step drove at a detour waypoint, not at the target itself. */
    public boolean detouring() {
        return detouring;
    }

    /** The detour of the last step (its waypoints; meaningful while {@link #detouring()}). */
    public Detour detour() {
        return detour;
    }

    /**
     * A new goal (F: m, m, rad).
     *
     * @param approachRad      the heading of the final straight-in leg (NaN: straight to the goal)
     * @param straightInRadius the length of the straight-in leg (m)
     * @param tolPosM          position tolerance (m)
     * @param tolHeadRad       heading tolerance (rad)
     * @param timeout          s
     * @param maxPowerScale    the largest translation power (0..1)
     */
    public void setGoal(double x, double y, double headingRad, double approachRad, double straightInRadius,
                        double tolPosM, double tolHeadRad, double timeout, double maxPowerScale) {
        gx = x;
        gy = y;
        gh = headingRad;
        approach = approachRad;
        radius = Math.max(0.0, straightInRadius);
        tolPos = tolPosM;
        tolHead = tolHeadRad;
        timeoutS = timeout;
        maxPower = Math.max(0.0, Math.min(1.0, maxPowerScale));
        active = true;
        elapsedS = 0.0;
        insideS = 0.0;
        seeded = false;
        done = false;
        timedOut = false;
        straightIn = Double.isNaN(approachRad);
        fwd = 0.0;
        left = 0.0;
        turn = 0.0;
    }

    /** Stops: no goal, zero output. */
    public void cancel() {
        active = false;
        detouring = false;
        fwd = 0.0;
        left = 0.0;
        turn = 0.0;
    }

    /**
     * One loop from the pose (F) and the field velocity, at lift key {@code s}, over {@code dtS}. A non-finite pose
     * gives zero output.
     */
    public void step(double x, double y, double h, double vx, double vy, double s, double dtS) {
        fwd = 0.0;
        left = 0.0;
        turn = 0.0;
        if (!active || !finite(x) || !finite(y) || !finite(h)) {
            return;
        }
        double dt = finite(dtS) ? Math.max(0.0, dtS) : 0.0;
        elapsedS += dt;
        if (elapsedS > timeoutS) {
            timedOut = true;
        }
        // the target point: the entry point until on the approach line, then the goal
        double tx = gx;
        double ty = gy;
        double extra = 0.0;
        if (!straightIn) {
            double ux = StrictMath.cos(approach);
            double uy = StrictMath.sin(approach);
            double rx = x - gx;
            double ry = y - gy;
            double behind = -(rx * ux + ry * uy);
            double lateral = Math.abs(-rx * uy + ry * ux);
            if (behind > 0 && (lateral <= LINE_SLOPE * behind + tolPos || behind <= radius && lateral <= tolPos * 2)) {
                straightIn = true;
            } else {
                tx = gx - radius * ux;
                ty = gy - radius * uy;
                extra = radius;
            }
        }
        detouring = false;
        if (detourOn) {
            double margin = slotHiveMargin >= 0 ? view.getDouble(slotHiveMargin) : StaticKeepOuts.DEFAULT_HIVE_MARGIN_M;
            detour.plan(x, y, tx, ty, StaticKeepOuts.hiveGrowM(margin));
            if (!detour.direct()) {
                double nx = detour.nextX();
                double ny = detour.nextY();
                extra += Math.max(0.0, detour.length() - StrictMath.hypot(nx - x, ny - y));
                tx = nx;
                ty = ny;
                detouring = true;
            }
        }
        double ex = tx - x;
        double ey = ty - y;
        double d = StrictMath.hypot(ex, ey);
        distance = StrictMath.hypot(gx - x, gy - y);
        double headErr = FieldFrames.wrapRad(gh - h);
        double vFull = view.getDouble(slotFullSpeed);
        // direction in the robot frame
        double c = StrictMath.cos(h);
        double sn = StrictMath.sin(h);
        double dirX = d > 1e-9 ? ex / d : 0.0;
        double dirY = d > 1e-9 ? ey / d : 0.0;
        double rdx = dirX * c + dirY * sn;
        double rdy = -dirX * sn + dirY * c;
        double a = caps.alongRobot(s, rdx, rdy);
        double vMax = maxPower * vFull;
        double remaining = d + extra;
        double vProfile = Math.min(vMax, StrictMath.sqrt(2.0 * a * remaining));
        double vToward = finite(vx) && finite(vy) ? vx * dirX + vy * dirY : 0.0;
        if (!seeded) {
            vCmd = Math.max(0.0, Math.min(vMax, vToward));
            seeded = true;
        }
        vCmd = Math.min(vProfile, vCmd + a * dt);
        double w = extra > 0 ? 1.0 : Math.max(0.0, Math.min(1.0, d / FADE_M));
        double speed = Math.min(vMax, w * vCmd + (1.0 - w) * KP_POS * d);
        double power = speed / vFull;
        boolean insidePos = distance <= tolPos;
        boolean insideHead = Math.abs(headErr) <= tolHead;
        if (!insidePos && power < KS_POWER) {
            power = Math.min(KS_POWER, maxPower);
        }
        if (insidePos) {
            power = Math.min(power, KP_POS * d / vFull);
        }
        fwd = rdx * power;
        left = rdy * power;
        turn = Math.max(-MAX_TURN, Math.min(MAX_TURN, KP_HEADING * headErr));
        if (insideHead) {
            turn *= 0.5;
        }
        if (insidePos && insideHead) {
            insideS += dt;
            if (insideS >= SETTLE_S) {
                done = true;
            }
        } else {
            insideS = 0.0;
        }
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    public boolean active() {
        return active;
    }

    /** Inside the tolerances for the settle window. */
    public boolean done() {
        return done;
    }

    public boolean timedOut() {
        return timedOut;
    }

    /** On the straight-in leg (or no approach). */
    public boolean straightIn() {
        return straightIn;
    }

    /** Distance to the goal on the last step (m; NaN before). */
    public double distance() {
        return distance;
    }

    /** The profile speed command on the last step (m/s). */
    public double speedCommand() {
        return vCmd;
    }

    public double forward() {
        return fwd;
    }

    public double left() {
        return left;
    }

    public double turn() {
        return turn;
    }

    public double goalX() {
        return gx;
    }

    public double goalY() {
        return gy;
    }

    public double goalHeading() {
        return gh;
    }
}
