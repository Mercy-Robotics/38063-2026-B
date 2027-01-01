package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.Detour;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;

/**
 * Drives to a field pose: speed = min(v_max, sqrt(2 a d)) starting from the measured speed, fading into a P term near
 * the goal, with a friction floor, a settle window, and a timeout. With an approach heading it first goes to a point
 * {@code straightInRadius} behind the goal, then straight in. Outputs are robot-frame powers before the caps. Field
 * frame, SI.
 */
public final class DriveToPose {
    /** The profile fades to the P term over this last distance. */
    public static final double FADE_M = 0.0762;
    /** m/s per m */
    public static final double KP_POS = 3.0;
    /** The share of the speed across the line that is commanded back; 1 would ring on a chassis with no lag. */
    public static final double K_CROSS = 0.5;
    /** power per rad */
    public static final double KP_HEADING = Double.parseDouble(System.getProperty("kh","1.2"));
    public static final double MAX_TURN = Double.parseDouble(System.getProperty("mt","0.6"));
    /** Friction floor (power) outside the tolerance: the motors' dead zone (0.06) plus the rolling drag. */
    public static final double KS_POWER = 0.10;
    /** Time inside the tolerances before {@link #done()}. */
    public static final double SETTLE_S = 0.15;
    /**
     * Farther off the approach line than this fraction of the distance behind the goal: go to the entry point first.
     */
    public static final double LINE_SLOPE = 0.25;
    /** How far the chassis lags the command (s): with an approach leg, braking starts this much earlier. */
    public static final double LAG_S = 0.20; // VERIFY

    private final AccelCaps caps;
    private final Detour detour = new Detour();
    private boolean detourOn;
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

    public DriveToPose(AccelCaps caps) {
        this.caps = caps;
    }

    /** Routes every goal around the HIVE frame (G417); off by default. */
    public DriveToPose useDetour(boolean on) {
        detourOn = on;
        return this;
    }

    /**
     * @param approachRad the heading of the straight-in leg (NaN: straight to the goal)
     * @param maxPowerScale the largest translation power (0 to 1)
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

    public void cancel() {
        active = false;
        fwd = 0.0;
        left = 0.0;
        turn = 0.0;
    }

    /**
     * One loop at lift key {@code s}; {@code vx} and {@code vy} are field velocity. A non-finite pose gives zero
     * output.
     */
    public void step(double x, double y, double h, double vx, double vy, double s, double dtS) {
        fwd = 0.0;
        left = 0.0;
        turn = 0.0;
        if (!active || !Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(h)) {
            return;
        }
        double dt = Double.isFinite(dtS) ? Math.max(0.0, dtS) : 0.0;
        elapsedS += dt;
        if (elapsedS > timeoutS) {
            timedOut = true;
        }
        // the entry point until on the approach line, then the goal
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
            // the speed across the line must die inside it, or the robot swings past and hunts back
            double across = Double.isFinite(vx) && Double.isFinite(vy) ? Math.abs(-vx * uy + vy * ux) : 0.0;
            double swing = across * LAG_S + across * across / (2.0 * caps.userCap(s));
            boolean onLine = lateral <= LINE_SLOPE * behind + tolPos || behind <= radius && lateral <= tolPos * 2;
            if (behind > 0 && onLine && swing <= lateral + LINE_SLOPE * behind + tolPos) {
                straightIn = true;
            } else {
                tx = gx - radius * ux;
                ty = gy - radius * uy;
                // only the speed along the next leg carries through the entry point: a corner needs braking
                double toX = tx - x;
                double toY = ty - y;
                double n = StrictMath.hypot(toX, toY);
                extra = n > 1e-9 ? radius * Math.max(0.0, (toX * ux + toY * uy) / n) : 0.0;
            }
        }
        if (detourOn) {
            detour.plan(x, y, tx, ty, StaticKeepOuts.hiveGrowM(StaticKeepOuts.HIVE_MARGIN_M));
            if (!detour.direct()) {
                double nx = detour.nextX();
                double ny = detour.nextY();
                extra += Math.max(0.0, detour.length() - StrictMath.hypot(nx - x, ny - y));
                tx = nx;
                ty = ny;
            }
        }
        double ex = tx - x;
        double ey = ty - y;
        double d = StrictMath.hypot(ex, ey);
        distance = StrictMath.hypot(gx - x, gy - y);
        double headErr = FieldFrames.wrapRad(gh - h);
        double vFull = AccelCaps.FULL_POWER_SPEED_MPS;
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
        double lag = Double.isNaN(approach) ? 0.0 : LAG_S;
        double vProfile = Math.min(vMax, a * (StrictMath.sqrt(lag * lag + 2.0 * remaining / a) - lag));
        double vToward = Double.isFinite(vx) && Double.isFinite(vy) ? vx * dirX + vy * dirY : 0.0;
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
        // brake the speed across the line to the goal, or the robot circles the goal at the acceleration cap
        double crossX = Double.isFinite(vx) && Double.isFinite(vy) ? vx - vToward * dirX : 0.0;
        double crossY = Double.isFinite(vx) && Double.isFinite(vy) ? vy - vToward * dirY : 0.0;
        fwd = rdx * power - K_CROSS * (crossX * c + crossY * sn) / vFull;
        left = rdy * power - K_CROSS * (-crossX * sn + crossY * c) / vFull;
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

    public boolean active() {
        return active;
    }

    public boolean done() {
        return done;
    }

    public boolean timedOut() {
        return timedOut;
    }

    public boolean straightIn() {
        return straightIn;
    }

    public double distance() {
        return distance;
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
