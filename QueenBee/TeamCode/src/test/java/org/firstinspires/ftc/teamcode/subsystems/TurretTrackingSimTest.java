package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * The turret on a simple plant tracks a fixed target within 1 deg while the robot drives and turns, up to the fastest
 * moving shot.
 */
public class TurretTrackingSimTest {
    private static final double DT = 0.02;
    private static final double LAG_S = 0.03;
    private static final double DEADBAND = 0.06;
    private static final double TARGET_RANGE_M = 3.0;
    private static final double SETTLE_S = 0.4;
    private static final int LEVELS = 6;
    /** Only the fastest level may meet the stop's own limit, and only this close to a stop (deg). */
    private static final double LIMITED_PAST_DEG = 140.0;

    /** {@code top}: what full power really gives, measured and entered (deg/s). */
    static double worstErrorDeg(double speedMps, double yawDegPerS, double top) {
        Turret t = new Turret(null);
        t.freeDegPerS = top;
        t.kV = 12.0 * (1.0 - DEADBAND) / top;
        t.kS = 12.0 * DEADBAND;
        double yaw = Math.toRadians(yawDegPerS);
        // sweeps from +150 deg downward (the robot turns left), inside the soft limits
        double startHeading = 0.0;
        double x = 0.0;
        double y = 0.0;
        // the turret shoots rearward at zero, so a target at bearing -30 starts it at +150
        double tx = TARGET_RANGE_M * Math.cos(Math.toRadians(-30.0));
        double ty = TARGET_RANGE_M * Math.sin(Math.toRadians(-30.0));
        double run = yawDegPerS > 0.0 ? Math.min(2.5, 280.0 / yawDegPerS) : 2.5;
        double theta = 150.0;
        double speed = 0.0;
        double worst = 0.0;
        for (double time = 0.0; time < run; time += DT) {
            double heading = startHeading + yaw * time;
            double bearing = Math.atan2(ty - y, tx - x);
            // the robot drives along +y
            double dx = tx - x;
            double dy = ty - y;
            double r2 = dx * dx + dy * dy;
            double bearingRate = (dy * 0.0 - dx * speedMps) / r2;
            double wantDeg = Turret.fieldLockDeg(bearing, heading);
            double rate = Math.toDegrees(bearingRate) - yawDegPerS;
            if (Math.abs(rate) > t.speedLimitDegPerS(theta, rate > 0.0, t.tWorstS())) {
                // near a hard stop the stop's own limit is slower than this turn: it lags, and the shot is refused
                System.out.printf("TURRET %.2f m/s, %.0f deg/s, top %.0f: limited from %.0f deg%n", speedMps, yawDegPerS,
                        top, theta);
                assertTrue("limited at " + speedMps + " m/s, " + yawDegPerS + " deg/s from " + theta + " deg",
                        speedMps >= 0.5 + 0.25 * (LEVELS - 2) && Math.abs(theta) > LIMITED_PAST_DEG);
                break;
            }
            if (time >= SETTLE_S) {
                double goal = TurretWrap.choose(wantDeg, theta, 190.0);
                worst = Math.max(worst, Math.abs(goal - theta));
            }
            t.track(Math.toRadians(wantDeg), bearingRate, yaw);
            double p = t.update(Math.round(theta * Turret.COUNTS_PER_DEG), 0.0, speed * Turret.COUNTS_PER_DEG, true,
                    12.0, DT);
            // deadband, top speed, first-order lag
            double target = Math.abs(p) <= DEADBAND ? 0.0
                    : Math.signum(p) * (Math.abs(p) - DEADBAND) / (1.0 - DEADBAND) * top;
            speed += (target - speed) * Math.min(1.0, DT / LAG_S);
            theta += speed * DT;
            y += speedMps * DT;
        }
        return worst;
    }

    @Test
    public void withinOneDegreeAtEveryLadderLevel() {
        for (int level = 0; level < LEVELS; level++) {
            double v = level == 0 ? 0.0 : 0.5 + 0.25 * (level - 1);
            double w = level == 0 ? 0.0 : 60.0 + 30.0 * (level - 1);
            for (double top : new double[] {Turret.TOP_DEG_PER_S, new Turret(null).freeDegPerS}) {
                double e = worstErrorDeg(v, w, top);
                assertTrue("L" + level + " (" + v + " m/s, " + w + " deg/s), top " + top + ": " + e + " deg", e <= 1.0);
            }
        }
    }
}
