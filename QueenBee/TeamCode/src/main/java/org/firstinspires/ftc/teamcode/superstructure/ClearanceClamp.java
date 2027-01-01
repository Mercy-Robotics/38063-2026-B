package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.generated.ClearanceMap;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * Clamps each mechanism's setpoint against the generated {@link ClearanceMap}, using the other mechanisms' measured
 * positions. A clamp walks the path one map step at a time, at most a window of steps per loop, and returns the
 * farthest point that passed.
 * The lift is clamped first; the turret, hood, and shovel are then checked at both the measured lift height and the
 * lift's clamped command, so moves asked on the same loop never both pass.
 * Fails closed: a non-finite position or target returns NaN, which the caller turns into a hold. Any shovel move past
 * STOW and GATE also checks the SWEEP cell [VERIFY SHOVEL-v2].
 */
public final class ClearanceClamp {
    /** Grid steps walked per loop. */
    public static final int LIFT_WINDOW = 8;
    public static final int TURRET_WINDOW = 6;
    public static final int HOOD_WINDOW = 4;
    /** Lift heights sampled for a shovel move. */
    public static final int SHOVEL_LIFT_SAMPLES = 4;
    /** The per-loop look-up budget. */
    public static final int MAX_CHECKS_PER_LOOP = 64;

    /** Radians; the grid spans the two hard stops. */
    static final double TURRET_STEP_RAD = 2.0 * Math.abs(QbConfig.Turret.ZERO_STOP_RAD)
            / (ClearanceMap.TURRET_STEPS - 1);
    /** Radians; the grid spans the hood stops. */
    static final double HOOD_STEP_RAD = (QbConfig.Hood.STOP_HIGH_RAD - QbConfig.Hood.STOP_LOW_RAD)
            / (ClearanceMap.HOOD_STEPS - 1);

    private enum Axis { LIFT, TURRET, HOOD }
    private int checks;

    public void beginLoop() {
        checks = 0;
    }

    /** Look-ups since {@link #beginLoop}. */
    public int checks() {
        return checks;
    }

    private boolean ok(double liftM, double turretRad, double hoodRad, ShovelPose shovel) {
        checks++;
        return shovel != null && ClearanceMap.allowed(liftM, turretRad, hoodRad, shovel.clearance());
    }

    private static boolean liftMoves(double liftCmdM, double liftNowM) {
        return Double.isFinite(liftCmdM) && Math.abs(liftCmdM - liftNowM) > 1e-9;
    }
    /**
     * The lift setpoint (m) allowed this loop; NaN = hold. {@code shovelCmd} is the shovel's commanded pose, checked
     * too when it differs from the measured one.
     */
    public double clampLift(double targetM, double liftNowM, double turretNowRad, double hoodNowRad,
                            ShovelPose shovelNow, ShovelPose shovelCmd) {
        if (!Double.isFinite(targetM) || !Double.isFinite(liftNowM) || !Double.isFinite(turretNowRad) || !Double.isFinite(hoodNowRad)
                || shovelNow == null) {
            return Double.NaN;
        }
        // The commanded pose counts only where it is allowed at the lift's height. Elsewhere the shovel is held, so the
        // lift may move toward clearance.
        ShovelPose second = shovelCmd != null && shovelCmd != shovelNow
                && ok(liftNowM, turretNowRad, hoodNowRad, shovelCmd) ? shovelCmd : null;
        return walk(Axis.LIFT, targetM, liftNowM, ClearanceMap.LIFT_STEP_M, LIFT_WINDOW, liftNowM, liftNowM,
                turretNowRad, hoodNowRad, shovelNow, second);
    }

    /** The turret setpoint (rad) allowed this loop; NaN = hold. */
    public double clampTurret(double targetRad, double turretNowRad, double liftNowM, double liftCmdM, double hoodNowRad,
                              ShovelPose shovelNow) {
        if (!Double.isFinite(targetRad) || !Double.isFinite(turretNowRad) || !Double.isFinite(liftNowM) || !Double.isFinite(hoodNowRad)
                || shovelNow == null) {
            return Double.NaN;
        }
        return walk(Axis.TURRET, targetRad, turretNowRad, TURRET_STEP_RAD, TURRET_WINDOW, liftNowM, liftCmdM,
                turretNowRad, hoodNowRad, shovelNow, liftMoves(liftCmdM, liftNowM) ? shovelNow : null);
    }

    /** The hood setpoint (rad) allowed this loop; NaN = hold. */
    public double clampHood(double targetRad, double hoodNowRad, double liftNowM, double liftCmdM, double turretNowRad,
                            ShovelPose shovelNow) {
        if (!Double.isFinite(targetRad) || !Double.isFinite(hoodNowRad) || !Double.isFinite(liftNowM) || !Double.isFinite(turretNowRad)
                || shovelNow == null) {
            return Double.NaN;
        }
        return walk(Axis.HOOD, targetRad, hoodNowRad, HOOD_STEP_RAD, HOOD_WINDOW, liftNowM, liftCmdM, turretNowRad,
                hoodNowRad, shovelNow, liftMoves(liftCmdM, liftNowM) ? shovelNow : null);
    }

    /**
     * True when the shovel may move from {@code now} to {@code target} at every lift height from the measured one to
     * {@code liftCmdM} (NaN = the lift holds).
     */
    public boolean shovelAllowed(ShovelPose target, ShovelPose now, double liftNowM, double liftCmdM,
                                 double turretNowRad, double hoodNowRad) {
        if (target == null || now == null || !Double.isFinite(liftNowM) || !Double.isFinite(turretNowRad) || !Double.isFinite(hoodNowRad)) {
            return false;
        }
        double liftEnd = Double.isFinite(liftCmdM) ? liftCmdM : liftNowM;
        boolean sweep = target.isOut() || now.isOut();
        int n = Math.abs(liftEnd - liftNowM) < 1e-9 ? 1 : SHOVEL_LIFT_SAMPLES;
        for (int i = 0; i < n; i++) {
            double l = n == 1 ? liftNowM : liftNowM + (liftEnd - liftNowM) * i / (n - 1);
            if (!ok(l, turretNowRad, hoodNowRad, target)) {
                return false;
            }
            if (sweep && target != ShovelPose.SWEEP && !ok(l, turretNowRad, hoodNowRad, ShovelPose.SWEEP)) {
                return false;
            }
        }
        return true;
    }

    /**
     * {@link #shovelAllowed} at every turret angle of the map: for an unknown angle. It goes over the look-up budget,
     * only while the turret has no zero and the shovel wants to move.
     */
    public boolean shovelAllowedAtEveryTurret(ShovelPose target, ShovelPose now, double liftNowM, double liftCmdM,
                                              double hoodNowRad) {
        for (int i = 0; i < ClearanceMap.TURRET_STEPS; i++) {
            double turret = Math.toRadians(ClearanceMap.TURRET_MIN_DEG + i * ClearanceMap.TURRET_STEP_DEG);
            if (!shovelAllowed(target, now, liftNowM, liftCmdM, turret, hoodNowRad)) {
                return false;
            }
        }
        return true;
    }

    /**
     * Walks one axis from {@code now} toward {@code target}. Each point is checked at (lift, a), and at (lift2, b) when
     * b is not null.
     */
    private double walk(Axis axis, double target, double now, double step, int window, double lift, double lift2,
                        double turretRad, double hoodRad, ShovelPose a, ShovelPose b) {
        double d = target - now;
        if (Math.abs(d) < 1e-12) {
            return target;
        }
        double dir = d > 0 ? 1.0 : -1.0;
        double best = now;
        for (int i = 1; i <= window; i++) {
            double p = now + dir * step * i;
            boolean last = dir * (target - p) <= 0.0;
            if (last) {
                p = target;
            }
            double t = axis == Axis.TURRET ? p : turretRad;
            double h = axis == Axis.HOOD ? p : hoodRad;
            double l = axis == Axis.LIFT ? p : lift;
            double l2 = axis == Axis.LIFT ? p : lift2;
            if (!ok(l, t, h, a) || (b != null && !ok(l2, t, h, b))) {
                return best;
            }
            best = p;
            if (last) {
                return target;
            }
        }
        return best;
    }
}
