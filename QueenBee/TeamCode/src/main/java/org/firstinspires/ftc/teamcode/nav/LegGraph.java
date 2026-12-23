package org.firstinspires.ftc.teamcode.nav;

import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.Detour;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;

/**
 * The drive-time model behind the TeleOp planner: the {@link Detour} route around the HIVE frame, timed as
 * {@code DriveToPose} drives it (within 15 % of the drive sim). Allocation-free per query; one instance per user.
 */
public final class LegGraph implements LegTimes {
    /** Settle window plus the last fade (s) [fit to the drive sim; MEASURE on the robot]. */
    private static final double FINISH_S = 0.64;
    /** Re-aim per HIVE corner (s) [fit to the drive sim]. */
    private static final double CORNER_S = 0.12;
    /** The mecanum mix shares power between turn and translation (s per rad) [fit to the drive sim; MEASURE]. */
    private static final double TURN_DRIVE_S_PER_RAD = 0.13;
    /** The heading controller's turn rate at its largest power (rad/s) [est]. */
    private static final double TURN_RAD_PER_S = 2.4;
    /** The assist speed cap (fraction of full). */
    static final double POWER_SCALE = 0.8;
    private static final double G = 9.80665;
    private static final double HIVE_GROW_M = StaticKeepOuts.hiveGrowM(StaticKeepOuts.HIVE_MARGIN_M);

    private final TuningView view;
    private final int slotDown;
    private final int slotUp;
    private final Detour detour = new Detour();

    /** {@code view}: null for the defaults. */
    public LegGraph(TuningView view) {
        this.view = view;
        slotDown = view == null ? -1 : view.slotOf("DriveAccel.CAP_LIFT_DOWN_G", 0);
        slotUp = view == null ? -1 : view.slotOf("DriveAccel.CAP_LIFT_UP_G", 0);
    }

    @Override
    public double legTimeS(double fromXM, double fromYM, double fromHeadingRad, double toXM, double toYM,
                           double toHeadingRad, boolean liftUp) {
        if (!finite(fromXM) || !finite(fromYM) || !finite(toXM) || !finite(toYM)) {
            return Double.POSITIVE_INFINITY;
        }
        detour.plan(fromXM, fromYM, toXM, toYM, HIVE_GROW_M);
        double dh = finite(fromHeadingRad) && finite(toHeadingRad)
                ? Math.abs(FieldFrames.wrapRad(toHeadingRad - fromHeadingRad)) : 0.0;
        double lengthM = detour.length();
        if (!(lengthM > 0.0)) {
            return dh / TURN_RAD_PER_S;
        }
        double v = POWER_SCALE * AccelCaps.FULL_POWER_SPEED_MPS;
        double a = (liftUp ? tuned(slotUp, 0.284) : tuned(slotDown, 0.328)) * G;
        double tDrive = lengthM < v * v / a ? 2.0 * StrictMath.sqrt(lengthM / a) : lengthM / v + v / a;
        tDrive += detour.corners() * CORNER_S + FINISH_S + TURN_DRIVE_S_PER_RAD * dh;
        return Math.max(tDrive, dh / TURN_RAD_PER_S + FINISH_S);
    }

    private double tuned(int slot, double fallback) {
        return slot >= 0 ? view.getDouble(slot) : fallback;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
