package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.ImuInputs;

/**
 * The spin watchdog (LOCALIZATION.md 6.6.6; AUTO-SPIN.md 6.1): it catches a frozen or wrong heading that the fault rules
 * miss, and only in AUTO (a TeleOp spin is the driver's). Two trip rules:
 * <ol>
 *   <li><b>No progress</b>: the drive asks for nearly full turn ({@code |turn| > Loc.SPIN_TURN_CMD} of the heading
 *       controller's output) for {@code Loc.SPIN_NO_PROGRESS_S} while the heading error does not shrink by
 *       {@link #PROGRESS_RAD}. Each shrink of that size restarts the time, so a planned 180 deg pre-turn or any hard turn
 *       that makes progress never trips.</li>
 *   <li><b>Turning in place</b>: the healthy hub IMU measures more than {@code Loc.SPIN_IMU_DPS} of turn for
 *       {@code Loc.SPIN_IMU_S} while the commanded path turns less than {@code Loc.SPIN_PATH_TURN_DPS} (15) and the
 *       robot translates under {@code Loc.SPIN_TRANSLATE_MPS} (0.1).</li>
 * </ol>
 * A trip is {@link RejectReason#SPIN_WATCHDOG} and the hold for the rest of AUTO. The turn command comes from the four
 * drive powers ({@link #turnOf}, the {@code drive/MecanumMath} mix: {@code turn = (fr + br - fl - bl) / 4}, counter-clockwise
 * positive). Pure Java, SI, no allocation after construction.
 */
public final class SpinWatchdog {
    /** A heading-error shrink that counts as progress (rad) [est, TUNE]. */
    public static final double PROGRESS_RAD = Math.toRadians(5.0);

    /** One loop's result, filled in place. */
    public static final class Out {
        /** Tripped (latched for the OpMode). */
        public boolean tripped;
        /** This loop: the trip ({@code SPIN_WATCHDOG}). */
        public boolean tripEvent;
        /** Rule 1 tripped (false: rule 2). */
        public boolean byNoProgress;
        /** The turn command this loop (-1 to 1, counter-clockwise positive). */
        public double turnCmd;
        /** Seconds rule 1 and rule 2 have held. */
        public double saturatedS;
        public double inPlaceS;
    }

    private final Out out = new Out();
    private final TuningView view;
    private final int slotTurnCmd;
    private final int slotNoProgressS;
    private final int slotImuRate;
    private final int slotImuS;
    private final int slotPathTurn;
    private final int slotTranslate;

    private boolean saturated;
    private double satStartS;
    private double satErr0;
    private boolean inPlace;
    private double inPlaceStartS;
    private boolean lastImuInPlace;
    private boolean tripped;

    /** A watchdog over this tuning view (slots looked up once here). */
    public SpinWatchdog(TuningView view) {
        this.view = view;
        slotTurnCmd = OdometryGuard.slot(view, "Loc.SPIN_TURN_CMD");
        slotNoProgressS = OdometryGuard.slot(view, "Loc.SPIN_NO_PROGRESS_S");
        slotImuRate = OdometryGuard.slot(view, "Loc.SPIN_IMU_DPS");
        slotImuS = OdometryGuard.slot(view, "Loc.SPIN_IMU_S");
        slotPathTurn = OdometryGuard.slot(view, "Loc.SPIN_PATH_TURN_DPS");
        slotTranslate = OdometryGuard.slot(view, "Loc.SPIN_TRANSLATE_MPS");
    }

    /** This watchdog's result (filled in place by {@link #process}). */
    public Out out() {
        return out;
    }

    /** A new OpMode. */
    public void reset() {
        saturated = false;
        inPlace = false;
        lastImuInPlace = false;
        tripped = false;
    }

    /** The turn part of the four drive powers ({@code MecanumMath} order and signs; counter-clockwise positive). */
    public static double turnOf(DriveOutputs cmd) {
        return (cmd.power(DriveOutputs.FR) + cmd.power(DriveOutputs.BR) - cmd.power(DriveOutputs.FL)
                - cmd.power(DriveOutputs.BL)) / 4.0;
    }

    /**
     * One loop.
     *
     * @param cmd               last loop's drive command
     * @param headingErrRad     the heading controller's error (target minus heading, rad)
     * @param pathTurnRadPerS   the turn rate the path commands (rad/s)
     * @param speedMps          the measured translation speed (m/s)
     * @param imu               this loop's hub IMU inputs (rule 2 uses fresh samples)
     * @param imuHealthy        the IMU passes the 6.4 health rules
     * @param auto              AUTO is running (the watchdog is off otherwise)
     * @param ctx               this loop's time
     * @param sig               the guards' signals (may be null in a bare test)
     * @return true once tripped
     */
    public boolean process(DriveOutputs cmd, double headingErrRad, double pathTurnRadPerS, double speedMps, ImuInputs imu,
                           boolean imuHealthy, boolean auto, LoopContext ctx, LocSignals sig) {
        out.tripEvent = false;
        double turn = cmd == null ? 0.0 : turnOf(cmd);
        out.turnCmd = turn;
        if (!auto) {
            saturated = false;
            inPlace = false;
            lastImuInPlace = false;
            out.saturatedS = 0.0;
            out.inPlaceS = 0.0;
            out.tripped = tripped;
            return tripped;
        }
        double now = ctx.tS;

        // Rule 1: a saturated turn command with no heading progress.
        double err = Math.abs(headingErrRad);
        if (Math.abs(turn) > view.getDouble(slotTurnCmd)) {
            if (!saturated || err <= satErr0 - PROGRESS_RAD) {
                saturated = true;
                satStartS = now;
                satErr0 = err;
            }
        } else {
            saturated = false;
        }
        out.saturatedS = saturated ? now - satStartS : 0.0;
        boolean rule1 = saturated && out.saturatedS + 1e-9 >= view.getDouble(slotNoProgressS);

        // Rule 2: turning in place on the healthy IMU (judged on fresh samples, held between them).
        boolean imuOk = imu != null && imu.connected && imuHealthy;
        if (imuOk && imu.fresh) {
            lastImuInPlace = Math.abs(imu.yawRateRadPerS) > Math.toRadians(view.getDouble(slotImuRate));
        } else if (!imuOk) {
            lastImuInPlace = false;
        }
        boolean cond = lastImuInPlace && Math.abs(pathTurnRadPerS) < Math.toRadians(view.getDouble(slotPathTurn))
                && Math.abs(speedMps) < view.getDouble(slotTranslate);
        if (cond) {
            if (!inPlace) {
                inPlace = true;
                inPlaceStartS = now;
            }
        } else {
            inPlace = false;
        }
        out.inPlaceS = inPlace ? now - inPlaceStartS : 0.0;
        boolean rule2 = inPlace && out.inPlaceS + 1e-9 >= view.getDouble(slotImuS);

        if (!tripped && (rule1 || rule2)) {
            tripped = true;
            out.tripEvent = true;
            out.byNoProgress = rule1;
            if (sig != null) {
                sig.raise(LocSignals.EVT_SPIN_WATCHDOG);
                sig.tripReason = RejectReason.SPIN_WATCHDOG;
                sig.latchHold(RejectReason.SPIN_WATCHDOG);
            }
        }
        out.tripped = tripped;
        return tripped;
    }
}
