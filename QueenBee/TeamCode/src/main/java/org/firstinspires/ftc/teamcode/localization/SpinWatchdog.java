package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.ImuInputs;

/**
 * The AUTO spin watchdog: it catches a frozen or wrong heading that the fault rules miss. Two rules trip it, and a trip
 * holds for the rest of AUTO:
 * <ol>
 *   <li>No progress: nearly full turn command for {@code SPIN_NO_PROGRESS_S} without the heading error shrinking by
 *       {@link #PROGRESS_RAD}. Each such shrink restarts the time.</li>
 *   <li>Turning in place: the healthy hub IMU turns fast while the path asks for little turn and the robot barely
 *       moves.</li>
 * </ol>
 */
public final class SpinWatchdog {
    /** Turn command over this (of full) counts as saturated. */
    private static final double SPIN_TURN_CMD = 0.8;
    /** Time at full turn with no heading progress that trips. */
    private static final double SPIN_NO_PROGRESS_S = 1.5;
    /** IMU turn rate over this while the path turns slowly trips. */
    private static final double SPIN_IMU_DPS = 90.0;
    /** Time over that rate that trips. */
    public double imuTripS = 1.0;
    /** The commanded path turns less than this in the turning-in-place test. */
    private static final double SPIN_PATH_TURN_DPS = 15.0;
    /** The robot translates less than this in the turning-in-place test. */
    private static final double SPIN_TRANSLATE_MPS = 0.1;

    /** A heading-error shrink that counts as progress (rad). */
    public static final double PROGRESS_RAD = Math.toRadians(5.0);

    /** One loop's result, filled in place. */
    public static final class Out {
        /** Tripped (latched for the OpMode). */
        public boolean tripped;
        /** Tripped on this loop. */
        public boolean tripEvent;
        /** Rule 1 tripped (false: rule 2). */
        public boolean byNoProgress;
    }

    private final Out out = new Out();

    private boolean saturated;
    private double satStartS;
    private double satErr0;
    private boolean inPlace;
    private double inPlaceStartS;
    private boolean lastImuInPlace;
    private boolean tripped;

    public Out out() {
        return out;
    }

    public void reset() {
        saturated = false;
        inPlace = false;
        lastImuInPlace = false;
        tripped = false;
    }

    /** The turn part of the four drive powers (-1 to 1, counter-clockwise positive). */
    public static double turnOf(DriveOutputs cmd) {
        return (cmd.power(DriveOutputs.FR) + cmd.power(DriveOutputs.BR) - cmd.power(DriveOutputs.FL)
                - cmd.power(DriveOutputs.BL)) / 4.0;
    }

    /**
     * One loop.
     *
     * @param cmd             last loop's drive command
     * @param headingErrRad   target minus heading
     * @param pathTurnRadPerS the turn rate the path commands
     * @param speedMps        the measured translation speed
     * @param auto            AUTO is running (the watchdog is off otherwise)
     * @return true once tripped
     */
    public boolean process(DriveOutputs cmd, double headingErrRad, double pathTurnRadPerS, double speedMps, ImuInputs imu,
                           boolean imuHealthy, boolean auto, LoopContext ctx, LocSignals sig) {
        out.tripEvent = false;
        double turn = cmd == null ? 0.0 : turnOf(cmd);
        if (!auto) {
            saturated = false;
            inPlace = false;
            lastImuInPlace = false;
            out.tripped = tripped;
            return tripped;
        }
        double now = ctx.tS;

        double err = Math.abs(headingErrRad);
        if (Math.abs(turn) > SPIN_TURN_CMD) {
            if (!saturated || err <= satErr0 - PROGRESS_RAD) {
                saturated = true;
                satStartS = now;
                satErr0 = err;
            }
        } else {
            saturated = false;
        }
        boolean rule1 = saturated && now - satStartS + 1e-9 >= SPIN_NO_PROGRESS_S;

        // The IMU rate is judged on fresh samples and held between them.
        boolean imuOk = imu.connected && imuHealthy;
        if (imuOk && imu.fresh) {
            lastImuInPlace = Math.abs(imu.yawRateRadPerS) > Math.toRadians(SPIN_IMU_DPS);
        } else if (!imuOk) {
            lastImuInPlace = false;
        }
        boolean cond = lastImuInPlace && Math.abs(pathTurnRadPerS) < Math.toRadians(SPIN_PATH_TURN_DPS)
                && Math.abs(speedMps) < SPIN_TRANSLATE_MPS;
        if (cond) {
            if (!inPlace) {
                inPlace = true;
                inPlaceStartS = now;
            }
        } else {
            inPlace = false;
        }
        boolean rule2 = inPlace && now - inPlaceStartS + 1e-9 >= imuTripS;

        if (!tripped && (rule1 || rule2)) {
            tripped = true;
            out.tripEvent = true;
            out.byNoProgress = rule1;
            sig.raise(LocSignals.EVT_SPIN_WATCHDOG);
            sig.tripReason = RejectReason.SPIN_WATCHDOG;
            sig.latchHold(RejectReason.SPIN_WATCHDOG);
        }
        out.tripped = tripped;
        return tripped;
    }
}
