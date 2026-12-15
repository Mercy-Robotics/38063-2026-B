package org.firstinspires.ftc.teamcode.sim.teleop;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;

/**
 * The bench calibration the robot gets before its first match, set for the sim plants (the gated M5 match tests): the
 * robot's defaults leave these [MEASURE] or untuned on purpose, so an uncalibrated robot refuses AUTO_SCORE
 * ({@code UNCALIBRATED}), has no hood feedback ({@code HOOD_OFF_TARGET}), and holds the flywheel a few percent under its
 * band ({@code WHEEL_NOT_AT_SPEED}, no kP or kS). {@link #apply} sets the sim's values and {@link #restore} puts the
 * defaults back (the tunables are statics shared by every test in the JVM).
 * <ul>
 *   <li>Calibration stage C2: AUTO_SCORE may fire (SHOT-PHYSICS.md 17.1).</li>
 *   <li>Hood: the sim's {@code ServoPlant} maps servo 0 to 1 onto the two stops and reads 0 to 3.3 V across them; the
 *       feedback map needs both volts positive, so the low point is a microvolt.</li>
 *   <li>Flywheel: kS covers the sim plant's friction (about 0.17 V), kP a firm hold.</li>
 * </ul>
 */
public final class SimCalibration {
    private static final double SIM_FB_V_FULL = 3.3;

    private static boolean saved;
    private static int calStage;
    private static double servoLow;
    private static double servoHigh;
    private static double fbMin;
    private static double fbMax;
    private static double kS;
    private static double kP;

    private SimCalibration() {
    }

    /** Sets the sim calibration (saves the defaults first). */
    public static void apply() {
        if (!saved) {
            calStage = QbTuning.Shot.CAL_STAGE;
            servoLow = QbTuning.Hood.SERVO_AT_LOW_STOP;
            servoHigh = QbTuning.Hood.SERVO_AT_HIGH_STOP;
            fbMin = QbTuning.Hood.FB_V_AT_MIN;
            fbMax = QbTuning.Hood.FB_V_AT_MAX;
            kS = QbTuning.Shooter.KS;
            kP = QbTuning.Shooter.KP;
            saved = true;
        }
        QbTuning.Shot.CAL_STAGE = QbTuning.Shot.STAGE_C2;
        QbTuning.Hood.SERVO_AT_LOW_STOP = 0.0;
        QbTuning.Hood.SERVO_AT_HIGH_STOP = 1.0;
        QbTuning.Hood.FB_V_AT_MIN = 1e-6;
        QbTuning.Hood.FB_V_AT_MAX = SIM_FB_V_FULL;
        QbTuning.Shooter.KS = 0.17;
        QbTuning.Shooter.KP = 0.05;
        TuningShadow.bump();
    }

    /** Puts the defaults back. */
    public static void restore() {
        if (!saved) {
            return;
        }
        QbTuning.Shot.CAL_STAGE = calStage;
        QbTuning.Hood.SERVO_AT_LOW_STOP = servoLow;
        QbTuning.Hood.SERVO_AT_HIGH_STOP = servoHigh;
        QbTuning.Hood.FB_V_AT_MIN = fbMin;
        QbTuning.Hood.FB_V_AT_MAX = fbMax;
        QbTuning.Shooter.KS = kS;
        QbTuning.Shooter.KP = kP;
        saved = false;
        TuningShadow.bump();
    }
}
