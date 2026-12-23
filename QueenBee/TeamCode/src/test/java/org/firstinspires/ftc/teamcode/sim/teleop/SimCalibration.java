package org.firstinspires.ftc.teamcode.sim.teleop;

import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;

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
 *   <li>S1 pass length ({@code Count.PASS_LEN_*_TICKS}, [MEASURE] on the bench): what one ball measures on the sim, two
 *       loops of lane travel at the forward power. S1's integration period keeps a ball in view past the next read,
 *       and the slower TYPE speed lands one loop after the pass is seen, so a single ball reads about 100 ticks, not
 *       the default's 43 (which made every single ball a double, a ball the count never loses). NECTAR adds its larger
 *       diameter in lane ticks.</li>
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
    private static double passPollen;
    private static double passNectar;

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
            passPollen = QbTuning.Count.PASS_LEN_POLLEN_TICKS;
            passNectar = QbTuning.Count.PASS_LEN_NECTAR_TICKS;
            saved = true;
        }
        QbTuning.Shot.CAL_STAGE = ShotParams.STAGE_C2;
        QbTuning.Hood.SERVO_AT_LOW_STOP = 0.0;
        QbTuning.Hood.SERVO_AT_HIGH_STOP = 1.0;
        QbTuning.Hood.FB_V_AT_MIN = 1e-6;
        QbTuning.Hood.FB_V_AT_MAX = SIM_FB_V_FULL;
        QbTuning.Shooter.KS = 0.17;
        QbTuning.Shooter.KP = 0.05;
        double ticksPerS = new Indexer(null).freeCountsPerS;      // the jam watch's free speed (counts/s)
        double pollen = 2.0 * SimTiming.IDEAL_PERIOD_NS * 1e-9 * QbTuning.Indexer.FORWARD_POWER * ticksPerS;
        QbTuning.Count.PASS_LEN_POLLEN_TICKS = pollen;
        QbTuning.Count.PASS_LEN_NECTAR_TICKS = pollen + (FieldConfig.PIECE_NECTAR_DIAMETER_M
                - FieldConfig.PIECE_POLLEN_DIAMETER_M) * ticksPerS / QbConfig.Indexer.BALL_SPEED_MPS;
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
        QbTuning.Count.PASS_LEN_POLLEN_TICKS = passPollen;
        QbTuning.Count.PASS_LEN_NECTAR_TICKS = passNectar;
        saved = false;
        TuningShadow.bump();
    }
}
